#include "lixvo/local_optimizer.hpp"

#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/LinearContainerFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/slam/PriorFactor.h>

#include <boost/make_shared.hpp>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace lixvo {
namespace {
gtsam::Key poseKey(uint64_t i) { return gtsam::Symbol('x', i); }
gtsam::Key velocityKey(uint64_t i) { return gtsam::Symbol('v', i); }
gtsam::Key biasKey(uint64_t i) { return gtsam::Symbol('b', i); }

gtsam::Pose3 toGtsam(const Pose &p) { return {gtsam::Rot3(p.linear()), p.translation()}; }
Pose fromGtsam(const gtsam::Pose3 &p) {
  Pose out = Pose::Identity();
  out.linear() = p.rotation().matrix();
  out.translation() = p.translation();
  return out;
}
gtsam::imuBias::ConstantBias toGtsam(const Vec &gyro, const Vec &accel) {
  return {accel, gyro};
}

gtsam::SharedNoiseModel robustPoseNoise(double position, double rotation) {
  gtsam::Vector6 sigma;
  sigma.head<3>().setConstant(rotation);
  sigma.tail<3>().setConstant(position);
  return gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(1.345),
      gtsam::noiseModel::Diagonal::Sigmas(sigma));
}
} // namespace

LocalOptimizer::LocalOptimizer(Time window) : lag(window) {
  if (window <= 0)
    throw std::invalid_argument("local optimizer window must be positive");

  params = boost::make_shared<gtsam::PreintegrationCombinedParams>(
      *gtsam::PreintegrationCombinedParams::MakeSharedU(9.80665));
  params->setAccelerometerCovariance(gtsam::I_3x3 * (.12 * .12));
  params->setGyroscopeCovariance(gtsam::I_3x3 * (.01 * .01));
  params->setIntegrationCovariance(gtsam::I_3x3 * 1e-8);
  params->setBiasAccCovariance(gtsam::I_3x3 * (1e-3 * 1e-3));
  params->setBiasOmegaCovariance(gtsam::I_3x3 * (1e-4 * 1e-4));
  params->setBiasAccOmegaInit(gtsam::I_6x6 * 1e-6);
}

void LocalOptimizer::addImu(const Imu &sample) {
  if (!sample.gyro.allFinite() || !sample.accel.allFinite())
    return;
  if (!imuSamples.empty() && sample.t <= imuSamples.back().t)
    return;
  imuSamples.push_back(sample);
  const Time keepFrom = sample.t - lag - second;
  while (imuSamples.size() > 2 && imuSamples[1].t < keepFrom)
    imuSamples.pop_front();
}

std::optional<Imu> LocalOptimizer::sampleAt(Time t) const {
  if (imuSamples.empty() || t < imuSamples.front().t || t > imuSamples.back().t)
    return {};
  auto hi = std::lower_bound(imuSamples.begin(), imuSamples.end(), t,
                             [](const Imu &sample, Time time) { return sample.t < time; });
  if (hi == imuSamples.end())
    return {};
  if (hi->t == t || hi == imuSamples.begin())
    return Imu{t, hi->gyro, hi->accel};
  const auto &lo = *(hi - 1);
  const double u = double(t - lo.t) / double(hi->t - lo.t);
  return Imu{t, lo.gyro + u * (hi->gyro - lo.gyro),
             lo.accel + u * (hi->accel - lo.accel)};
}

std::optional<gtsam::PreintegratedCombinedMeasurements>
LocalOptimizer::integrate(Time start, Time end,
                          const gtsam::imuBias::ConstantBias &bias) const {
  if (end <= start)
    return {};
  auto first = sampleAt(start);
  auto last = sampleAt(end);
  if (!first || !last)
    return {};

  gtsam::PreintegratedCombinedMeasurements pim(params, bias);
  Imu previous = *first;
  auto it = std::upper_bound(imuSamples.begin(), imuSamples.end(), start,
                             [](Time time, const Imu &sample) { return time < sample.t; });
  for (; it != imuSamples.end() && it->t < end; ++it) {
    const double dt = double(it->t - previous.t) * 1e-9;
    if (!(dt > 0) || dt > .1)
      return {};
    pim.integrateMeasurement(.5 * (previous.accel + it->accel),
                             .5 * (previous.gyro + it->gyro), dt);
    previous = *it;
  }
  const double dt = double(end - previous.t) * 1e-9;
  if (!(dt > 0) || dt > .1)
    return {};
  pim.integrateMeasurement(.5 * (previous.accel + last->accel),
                           .5 * (previous.gyro + last->gyro), dt);
  return pim;
}

gtsam::NonlinearFactorGraph LocalOptimizer::buildGraph(size_t poseCount) const {
  gtsam::NonlinearFactorGraph graph = anchorPrior;
  graph.add(marginalPrior);
  // Include factors touching the prefix [0, poseCount). For marginalization
  // this includes the IMU edge to the first retained frame, but not its LIO.
  for (size_t i = 0; i < poseCount; ++i) {
    const auto &state = frames[i];
    graph.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        poseKey(state.index), toGtsam(state.lio), robustPoseNoise(.05, .03));
    if (i + 1 == frames.size())
      break;
    const auto &next = frames[i + 1];
    graph.emplace_shared<gtsam::CombinedImuFactor>(
        poseKey(state.index), velocityKey(state.index), poseKey(next.index),
        velocityKey(next.index), biasKey(state.index), biasKey(next.index),
        next.fromPrevious.value());
  }
  return graph;
}

void LocalOptimizer::marginalize(const gtsam::Values &values, size_t expired) {
  if (expired == 0)
    return;
  const auto graph = buildGraph(expired);
  auto gaussian = graph.linearize(values);
  if (!gaussian)
    throw std::runtime_error("failed to linearize local IMU graph for marginalization");
  gtsam::KeyVector eliminate;
  eliminate.reserve(expired * 3);
  for (size_t i = 0; i < expired; ++i) {
    eliminate.push_back(poseKey(frames[i].index));
    eliminate.push_back(velocityKey(frames[i].index));
    eliminate.push_back(biasKey(frames[i].index));
  }
  auto [conditional, remainder] = gaussian->eliminatePartialSequential(eliminate);
  (void)conditional;
  if (!remainder || remainder->empty())
    throw std::runtime_error("local IMU marginalization produced no boundary prior");

  gtsam::NonlinearFactorGraph prior;
  const auto boundary = frames[expired].index;
  const gtsam::KeySet expected{poseKey(boundary), velocityKey(boundary), biasKey(boundary)};
  if (remainder->keys() != expected)
    throw std::logic_error("local IMU marginal prior must cover only the first retained state");
  for (const auto &factor : *remainder) {
    if (!factor)
      continue;
    gtsam::Values boundaryValues;
    for (const auto key : factor->keys())
      boundaryValues.insert(key, values.at(key));
    prior.emplace_shared<gtsam::LinearContainerFactor>(factor, boundaryValues);
  }
  marginalPrior = std::move(prior);
  anchorPrior.resize(0);
  frames.erase(frames.begin(), frames.begin() + expired);
  // The incoming IMU edge is now part of the Schur prior. The first frame
  // has no predecessor in the active window.
  frames.front().fromPrevious.reset();
}

std::optional<Pose> LocalOptimizer::update(Time t, const State &seed, const Pose &lio) {
  if (!seed.pose.translation().allFinite() || !seed.v.allFinite() || !seed.bg.allFinite() ||
      !seed.ba.allFinite() || !lio.translation().allFinite() ||
      (!frames.empty() && t <= frames.back().t))
    return {};

  Frame frame{t, nextIndex++, seed.pose, seed.v, seed.bg, seed.ba, lio, {}};
  if (frames.empty()) {
    const auto sample = sampleAt(t);
    if (!sample)
      return {};
  } else {
    const auto bias = toGtsam(frames.back().gyroBias, frames.back().accelBias);
    frame.fromPrevious = integrate(frames.back().t, t, bias);
    if (!frame.fromPrevious)
      return {};
  }
  frames.push_back(std::move(frame));

  gtsam::Values initial;
  for (size_t i = 0; i < frames.size(); ++i) {
    const auto &state = frames[i];
    const auto x = poseKey(state.index);
    const auto v = velocityKey(state.index);
    const auto b = biasKey(state.index);
    initial.insert(x, toGtsam(state.pose));
    initial.insert(v, state.velocity);
    initial.insert(b, toGtsam(state.gyroBias, state.accelBias));
  }

  if (!anchored) {
    const auto &first = frames.front();
    anchorPrior.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(
        poseKey(first.index), toGtsam(first.lio),
        gtsam::noiseModel::Diagonal::Sigmas((gtsam::Vector6() << 1e-4, 1e-4, 1e-4, 1e-4, 1e-4,
                                             1e-4)
                                                .finished()));
    anchorPrior.emplace_shared<gtsam::PriorFactor<gtsam::Vector3>>(
        velocityKey(first.index), first.velocity,
        gtsam::noiseModel::Isotropic::Sigma(3, .2));
    anchorPrior.emplace_shared<gtsam::PriorFactor<gtsam::imuBias::ConstantBias>>(
        biasKey(first.index), toGtsam(first.gyroBias, first.accelBias),
        gtsam::noiseModel::Diagonal::Sigmas(
            (gtsam::Vector6() << .5, .5, .5, .05, .05, .05).finished()));
    anchored = true;
  }

  const auto graph = buildGraph(frames.size());

  gtsam::LevenbergMarquardtParams optimizerParams;
  optimizerParams.setMaxIterations(5);
  optimizerParams.setRelativeErrorTol(1e-4);
  optimizerParams.setAbsoluteErrorTol(1e-4);
  const auto result = gtsam::LevenbergMarquardtOptimizer(graph, initial, optimizerParams).optimize();
  for (auto &state : frames) {
    state.pose = fromGtsam(result.at<gtsam::Pose3>(poseKey(state.index)));
    state.velocity = result.at<gtsam::Vector3>(velocityKey(state.index));
    const auto bias = result.at<gtsam::imuBias::ConstantBias>(biasKey(state.index));
    state.gyroBias = bias.gyroscope();
    state.accelBias = bias.accelerometer();
  }

  size_t expired = 0;
  while (expired + 1 < frames.size() && frames[expired].t < t - lag)
    ++expired;
  if (expired) {
    marginalize(result, expired);
  }
  return frames.back().pose;
}

} // namespace lixvo
