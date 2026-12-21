#pragma once

#include "core.hpp"

#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

namespace lixvo {

// Fixed-lag pose, velocity and bias smoother. Raw IMU samples are preintegrated
// between FAST-LIO timestamps. Expired states are removed by linearized Schur
// marginalization, retaining the full pose/velocity/bias covariance.
class LocalOptimizer {
  struct Frame {
    Time t;
    uint64_t index;
    Pose pose;
    Vec velocity;
    Vec gyroBias;
    Vec accelBias;
    Pose lio;
    std::optional<gtsam::PreintegratedCombinedMeasurements> fromPrevious;
  };

  Time lag = 2 * second;
  uint64_t nextIndex = 0;
  bool anchored = false;
  std::deque<Frame> frames;
  std::deque<Imu> imuSamples;
  boost::shared_ptr<gtsam::PreintegrationCombinedParams> params;
  gtsam::NonlinearFactorGraph anchorPrior;
  gtsam::NonlinearFactorGraph marginalPrior;

  std::optional<Imu> sampleAt(Time) const;
  std::optional<gtsam::PreintegratedCombinedMeasurements>
  integrate(Time, Time, const gtsam::imuBias::ConstantBias &) const;
  gtsam::NonlinearFactorGraph buildGraph(size_t poseCount) const;
  void marginalize(const gtsam::Values &, size_t);

public:
  explicit LocalOptimizer(Time window = 2 * second);
  void addImu(const Imu &);
  std::optional<Pose> update(Time, const State &, const Pose &lio);
  size_t size() const { return frames.size(); }
};

} // namespace lixvo
