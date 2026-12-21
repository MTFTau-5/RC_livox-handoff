#include "lixvo/slam.hpp"
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace lixvo {
struct Graph::Impl {
  gtsam::ISAM2 solver;
  size_t nodes = 0, edges = 0;
};
Graph::Graph() : impl(std::make_unique<Impl>()) {}
Graph::~Graph() = default;
void Graph::update(std::vector<Node> &nodes, std::vector<Edge> &edges, bool rebuild) {
  if (rebuild)
    impl = std::make_unique<Impl>();
  auto &g = *impl;
  gtsam::NonlinearFactorGraph factors;
  gtsam::Values values;
  auto pose = [](const Pose &p) { return gtsam::Pose3(gtsam::Rot3(p.linear()), p.translation()); };
  for (size_t i = g.nodes; i < nodes.size(); ++i)
    values.insert(i, pose(nodes[i].global));
  bool loop = false;
  for (size_t k = g.edges; k < edges.size(); ++k) {
    const auto &e = edges[k];
    if (!e.active)
      continue;
    const bool crossHeight = e.loop && std::abs(e.z.translation().z()) > .25;
    gtsam::Vector6 sigma;
    sigma.head<3>().setConstant(crossHeight ? std::max(.06, e.rotation) : e.rotation);
    sigma.tail<3>().setConstant(crossHeight ? std::max(.14, e.position) : e.position);
    gtsam::SharedNoiseModel noise;
    Eigen::LLT<Mat6> covarianceCheck(e.covariance);
    if (e.covariance.allFinite() && covarianceCheck.info() == Eigen::Success) {
      Mat6 scale = Mat6::Zero();
      scale.diagonal().head<3>().setConstant(sigma.head<3>().mean());
      scale.diagonal().tail<3>().setConstant(sigma.tail<3>().mean());
      const Mat6 covariance = scale * e.covariance * scale;
      noise = gtsam::noiseModel::Gaussian::Covariance(covariance);
    } else
      noise = gtsam::noiseModel::Diagonal::Sigmas(sigma);
    if (e.loop || e.localRegistration()) {
      loop |= e.loop;
      noise =
          gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Huber::Create(1.345), noise);
    }
    if (e.i < 0)
      factors.emplace_shared<gtsam::PriorFactor<gtsam::Pose3>>(e.j, pose(e.z), noise);
    else
      factors.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(e.i, e.j, pose(e.z), noise);
  }
  g.solver.update(factors, values);
  if (loop || rebuild)
    for (int i = 0; i < 4; i++)
      g.solver.update();
  auto result = g.solver.calculateEstimate();
  for (size_t i = 0; i < nodes.size(); i++)
    nodes[i].global.matrix() = result.at<gtsam::Pose3>(i).matrix();
  g.nodes = nodes.size();
  g.edges = edges.size();
}
} // namespace lixvo
