// Replay two non-overlapping windows against the part of the map which was
// already eligible for retrieval. Saved loops are references, not ground truth.
#include "lixvo/slam.hpp"
#include <iostream>
#include <stdexcept>

using namespace lixvo;

void replay(const std::string &path) {
  const auto s = Snapshot::load(path);
  if (s.config.legacy || s.nodes.empty() || s.nodes.front().session != s.nodes.back().session)
    throw std::invalid_argument("expected a single-session BTC snapshot");
  for (const auto &edge : s.edges) {
    if (!edge.active || !edge.loop)
      continue;
    const auto &first = s.nodes.at(edge.j).map;
    size_t next = edge.j + 1;
    while (next < s.nodes.size() && s.nodes[next].map.frames.front() < first.end)
      ++next;
    if (next == s.nodes.size() || s.nodes[next].map.end - first.end > 4 * second)
      continue;

    Snapshot history;
    history.config = s.config;
    history.windows = s.windows;
    // A final snapshot's stable tracks may include future observations.
    // Rebuild the prefix without vocabulary votes for both variants.
    for (const auto &node : s.nodes) {
      if (node.map.end + s.config.exclusion > first.frames.front())
        break;
      history.nodes.push_back(node);
      history.nodes.back().global = node.map.odom;
    }
    if (history.nodes.size() <= size_t(edge.i))
      continue;
    for (const auto &e : s.edges)
      if (size_t(e.j) < history.nodes.size())
        history.edges.push_back(e);
    Graph graph;
    graph.update(history.nodes, history.edges, true);
    const Pose reference = history.nodes.at(edge.i).global * edge.z;
    Pose seed = reference;
    seed.translation().x() += 1.;
    seed.linear() = expSO3(Vec(0, 0, M_PI / 18)) * reference.linear();
    Relocalization prior{seed * first.odom.inverse()};
    for (bool enabled : {false, true}) {
      Slam slam(history, prior, SlamOptions{false, enabled});
      slam.process(first);
      const auto firstStats = slam.coarseStats();
      slam.process(s.nodes[next].map);
      const auto &secondStats = slam.coarseStats();
      const auto alignment = slam.correction();
      std::cout << path << ',' << edge.i << ',' << edge.j << ',' << next << ',' << enabled
                << ',' << firstStats.attempts + secondStats.attempts << ','
                << firstStats.seeds + secondStats.seeds << ',' << secondStats.confirmed << ','
                << alignment.has_value();
      if (alignment) {
        const Pose delta = reference.inverse() * *alignment * first.odom;
        std::cout << ',' << delta.translation().norm() << ',' << angle(delta) * 180. / M_PI;
      } else
        std::cout << ",,";
      std::cout << '\n';
    }
  }
}

int main(int argc, char **argv) try {
  if (argc < 2)
    throw std::invalid_argument("usage: lixvo_coarse_replay survey.map [more.map ...]");
  std::cout << "map,target,query,followup,enabled,attempts,seeds,coarse_confirmed,aligned,error_m,error_deg\n";
  for (int i = 1; i < argc; ++i)
    replay(argv[i]);
} catch (const std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
