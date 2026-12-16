#include "lixvo/slam.hpp"
#include <fstream>
#include <iostream>
using namespace lixvo;
int main(int argc, char **argv) try {
  if (argc != 4)
    throw std::invalid_argument("usage: lixvo_map train|export input.map output");
  auto map = Snapshot::load(argv[2]);
  std::ofstream out(argv[3]);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  std::string mode = argv[1];
  if (mode == "train") {
    std::vector<Bits> data;
    for (auto &n : map.nodes)
      for (auto &k : n.features.keys)
        data.push_back(k.bits);
    if (data.empty())
      throw std::runtime_error("no keys");
    out << vocabularyTag(map.config) << '\n';
    for (auto b : train(data, 128))
      out << b << '\n';
  } else if (mode == "export") {
    auto cloud = map.fused();
    out << "ply\nformat ascii 1.0\nelement vertex " << cloud.size()
        << "\nproperty float x\nproperty float y\nproperty float z\nend_header\n";
    for (auto &p : cloud)
      out << p.transpose() << '\n';
  } else
    throw std::invalid_argument("unknown mode");
  out.close();
} catch (std::exception &e) {
  std::cerr << e.what() << '\n';
  return 1;
}
