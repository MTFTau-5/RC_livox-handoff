#pragma once
#include "core.hpp"
#include "scan_context.hpp"
#include <array>
#include <string>
#include <unordered_map>

namespace lixvo {
#ifndef LIXVO_HAS_RESTRICTED_DESCRIPTORS
#define LIXVO_HAS_RESTRICTED_DESCRIPTORS 0
#endif
using Bits = uint64_t;
struct Key {
  Vec p;
  Bits bits;
  double score;
  int cell;
};
struct Triangle {
  std::array<int, 3> id;
  std::array<double, 3> length; // opposite each vertex
  double quality;
};
struct Features {
  std::array<float, 12 * 48> polar{};
  std::array<float, 24 * 24> cart{};
  sc::Descriptor context;
  std::vector<Key> keys;
  std::vector<Triangle> triangles;
};
struct Config {
  int keys = 80, neighbors = 10, triangles = 240, candidates = 5, capacity = 5000;
  bool roi = true, loops = true;
  double keyDistance = .45, keyTurn = .35, minDice = .60, minOverlap = .45;
  Time exclusion = 8 * second;
  // The navigation build defaults to BTC + Scan Context++. The in-tree
  // legacy descriptor remains available with WITH_RESTRICTED_DESCRIPTORS=OFF.
  bool legacy = LIXVO_HAS_RESTRICTED_DESCRIPTORS == 0;
  sc::Settings context;
  int btcPlanes = 5, btcSummary = 6;
  double btcResolution = .20, btcNms = .35;
  bool btcAdaptiveCorners = true, btcPostIcpInliers = true;
};
inline const char *vocabularyTag(const Config &c) {
  return c.legacy ? "LIXVO1-r4z16" : "LIXVO2-BTC-z50";
}
double dice(Bits, Bits);
Features legacyExtract(const Submap &, const Config &);
Features extract(const Submap &, const Config &);
double legacyContextScore(const Features &, const Features &);
struct CornerSupport {
  int count = 0;
  bool distributed = false;
};
// Evaluate a fixed query-to-target transform without fitting a new pose.
CornerSupport btcCornerSupport(const Features &target, const Features &query,
                               const Pose &z, double minDice);
struct Match {
  Pose z;
  int inliers; // Final one-to-one matches, or seed count in compatibility mode.
  double overlap, rms;
  Mat6 covariance = Mat6::Zero();
  int seedInliers = 0;
  bool distributed = false;
};
std::optional<Match> verify(const Features &target, const Cloud &a, const Features &query,
                            const Cloud &b, const Config &, std::optional<Pose> initial = {});
std::vector<Match> verifyCandidates(const Features &target, const Cloud &a,
                                    const Features &query, const Cloud &b, const Config &,
                                    std::optional<Pose> initial = {}, bool seededOnly = false);
// Query -> target. Only gravity alignment is taken from the two odometry poses.
std::optional<Pose> btcCoarseSeed(const Features &target, const Submap &a,
                                  const Features &query, const Submap &b);
using Vocabulary = std::vector<Bits>;
Vocabulary train(const std::vector<Bits> &, size_t count);
struct Node {
  int session;
  Submap map;
  Features features;
  Pose global;
};
struct Edge {
  int i, j; // i=-1 for priors
  Pose z;
  double rotation, position;
  bool loop = false, active = true;
  // Optional normalized covariance shape in GTSAM [rotation, translation]
  // tangent order. Zero means use the legacy diagonal noise fields.
  Mat6 covariance = Mat6::Zero();
  // Sequential odometry always joins adjacent nodes. Local ICP skips at least one.
  bool localRegistration() const { return !loop && i >= 0 && j > i + 1; }
};
class Graph {
  struct Impl;
  std::unique_ptr<Impl> impl;

public:
  Graph();
  ~Graph();
  void update(std::vector<Node> &, std::vector<Edge> &, bool rebuild = false);
};
struct Observation {
  int owner;
  Time t;
  Pose relative;
  std::array<Vec, 3> points;
};
struct Track {
  int node, triangle;
  std::vector<Observation> observations;
  double quality;
};
struct Snapshot {
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  std::vector<Track> stable;
  Vocabulary vocab;
  Config config;
  WindowConfig windows;
  uint64_t version = 0;
  void save(const std::string &) const;
  static Snapshot load(const std::string &);
  Cloud fused(double voxel = .07) const;
};
// Session-only. A cold start may have no relationship to the map yet.
struct Relocalization {
  std::optional<Pose> mapFromOdom;
  double radius = 1.5, yawTolerance = M_PI / 4;
};
// Runtime choices. Snapshots store the resulting edge covariances directly.
struct SlamOptions {
  bool localIcpRegularization = false;
  bool btcCoarseRegistration = false;
  bool loopAdaptiveCovariance = false;
  bool loopLongBaselineGuard = false;
};
struct CoarseRegistrationStats {
  size_t attempts = 0, seeds = 0;
  bool proposed = false, confirmed = false;
};
struct LoopSupport {
  int forwardSeed = 0, reverseSeed = 0;
  int forward = 0, reverse = 0;
  bool distributed = false;
};
struct LoopNoise {
  double baseline = 0, yawLateralCorrelation = 0;
  // Added variances in normalized factor coordinates, before Graph applies D.
  double supportVariance = 0, directionVariance = 0;
};
// Apply once to a newly confirmed loop. Stored edges already include the adjustment.
LoopNoise adjustLoopCovariance(Edge &, const Pose &queryOdom, const LoopSupport &,
                               const Config &, const SlamOptions &);
// Evidence for exporting a reusable survey, independent of local ICP constraints.
struct MappingProgress {
  double distance = 0;
  size_t localEdges = 0, revisits = 0;
  bool ready = false;
  void observe(const Snapshot &, const Pose &predicted, const std::optional<Pose> &innovation);

private:
  std::optional<int> firstRevisit;
};
class Slam {
  Snapshot data;
  Relocalization relocation;
  SlamOptions options;
  CoarseRegistrationStats coarse;
  LoopSupport confirmedSupport;
  LoopNoise confirmedNoise;
  std::optional<MappingProgress> progress;
  Graph graph;
  int session = 0, first = 0;
  bool localized = true;
  struct Pending {
    Time t;
    Pose correction;
    bool fromCoarse;
  };
  std::optional<Time> lastWindow;
  std::optional<Pending> pending;
  std::vector<std::unordered_map<int, double>> index;
  std::vector<std::pair<double, int>> retrieve(const Features &, Time, const std::optional<Pose> &,
                                                bool cornersOnly = false) const;
  void maintain(const Submap &, const Features &);
  void reindex();
  void prune();

public:
  explicit Slam(Config c = {}, Vocabulary v = {}, WindowConfig w = {}, bool onlineMapping = false,
                SlamOptions = {});
  explicit Slam(Snapshot old, Relocalization = {}, SlamOptions = {});
  bool process(Submap);
  std::optional<Pose> correction() const;
  const Snapshot &snapshot() const { return data; }
  const CoarseRegistrationStats &coarseStats() const { return coarse; }
  const LoopSupport &loopSupport() const { return confirmedSupport; }
  const LoopNoise &loopNoise() const { return confirmedNoise; }
  const std::optional<MappingProgress> &mappingProgress() const { return progress; }
  bool removeLoop(size_t edge);
};
} // namespace lixvo
