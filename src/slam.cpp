#include "lixvo/slam.hpp"
#include <algorithm>
#include <map>
#include <numeric>
#include <set>
#include <stdexcept>

namespace lixvo {
namespace {
void validate(const Config &c) {
  c.context.validate();
#if !LIXVO_HAS_RESTRICTED_DESCRIPTORS
  if (!c.legacy)
    throw std::invalid_argument(
        "BTC and Scan Context++ are disabled in this build; use legacy_features=true "
        "or rebuild with -DWITH_RESTRICTED_DESCRIPTORS=ON");
#endif
  if (!c.legacy && (c.btcPlanes < 1 || c.btcPlanes > 10 || c.btcSummary < 1 || c.btcSummary > 50 ||
                    !(c.btcResolution >= .05 && c.btcResolution <= 1 && c.btcNms > 0 && c.btcNms <= 5)))
    throw std::invalid_argument("invalid BTC parameters");
  if (c.keys < 6 || c.keys > 512 || c.neighbors < 2 || c.neighbors > 20 || c.triangles < 2 ||
      c.triangles > 2000 || c.candidates < 1 || c.capacity < 1 ||
      !(c.keyDistance > 0 && c.keyTurn > 0) ||
      !(c.minDice > 0 && c.minDice <= 1 && c.minOverlap > 0 && c.minOverlap <= 1) || c.exclusion < 0)
    throw std::invalid_argument("invalid SLAM settings");
}
int word(Bits bits, const Vocabulary &v) {
  double best = 0;
  int id = -1;
  for (size_t i = 0; i < v.size(); i++) {
    double score = dice(bits, v[i]);
    if (score > best) {
      best = score;
      id = int(i);
    }
  }
  return id;
}
using Vertices = std::array<Vec, 3>;
Vertices vertices(const Features &f, int t, const Pose &p) {
  Vertices v;
  for (int i = 0; i < 3; i++)
    v[i] = p * f.keys[f.triangles[t].id[i]].p;
  return v;
}
Vec center(const Vertices &v) {
  return (v[0] + v[1] + v[2]) / 3;
}
bool near(const Vertices &a, const Vertices &b, double threshold) {
  if ((center(a) - center(b)).norm() > threshold)
    return false;
  for (auto &p : a)
    if (std::none_of(b.begin(), b.end(), [&](auto &q) { return (p - q).norm() < threshold; }))
      return false;
  return true;
}
} // namespace
LoopNoise adjustLoopCovariance(Edge &edge, const Pose &queryOdom, const LoopSupport &support,
                               const Config &cfg, const SlamOptions &options) {
  LoopNoise noise;
  if (!edge.loop || !edge.active)
    return noise;

  // Pose3 BetweenFactor uses a right perturbation at the query. Project gravity
  // and the measured baseline into that same frame, including on ramps.
  const Vec up = queryOdom.linear().transpose() * Vec::UnitZ();
  const Vec baseline = edge.z.linear().transpose() * edge.z.translation();
  Vec lateral = up.cross(baseline);
  noise.baseline = lateral.norm();
  Mat6 &c = edge.covariance;
  if (noise.baseline > 1e-6) {
    lateral /= noise.baseline;
    // Read the raw ICP shape before adding either floor. Normalization of the
    // two blocks cancels in the correlation coefficient.
    const double yawVar = up.dot(c.topLeftCorner<3, 3>() * up);
    const double sideVar = lateral.dot(c.bottomRightCorner<3, 3>() * lateral);
    if (yawVar > 0 && sideVar > 0) {
      const double cross = up.dot(c.topRightCorner<3, 3>() * lateral);
      noise.yawLateralCorrelation = std::clamp(cross / std::sqrt(yawVar * sideVar), -1., 1.);
    }
  }
  if (options.loopLongBaselineGuard) {
    // Long, well-constrained baselines and short, coupled ones keep their weight.
    const double lever = std::clamp((noise.baseline - 2.) / 2., 0., 1.);
    const double coupling = std::clamp((std::abs(noise.yawLateralCorrelation) - .90) / .10, 0., 1.);
    noise.directionVariance = 3. * lever * coupling;
  }
  if (options.loopAdaptiveCovariance && !cfg.legacy) {
    if (cfg.btcPostIcpInliers && !support.distributed) {
      const int pairs = std::min(support.forward, support.reverse);
      noise.supportVariance = 2. - std::clamp(pairs / 4., 0., 1.);
    } else if (!cfg.btcPostIcpInliers && !support.forwardSeed && !support.reverseSeed) {
      // With recount disabled only the selected initializers are observable.
      noise.supportVariance = 1.;
    }
  }
  if (noise.supportVariance > 0 || noise.directionVariance > 0) {
    const Mat vertical = up * up.transpose();
    // Positive semidefinite additions keep existing cross terms and leave
    // vertical translation, roll and pitch variances unchanged.
    c.topLeftCorner<3, 3>() += (noise.supportVariance + noise.directionVariance) * vertical;
    c.bottomRightCorner<3, 3>() += noise.supportVariance * (Mat::Identity() - vertical)
                                  + noise.directionVariance * lateral * lateral.transpose();
  }
  return noise;
}

void MappingProgress::observe(const Snapshot &map, const Pose &predicted,
                              const std::optional<Pose> &innovation) {
  const auto &nodes = map.nodes;
  const int j = int(nodes.size()) - 1;
  if (j <= 0)
    return;
  const auto &current = nodes[j];
  distance += (current.map.odom.translation() - nodes[j - 1].map.odom.translation()).norm();
  for (auto it = map.edges.rbegin(); it != map.edges.rend() && it->j == j; ++it)
    if (it->active && it->localRegistration())
      ++localEdges;
  const auto &e = map.edges.back();
  if (!innovation || !e.loop || !e.active || e.j != j || ready)
    return;
  // A nearby registration is not evidence of a return. Test a substantial
  // excursion, the pre-fit discrepancy and the change after optimization.
  Pose change = predicted.inverse() * current.global;
  if (innovation->translation().norm() > .25 || angle(*innovation) > .10 ||
      change.translation().norm() > .15 || angle(change) > .07) {
    firstRevisit.reset();
    revisits = 0;
    return;
  }
  double travel = 0;
  for (int k = e.i + 1; k <= j; ++k)
    travel += (nodes[k].map.odom.translation() - nodes[k - 1].map.odom.translation()).norm();
  if (travel < 8 || e.z.translation().norm() > 2 || map.stable.size() < 20 || !localEdges)
    return;
  if (!firstRevisit) {
    firstRevisit = j;
    revisits = 1;
  } else if ((nodes[*firstRevisit].global.translation() - current.global.translation()).norm() >= 2) {
    revisits = 2;
    ready = true;
  }
}
Slam::Slam(Config c, Vocabulary v, WindowConfig w, bool onlineMapping, SlamOptions runtime)
    : options(runtime) {
  validate(c);
  if (onlineMapping)
    progress.emplace();
  data.config = c;
  data.windows = w;
  data.vocab = std::move(v);
  reindex();
}
Slam::Slam(Snapshot old, Relocalization prior, SlamOptions runtime)
    : data(std::move(old)), relocation(prior), options(runtime) {
  validate(data.config);
  if (!std::isfinite(prior.radius) || prior.radius <= 0 ||
      !(prior.yawTolerance > 0 && prior.yawTolerance <= M_PI) ||
      (prior.mapFromOdom && !prior.mapFromOdom->matrix().allFinite()))
    throw std::invalid_argument("invalid relocalization prior or limits");
  if (data.nodes.empty())
    throw std::invalid_argument("empty map");
  session = data.nodes.back().session + 1;
  first = int(data.nodes.size());
  localized = false;
  graph.update(data.nodes, data.edges, true);
  reindex();
}
void Slam::reindex() {
  index.clear();
  index.resize(data.vocab.size());
  if (index.empty())
    return;
  std::set<std::pair<int, int>> seen;
  std::vector<int> count(data.nodes.size());
  for (auto &track : data.stable) {
    auto &f = data.nodes[track.node].features;
    for (int k : f.triangles[track.triangle].id)
      if (seen.emplace(track.node, k).second) {
        int id = word(f.keys[k].bits, data.vocab);
        if (id >= 0) {
          index[id][track.node]++;
          count[track.node]++;
        }
      }
  }
  for (auto &postings : index)
    for (auto &[id, w] : postings)
      w /= count[id];
}
std::vector<std::pair<double, int>> Slam::retrieve(const Features &f, Time t,
                                                   const std::optional<Pose> &prediction,
                                                   bool cornersOnly) const {
  std::vector<double> bow(data.nodes.size());
  std::map<int, int> hist;
  for (auto &k : f.keys) {
    int i = word(k.bits, data.vocab);
    if (i >= 0)
      hist[i]++;
  }
  for (auto [i, n] : hist)
    for (auto [id, w] : index[i])
      bow[id] += std::min(w, double(n) / f.keys.size());
  std::vector<std::pair<double, int>> rank;
  std::vector<int> eligible;
  for (int i = 0; i < int(data.nodes.size()); i++) {
    auto &node = data.nodes[i];
    if (node.session == session &&
        (!localized || t - node.map.end < data.config.exclusion || t <= node.map.end))
      continue;
    if (cornersOnly ? node.features.keys.size() < 2 : node.features.triangles.empty())
      continue;
    // Leave room for a different viewpoint. Filter before the SC++ shortlist
    // so duplicates on the opposite side cannot exhaust the candidate budget.
    if (prediction && (node.session != session || progress) &&
        (node.global.translation() - prediction->translation()).head<2>().norm() >
            relocation.radius + data.windows.path)
      continue;
    eligible.push_back(i);
  }
  if (data.config.legacy) {
    for (int i : eligible)
      rank.emplace_back(-legacyContextScore(f, data.nodes[i].features) - .25 * bow[i], i);
  } else {
    // Exact KNN over invariant keys, separately for PC and CC. Multiple augmented
    // images of the same place must not consume several candidate slots.
    const auto &cfg = data.config.context;
    std::map<int, double> scores;
    auto search = [&](auto member) {
      const auto &query = (f.context.*member).front();
      if (std::all_of(query.norms.begin(), query.norms.end(), [](double n) { return n == 0; }))
        return;
      std::vector<std::pair<double, int>> nearest;
      for (int i : eligible) {
        double d = std::numeric_limits<double>::infinity();
        for (auto &view : data.nodes[i].features.context.*member)
          d = std::min(d, sc::keyDistance(query, view));
        nearest.emplace_back(d, i);
      }
      size_t k = std::min(nearest.size(), size_t(std::max(cfg.shortlist, data.config.candidates)));
      std::partial_sort(nearest.begin(), nearest.begin() + k, nearest.end());
      for (size_t j = 0; j < k; j++) {
        int i = nearest[j].second;
        for (auto &view : data.nodes[i].features.context.*member) {
          auto hit = sc::compare(query, view, cfg.searchRatio);
          if (hit.engaged)
            scores[i] = std::max(scores[i], 1 - hit.distance);
        }
      }
    };
    search(&sc::Descriptor::pc);
    search(&sc::Descriptor::cc);
    for (int i : eligible)
      if (bow[i] > 0)
        scores[i] += .25 * bow[i];
    for (auto [i, score] : scores)
      rank.emplace_back(-score, i);
  }
  size_t n = std::min(rank.size(), size_t(data.config.candidates));
  std::partial_sort(rank.begin(), rank.begin() + n, rank.end());
  rank.resize(n);
  return rank;
}
void Slam::maintain(const Submap &s, const Features &f) {
  if (data.nodes.size() <= size_t(first))
    return;
  const int owner = int(data.nodes.size()) - 1;
  const Pose rel = data.nodes[owner].map.odom.inverse() * s.odom;
  std::vector<Vertices> query;
  for (int i = 0; i < int(f.triangles.size()); i++)
    query.push_back(vertices(f, i, s.odom));
  bool changed = false;
  for (int n = owner; n >= first; n--) {
    auto &node = data.nodes[n];
    if (s.end - node.map.end > 4 * second)
      break;
    if (s.frames.front() <= node.map.frames.back())
      continue;
    for (int j = 0; j < int(node.features.triangles.size()); j++) {
      auto a = vertices(node.features, j, node.map.odom);
      for (int k = 0; k < int(query.size()); k++) {
        if (!near(a, query[k], .16))
          continue;
        double sim = 0;
        for (int i = 0; i < 3; i++)
          for (int l = 0; l < 3; l++)
            if ((a[i] - query[k][l]).norm() < .16)
              sim += dice(node.features.keys[node.features.triangles[j].id[i]].bits,
                          f.keys[f.triangles[k].id[l]].bits);
        if (sim < 3 * data.config.minDice)
          continue;
        auto it = std::find_if(data.stable.begin(), data.stable.end(),
                               [&](auto &t) { return t.node == n && t.triangle == j; });
        Observation obs{owner, s.end, rel, vertices(f, k, rel)};
        if (it == data.stable.end()) {
          data.stable.push_back({n, j, {obs}, node.features.triangles[j].quality * sim / 3});
          changed = true;
        } else if (it->observations.back().t < s.frames.front() && it->observations.size() < 8) {
          it->observations.push_back(obs);
          it->quality *= 1.05;
          changed = true;
        }
        break;
      }
    }
  }
  if (changed)
    prune();
}
void Slam::prune() {
  auto &tracks = data.stable;
  std::stable_sort(tracks.begin(), tracks.end(), [](auto &a, auto &b) { return a.quality > b.quality; });
  std::vector<Track> keep;
  std::vector<Vertices> support;
  std::map<std::pair<int, int>, int> coverage;
  std::vector<int> deferred;
  std::map<std::pair<int, int>, std::vector<size_t>> cells;
  for (int i = 0; i < int(tracks.size()); i++) {
    auto &t = tracks[i];
    auto &n = data.nodes[t.node];
    Vertices v = vertices(n.features, t.triangle, n.global);
    // New odometry and the old map do not share a frame before relocalization.
    bool redundant = false;
    Vec c = center(v);
    const int x = std::floor(c.x() / .25), y = std::floor(c.y() / .25);
    for (int dx = -1; dx <= 1 && !redundant; dx++)
      for (int dy = -1; dy <= 1 && !redundant; dy++) {
        auto cell = cells.find({x + dx, y + dy});
        if (cell == cells.end())
          continue;
        for (size_t j : cell->second) {
          if (!localized && (keep[j].node < first) != (t.node < first))
            continue;
          if (near(support[j], v, .20)) {
            redundant = true;
            break;
          }
        }
      }
    if (redundant)
      continue;
    cells[{x, y}].push_back(keep.size());
    if (++coverage[{int(std::floor(c.x())), int(std::floor(c.y()))}] >
        std::max(1, data.config.capacity / 32))
      deferred.push_back(keep.size());
    support.push_back(v);
    keep.push_back(std::move(t));
  }
  tracks.clear();
  for (bool extra : {false, true})
    for (int i = 0; i < int(keep.size()) && int(tracks.size()) < data.config.capacity; i++)
      if (std::binary_search(deferred.begin(), deferred.end(), i) == extra)
        tracks.push_back(std::move(keep[i]));
  reindex();
}
bool Slam::process(Submap s) {
  coarse = {};
  confirmedSupport = {};
  confirmedNoise = {};
  if (s.frames.empty() || s.cloud.size() < 60)
    return false;
  auto &nodes = data.nodes;
  auto &edges = data.edges;
  const auto &cfg = data.config;
  int j = int(nodes.size());
  if (lastWindow && s.end <= *lastWindow)
    return false;
  lastWindow = s.end;
  Features f = extract(s, cfg);
  Pose d = Pose::Identity();
  bool key = true;
  if (j > first) {
    d = nodes.back().map.odom.inverse() * s.odom;
    key = d.translation().norm() >= cfg.keyDistance || angle(d) >= cfg.keyTurn ||
          (s.end - nodes.back().map.end >= 3 * second && d.translation().norm() > .08);
  }
  std::optional<Edge> loop;
  LoopSupport selectedSupport;
  bool coarseEvidence = false;
  // Stationary scans can confirm a pending match or establish a new session,
  // but must not repeatedly create zero-baseline loop factors.
  if (pending && s.end - pending->t > 4 * second)
    pending.reset();
  const bool allowCoarse = options.btcCoarseRegistration && !cfg.legacy && f.keys.size() >= 2;
  if (cfg.loops && (!f.triangles.empty() || allowCoarse) && (key || pending || !localized)) {
    bool recent = false;
    for (auto it = edges.rbegin(); it != edges.rend(); ++it)
      if (it->loop && it->active && it->j >= first) {
        recent = s.frames.front() <= nodes[it->j].map.end || s.end - nodes[it->j].map.end < 2 * second;
        break;
      }
    std::optional<Edge> accepted;
    Pose proposal = Pose::Identity();
    double quality = 0;
    bool ambiguous = false;
    // Use odometry interpolated at this window's endpoint, not the latest ROS
    // message. Once anchored, propagate the optimized alignment instead of the seed.
    std::optional<Pose> prediction;
    if ((first && localized) || (progress && j > 0))
      prediction = nodes.back().global * d;
    else if (relocation.mapFromOdom)
      prediction = *relocation.mapFromOdom * s.odom;
    auto yaw = [](const Pose &p) { return std::atan2(p(1, 0), p(0, 0)); };
    std::set<int> disputed;
    auto search = [&](bool recovery) {
      for (auto [score, i] : retrieve(f, s.frames.front(), prediction, recovery)) {
        auto &old = nodes[i];
        std::optional<Pose> initial;
        if (recovery) {
          if (disputed.count(i))
            continue;
          ++coarse.attempts;
          initial = btcCoarseSeed(old.features, old.map, f, s);
          if (!initial)
            continue;
          ++coarse.seeds;
        } else if (prediction && (old.session != session || progress))
          initial = old.global.inverse() * *prediction;
        auto forward = verifyCandidates(old.features, old.map.cloud, f, s.cloud, cfg, initial, recovery);
        if (forward.empty())
          continue;
        auto reverse = verifyCandidates(f, s.cloud, old.features, old.map.cloud, cfg,
                                        initial ? std::optional<Pose>(initial->inverse())
                                                : std::optional<Pose>{}, recovery);
        struct ReciprocalMatch {
          Match match;
          LoopSupport support;
          double score;
        };
        std::vector<ReciprocalMatch> reciprocal;
        for (const auto &candidate : forward)
          for (const auto &backward : reverse) {
            const Pose cycle = backward.z * candidate.z;
            const double cyclePosition = cycle.translation().norm();
            const double cycleRotation = angle(cycle);
            // A reciprocal pair should return to the starting frame. Reject
            // one-way ICP minima that only agree with the odometry seed.
            if (cyclePosition > .08 || cycleRotation > .75 * M_PI / 180.)
              continue;
            const double forwardScore = candidate.overlap / (1 + candidate.rms * 3);
            const double reverseScore = backward.overlap / (1 + backward.rms * 3);
            const double consistency =
                1. / (1 + cyclePosition / .04 + cycleRotation / (.5 * M_PI / 180.));
            LoopSupport support{candidate.seedInliers, backward.seedInliers,
                                candidate.inliers, backward.inliers,
                                candidate.distributed && backward.distributed};
            reciprocal.push_back(
                {candidate, support, std::sqrt(forwardScore * reverseScore) * consistency});
          }
        std::sort(reciprocal.begin(), reciprocal.end(),
                  [](const auto &l, const auto &r) { return l.score > r.score; });
        if (reciprocal.empty())
          continue;
        const auto &best = reciprocal.front();
        if (std::any_of(reciprocal.begin() + 1, reciprocal.end(), [&](const auto &other) {
              Pose delta = best.match.z.inverse() * other.match.z;
              return other.score > .97 * best.score &&
                     (delta.translation().norm() > .10 || angle(delta) > .03);
            })) {
          disputed.insert(i);
          continue;
        }
        const auto &m = best.match;
        Pose estimate = old.global * m.z;
        // A symmetric scene can support a consistent 180-degree false match.
        // Use the predicted heading only after independent registration.
        if ((recovery || old.session != session) && prediction &&
            std::abs(std::remainder(yaw(estimate) - yaw(*prediction), 2 * M_PI)) > relocation.yawTolerance)
          continue;
        const bool crossHeight = std::abs(estimate.translation().z() -
                                          old.global.translation().z()) > .25;
        // Post-fit matches are conditional on ICP. They must never exempt a
        // prior-only start from the stricter geometric fallback checks.
        const bool recount = cfg.btcPostIcpInliers && !cfg.legacy;
        if ((m.seedInliers == 0 || (recount && !best.support.distributed)) &&
            (m.overlap < (crossHeight ? .60 : .68) || m.rms > .025))
          continue;
        // Repeated structures can agree in two windows yet require an impossible
        // jump in the current trajectory. Allow more drift for longer revisits.
        // Never compare odometry origins across independent sessions.
        if (old.session == session) {
          Pose innovation = (nodes.back().global * d).inverse() * estimate;
          double path = d.translation().norm();
          for (int k = i + 1; k < j; ++k)
            path += (nodes[k].map.odom.translation() - nodes[k-1].map.odom.translation()).norm();
          if (innovation.translation().norm() > .50 + .05 * path ||
              angle(innovation) > .25 + .01 * path)
            continue;
        } else if (prediction) {
          // Compare the registered query, not the target scan's heading.
          // Keep pitch and height unconstrained while driving on a ramp.
          if ((estimate.translation() - prediction->translation()).head<2>().norm() > relocation.radius)
            continue;
        }
        double weight = std::max(1, m.inliers);
        if (recount) {
          // A denser window has more chances to match. Use the lower of the
          // two support fractions as a bounded bonus, never as graph precision.
          const size_t available = std::min(old.features.keys.size(), f.keys.size());
          weight = 1.;
          if (best.support.distributed && available)
            weight += double(std::min(m.inliers, best.support.reverse)) / available;
        }
        const double strength = weight * m.overlap / (.03 + m.rms);
        if (accepted) {
          Pose diff = proposal.inverse() * estimate;
          if (strength > 1.4 * quality)
            ambiguous = false;
          else if (quality < 1.4 * strength && (angle(diff) > .20 || diff.translation().norm() > .5))
            ambiguous = true;
        }
        if (strength > quality) {
          quality = strength;
          proposal = estimate;
          selectedSupport = best.support;
          accepted = Edge{i, j, m.z, .035, .08, true, true, m.covariance};
        }
      }
    };
    if (!recent && (!pending || s.frames.front() >= pending->t)) {
      if (!f.triangles.empty())
        search(false);
      // Retain the normal shortlist and winner. A blind cold start has no
      // heading guard, so it keeps the existing triangle-only search.
      if (allowCoarse && !prediction && localized && j > first)
        prediction = nodes.back().global * d;
      if (allowCoarse && prediction && !accepted && !ambiguous) {
        search(true);
        coarse.proposed = accepted.has_value() && !ambiguous;
      }
    }
    if (accepted && !ambiguous) {
      if (pending) {
        Pose error = (pending->correction * s.odom).inverse() * proposal;
        if (angle(error) < .10 && error.translation().norm() < .25) {
          loop = accepted;
          coarseEvidence = pending->fromCoarse || coarse.proposed;
          pending.reset();
          key = true;
        }
      }
      if (!loop)
        pending = Pending{s.end, proposal * s.odom.inverse(), coarse.proposed};
    }
  }
  // Consecutive windows overlap heavily. A confirmed revisit to the same
  // target from almost the same current pose is the same geometric evidence,
  // so keep only the first factor during this short correlation interval.
  if (loop) {
    constexpr Time correlatedLoopInterval = 8 * second;
    constexpr double correlatedLoopRadius = 1.0;
    const Pose queryPose = nodes.back().global * d;
    const Pose targetPose = nodes[loop->i].global;
    for (auto it = edges.rbegin(); it != edges.rend(); ++it) {
      if (!it->loop || !it->active || it->j < first)
        continue;
      if (s.end - nodes[it->j].map.end >= correlatedLoopInterval)
        break;
      if ((nodes[it->i].global.translation() - targetPose.translation()).norm() <
              correlatedLoopRadius &&
          (nodes[it->j].global.translation() - queryPose.translation()).norm() <
              correlatedLoopRadius) {
        loop.reset();
        break;
      }
    }
  }
  if (!key) {
    maintain(s, f);
    ++data.version;
    return false;
  }
  Pose init = j == first ? s.odom : nodes.back().global * d;
  if (j == first)
    edges.push_back({-1, j, s.odom, .001, .001});
  else
    edges.push_back({j - 1, j, d, .018, .045});
  // Add one conservative local scan constraint before any distant revisit.
  // Do not count shared scans or a local edge as independent loop evidence.
  if (progress && !loop) {
    for (int i = j - 2; i >= 0; --i) {
      const auto &previous = nodes[i];
      if (s.end - previous.map.end > 4 * second)
        break;
      if (previous.map.frames.back() >= s.frames.front())
        continue;
      Pose seed = previous.global.inverse() * init;
      if (seed.translation().norm() > 2.5)
        break;
      auto m = verify({}, previous.map.cloud, {}, s.cloud, cfg, seed);
      if (m) {
        Pose change = seed.inverse() * m->z;
        // The sequential ESKF/LIO factors carry the coordinate prior. Accept
        // local ICP only inside a tight innovation gate and give it less graph
        // weight so it cannot pull the trajectory away from that prior.
        if (change.translation().norm() < .04 && angle(change) < .02) {
          // Store C + I once. Graph scales it as D(C + I)D, preserving the
          // off-diagonal coupling on rebuild and when the snapshot is loaded.
          if (options.localIcpRegularization)
            m->covariance.diagonal().array() += 1.;
          edges.push_back({i, j, m->z, .20, .20, false, true, m->covariance});
        }
      }
      break;
    }
  }
  nodes.push_back({session, std::move(s), std::move(f), init});
  bool rebuild = false;
  std::optional<Pose> innovation;
  if (loop) {
    if (progress)
      innovation = init.inverse() * nodes[loop->i].global * loop->z;
    if (!localized) {
      // Replace the temporary session prior with a measured cross-session factor.
      for (auto &e : edges)
        if (e.i < 0 && e.j == first)
          e.active = false;
      Pose alignment = nodes[loop->i].global * loop->z * init.inverse();
      for (int i = first; i <= j; i++)
        nodes[i].global = alignment * nodes[i].global;
      localized = true;
      rebuild = true;
    }
    confirmedNoise = adjustLoopCovariance(*loop, nodes.back().map.odom, selectedSupport, cfg, options);
    edges.push_back(*loop);
    confirmedSupport = selectedSupport;
    coarse.confirmed = coarseEvidence;
  }
  graph.update(nodes, edges, rebuild);
  if (loop)
    prune();
  maintain(nodes.back().map, nodes.back().features);
  if (progress)
    progress->observe(data, init, innovation);
  ++data.version;
  return true;
}
std::optional<Pose> Slam::correction() const {
  if (!localized || data.nodes.empty())
    return {};
  auto &n = data.nodes.back();
  return n.global * n.map.odom.inverse();
}
bool Slam::removeLoop(size_t i) {
  auto &edges = data.edges;
  if (i >= edges.size() || !edges[i].loop || !edges[i].active)
    return false;
  // Refuse to disconnect a session from its only anchor.
  std::set<int> anchored;
  for (auto &e : edges)
    if (e.active && e.i < 0)
      anchored.insert(data.nodes[e.j].session);
  for (size_t pass = 0; pass <= size_t(session); pass++)
    for (size_t k = 0; k < edges.size(); k++) {
      auto &e = edges[k];
      if (k == i || !e.active || !e.loop)
        continue;
      int a = data.nodes[e.i].session, b = data.nodes[e.j].session;
      if (anchored.count(a))
        anchored.insert(b);
      if (anchored.count(b))
        anchored.insert(a);
    }
  for (auto &n : data.nodes)
    if (!anchored.count(n.session))
      return false;
  edges[i].active = false;
  graph.update(data.nodes, edges, true);
  prune();
  ++data.version;
  return true;
}
} // namespace lixvo
