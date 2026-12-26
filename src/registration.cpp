#include "lixvo/slam.hpp"
#include "lixvo/frontend_health.hpp"
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <map>
#include <set>

namespace lixvo {
namespace {
using Pair = std::pair<int, int>;
bool spread(const Features &f, const std::vector<Pair> &pairs, bool query = false) {
  Vec center = Vec::Zero();
  for (auto [i, j] : pairs)
    center += f.keys[query ? j : i].p;
  center /= pairs.size();
  Mat scatter = Mat::Zero();
  for (auto [i, j] : pairs) {
    Vec p = f.keys[query ? j : i].p - center;
    scatter += p * p.transpose();
  }
  return Eigen::SelfAdjointEigenSolver<Mat>(scatter).eigenvalues()[1] >= .1 * pairs.size();
}
struct Hypothesis {
  std::array<Pair, 3> pairs;
  double cost;
};
std::vector<Hypothesis> hypotheses(const Features &a, const Features &b, double threshold) {
  std::vector<Hypothesis> out;
  for (auto &t : a.triangles)
    for (auto &q : b.triangles) {
      std::array<int, 3> perm{0, 1, 2};
      do {
        Hypothesis h{};
        bool ok = true;
        for (int k = 0; k < 3; k++) {
          double err = std::abs(t.length[k] - q.length[perm[k]]);
          if (err > .16) {
            ok = false;
            break;
          }
          auto [i, j] = h.pairs[k] = Pair{t.id[k], q.id[perm[k]]};
          double s = dice(a.keys[i].bits, b.keys[j].bits);
          if (s < threshold) {
            ok = false;
            break;
          }
          h.cost += err + .2 * (1 - s);
        }
        if (ok)
          out.push_back(h);
      } while (std::next_permutation(perm.begin(), perm.end()));
    }
  size_t n = std::min<size_t>(160, out.size());
  std::partial_sort(out.begin(), out.begin() + n, out.end(),
                    [](auto &l, auto &r) { return l.cost < r.cost; });
  out.resize(n);
  return out;
}
std::vector<Pair> priorPairs(const Features &a, const Features &b, const Pose &prior,
                             double diceThreshold) {
  struct Candidate {
    int left, right;
    double descriptor, distance;
  };
  std::vector<Candidate> candidates;
  for (int j = 0; j < int(b.keys.size()); ++j) {
    const Vec predicted = prior * b.keys[j].p;
    for (int i = 0; i < int(a.keys.size()); ++i) {
      const double similarity = dice(a.keys[i].bits, b.keys[j].bits);
      if (similarity < diceThreshold)
        continue;
      const double distance = (a.keys[i].p - predicted).norm();
      if (distance <= .60)
        candidates.push_back({i, j, similarity, distance});
    }
  }
  std::sort(candidates.begin(), candidates.end(), [](const Candidate &l, const Candidate &r) {
    if (l.descriptor != r.descriptor)
      return l.descriptor > r.descriptor;
    return l.distance < r.distance;
  });
  std::set<int> left, right;
  std::vector<Pair> pairs;
  for (const auto &candidate : candidates)
    if (!left.count(candidate.left) && !right.count(candidate.right)) {
      left.insert(candidate.left);
      right.insert(candidate.right);
      pairs.emplace_back(candidate.left, candidate.right);
    }
  return pairs;
}
Pose fit(const Features &a, const Features &b, const std::vector<Pair> &pairs) {
  Vec ca = Vec::Zero(), cb = Vec::Zero();
  for (auto [i, j] : pairs) {
    ca += a.keys[i].p;
    cb += b.keys[j].p;
  }
  ca /= pairs.size();
  cb /= pairs.size();
  Mat h = Mat::Zero();
  for (auto [i, j] : pairs)
    h += (a.keys[i].p - ca) * (b.keys[j].p - cb).transpose();
  Eigen::JacobiSVD<Mat> svd(h, Eigen::ComputeFullU | Eigen::ComputeFullV);
  Mat u = svd.matrixU(), vt = svd.matrixV().transpose();
  if ((u * vt).determinant() < 0)
    u.col(2) *= -1;
  Pose z = Pose::Identity();
  z.linear() = u * vt;
  z.translation() = ca - z.linear() * cb;
  return z;
}
struct Plane {
  int n = 0;
  Vec mean = Vec::Zero(), normal = Vec::Zero();
  Mat sum = Mat::Zero();
};
using Grid = std::unordered_map<int64_t, Plane>;
constexpr double cell = .38;
int64_t key(const Vec &p) {
  return int64_t(std::floor(p.x() / cell)) * 10000000000LL + int64_t(std::floor(p.y() / cell)) * 100000 +
         int64_t(std::floor(p.z() / cell));
}
Grid planes(const Cloud &cloud) {
  Grid grid;
  for (auto &p : cloud) {
    auto &c = grid[key(p)];
    ++c.n;
    c.mean += p;
    c.sum += p * p.transpose();
  }
  for (auto &[id, c] : grid) {
    c.mean /= c.n;
    if (c.n < 6)
      continue;
    Eigen::SelfAdjointEigenSolver<Mat> ev(c.sum / c.n - c.mean * c.mean.transpose());
    const auto &v = ev.eigenvalues();
    if (v[1] > .0006 && v[0] < .12 * v[1])
      c.normal = ev.eigenvectors().col(0);
  }
  return grid;
}
// A square room can align the walls perfectly at the wrong yaw. Reproject both
// clouds into the target's frame and check heights only in jointly visible CC bins.
bool contradicts(const sc::Image &target, const Cloud &source, const Pose &z, sc::Settings settings) {
  Cloud placed;
  placed.reserve(source.size());
  for (auto &p : source)
    placed.push_back(z * p);
  auto query = sc::cartesianView(placed, settings);
  int shared = 0, disagree = 0;
  for (size_t i = 0; i < target.bins.size(); i++) {
    if (!target.bins[i] || !query.bins[i])
      continue;
    ++shared;
    if (std::abs(target.bins[i] - query.bins[i]) > .60)
      ++disagree;
  }
  return shared >= 20 && disagree > .30 * shared;
}
std::optional<Match> refine(Pose z, int count, const Grid &grid, const Cloud &sample, double overlap) {
  if (sample.size() < 60)
    return {};
  // In a floor-dominated scan, a large overlap can come from the floor alone.
  // Require the rest of the scene to support the same pose independently.
  std::vector<double> heights;
  heights.reserve(sample.size());
  for (const auto &q : sample)
    heights.push_back(q.z());
  auto middle = heights.begin() + heights.size() / 2;
  std::nth_element(heights.begin(), middle, heights.end());
  const double medianZ = *middle;
  const auto outside = std::count_if(heights.begin(), heights.end(),
                                     [&](double h) { return std::abs(h - medianZ) > .12; });
  const Pose initial = z;
  for (int iter = 0; iter <= 10; iter++) {
    Eigen::Matrix<double, 6, 6> h = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 1> g = Eigen::Matrix<double, 6, 1>::Zero();
    int n = 0, outsideMatches = 0;
    double sse = 0;
    for (auto &q : sample) {
      Vec p = z * q;
      auto base = key(p);
      const Plane *nearest = nullptr;
      double best = .35 * .35;
      for (int i = -1; i <= 1; i++)
        for (int j = -1; j <= 1; j++)
          for (int k = -1; k <= 1; k++) {
            auto it = grid.find(base + 10000000000LL * i + 100000 * j + k);
            if (it == grid.end() || it->second.normal.isZero())
              continue;
            double d = (it->second.mean - p).squaredNorm();
            if (d < best) {
              nearest = &it->second;
              best = d;
            }
          }
      if (!nearest)
        continue;
      const Vec &normal = nearest->normal;
      double r = normal.dot(p - nearest->mean);
      if (std::abs(r) > (iter < 3 ? .22 : .10))
        continue;
      Eigen::Matrix<double, 6, 1> jac;
      jac << p.cross(normal), normal;
      double w = .04 / std::max(.04, std::abs(r));
      h.noalias() += w * jac * jac.transpose();
      g += w * r * jac;
      sse += r * r;
      ++n;
      if (iter == 10 && std::abs(q.z() - medianZ) > .12)
        ++outsideMatches;
    }
    if (n < 60 || n < overlap * sample.size())
      return {};
    // Scale rotation columns to metres at a 3 m lever arm before rank testing.
    Eigen::MatrixXd scaled = h;
    scaled.topRows(3) /= 3;
    scaled.leftCols(3) /= 3;
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(scaled, Eigen::EigenvaluesOnly);
    if (eig.eigenvalues()[0] < .001 * eig.eigenvalues()[5])
      return {};
    if (iter == 10) {
      if (outside * 2 < int(sample.size()) && outsideMatches < overlap * outside)
        return {};
      double rms = std::sqrt(sse / n);
      Pose delta = initial.inverse() * z;
      if (rms > .045 || angle(delta) > .18 || delta.translation().norm() > .35)
        return {};
      // Estimate translation and rotation observability independently. The
      // rotational block is normalized to a 3 m lever arm before conditioning.
      Eigen::Matrix<double, 6, 6> scaled = h;
      scaled.topRows(3) /= 3;
      scaled.leftCols(3) /= 3;
      Eigen::LDLT<Mat6> decomposition(h);
      if (decomposition.info() != Eigen::Success)
        return {};
      Mat6 covariance = decomposition.solve(Mat6::Identity());
      if (!covariance.allFinite())
        return {};
      auto normalizeBlock = [&](int offset) {
        const double trace = covariance.block<3, 3>(offset, offset).trace();
        if (!(trace > 1e-12) || !std::isfinite(trace))
          return false;
        const double scale = std::sqrt(3. / trace);
        covariance.middleRows<3>(offset) *= scale;
        covariance.middleCols<3>(offset) *= scale;
        return true;
      };
      // Preserve weak directions and translation/rotation coupling while
      // setting the nominal block scales in the factor noise model.
      if (!normalizeBlock(0) || !normalizeBlock(3))
        return {};
      Pose inverse = z.inverse();
      Mat6 adjoint = Mat6::Zero();
      adjoint.topLeftCorner<3, 3>() = inverse.linear();
      adjoint.bottomRightCorner<3, 3>() = inverse.linear();
      adjoint.bottomLeftCorner<3, 3>() = skew(inverse.translation()) * inverse.linear();
      covariance = adjoint * covariance * adjoint.transpose();
      if (!normalizeBlock(0) || !normalizeBlock(3))
        return {};
      return Match{z, count, double(n) / sample.size(), rms, covariance, count};
    }
    Eigen::Matrix<double, 6, 1> d = -h.ldlt().solve(g);
    if (!d.allFinite() || d.norm() > .5)
      return {};
    z.prerotate(expSO3(d.head<3>()));
    z.pretranslate(d.tail<3>());
    if (d.norm() < 1e-5 && iter >= 3)
      iter = 9;
  }
  return {};
}
} // namespace
CornerSupport btcCornerSupport(const Features &a, const Features &b, const Pose &z,
                               double minDice) {
  if (a.keys.empty() || b.keys.empty())
    return {};
  // Use the final pose directly. The wider prior-pair search and its relaxed
  // Dice threshold are for initialization only.
  std::vector<std::vector<std::pair<double, int>>> neighbors(b.keys.size());
  for (size_t j = 0; j < b.keys.size(); ++j) {
    const Vec p = z * b.keys[j].p;
    for (size_t i = 0; i < a.keys.size(); ++i) {
      const double d2 = (a.keys[i].p - p).squaredNorm();
      if (d2 < .18 * .18 && dice(a.keys[i].bits, b.keys[j].bits) >= minDice)
        neighbors[j].emplace_back(d2, i);
    }
    std::sort(neighbors[j].begin(), neighbors[j].end());
  }
  // Maximum-cardinality bipartite matching. Reassigning an earlier pair avoids
  // losing a valid match when two query corners share their nearest target.
  std::vector<int> owner(a.keys.size(), -1), seen(a.keys.size(), -1);
  auto augment = [&](auto &&self, int j, int pass) -> bool {
    for (auto [distance, i] : neighbors[j]) {
      if (seen[i] == pass)
        continue;
      seen[i] = pass;
      if (owner[i] < 0 || self(self, owner[i], pass)) {
        owner[i] = j;
        return true;
      }
    }
    return false;
  };
  for (int j = 0; j < int(b.keys.size()); ++j)
    augment(augment, j, j);
  std::vector<Pair> pairs;
  for (int i = 0; i < int(owner.size()); ++i)
    if (owner[i] >= 0)
      pairs.emplace_back(i, owner[i]);
  const bool distributed = pairs.size() >= 4 &&
                           pairs.size() >= .12 * std::min(a.keys.size(), b.keys.size()) &&
                           spread(a, pairs) && spread(b, pairs, true);
  return {int(pairs.size()), distributed};
}

GeometryHealth geometryHealth(const Submap &s) {
  GeometryHealth result;
  result.stamp = s.end;
  Mat information = Mat::Zero();
  for (const auto &[id, plane] : planes(s.cloud)) {
    if (plane.normal.isZero())
      continue;
    information.noalias() += plane.normal * plane.normal.transpose();
    ++result.planes;
  }
  if (result.planes) {
    Eigen::SelfAdjointEigenSolver<Mat> eigen(information);
    if (eigen.info() == Eigen::Success && eigen.eigenvalues()[2] > 0.) {
      result.ratio = std::max(0., eigen.eigenvalues()[0] / eigen.eigenvalues()[2]);
      result.weakest = eigen.eigenvectors().col(0);
    }
  }
  return result;
}

std::vector<Match> verifyCandidates(const Features &a, const Cloud &target, const Features &b,
                                    const Cloud &source, const Config &cfg,
                                    std::optional<Pose> initial, bool seededOnly) {
  // The recovery pass has already tried all triangle hypotheses in the main pass.
  auto all = seededOnly ? std::vector<Hypothesis>{} : hypotheses(a, b, cfg.minDice);
  struct Consensus {
    Pose z;
    int count;
    double error;
  };
  std::vector<Consensus> solutions;
  for (auto &h : all) {
    Pose z = fit(a, b, {h.pairs.begin(), h.pairs.end()});
    std::set<int> left, right;
    std::vector<Pair> in;
    double err = 0;
    for (auto &other : all) {
      double e = 0;
      for (auto [i, j] : other.pairs)
        e = std::max(e, (a.keys[i].p - z * b.keys[j].p).norm());
      if (e > .20)
        continue;
      for (auto [i, j] : other.pairs)
        if (!left.count(i) && !right.count(j)) {
          left.insert(i);
          right.insert(j);
          in.emplace_back(i, j);
          err += e;
        }
    }
    // Require at least two triangles to agree before extending the consensus
    // with independent native corners discarded by the triangle budget.
    if (in.size() < 4)
      continue;
    z = fit(a, b, in);
    for (int j = 0; j < int(b.keys.size()); j++) {
      if (right.count(j))
        continue;
      Vec p = z * b.keys[j].p;
      double nearest = .18 * .18;
      int match = -1;
      for (int i = 0; i < int(a.keys.size()); i++) {
        double d = (a.keys[i].p - p).squaredNorm();
        if (d < nearest && !left.count(i) && dice(a.keys[i].bits, b.keys[j].bits) >= cfg.minDice) {
          nearest = d;
          match = i;
        }
      }
      if (match >= 0) {
        left.insert(match);
        in.emplace_back(match, j);
        err += std::sqrt(nearest);
      }
    }
    if (in.size() < 6 || in.size() < .12 * std::min(a.keys.size(), b.keys.size()))
      continue;
    if (!spread(a, in))
      continue;
    solutions.push_back({fit(a, b, in), int(in.size()), err});
  }
  // BTC corners can survive partial occlusion even when a complete matching
  // triangle does not. The odometry prior narrows candidate pairs, then the
  // fitted pose and point-to-plane check still have to agree independently.
  if (initial) {
    for (double threshold : {cfg.minDice, std::max(.35, cfg.minDice - .15)}) {
      auto pairs = priorPairs(a, b, *initial, threshold);
      if (pairs.size() < 4)
        continue;
      Pose z = fit(a, b, pairs);
      Pose delta = initial->inverse() * z;
      if (delta.translation().norm() > .25 || angle(delta) > .12)
        continue;
      std::vector<Pair> in;
      for (auto [i, j] : pairs)
        if ((a.keys[i].p - z * b.keys[j].p).norm() < .18)
          in.emplace_back(i, j);
      if (in.size() < 4 || in.size() < .12 * std::min(a.keys.size(), b.keys.size()))
        continue;
      if (!spread(a, in))
        continue;
      solutions.push_back({fit(a, b, in), int(in.size()), 0});
      break;
    }
  }
  std::sort(solutions.begin(), solutions.end(),
            [](auto &l, auto &r) { return l.count != r.count ? l.count > r.count : l.error < r.error; });
  // Keep distinct BTC, odometry-guided BTC-corner, and raw odometry starts.
  // Their ICP results compete independently even when their seed poses are
  // close enough to look like the same basin before refinement.
  if (initial)
    solutions.push_back({*initial, 0, 0});
  if (solutions.empty())
    return {};
  auto grid = planes(target);
  auto sample = downsample(source, .14);
  std::optional<sc::Image> heights;
  if (!cfg.legacy)
    heights = sc::cartesianView(target, cfg.context);
  std::vector<Match> results;
  std::vector<Pose> tried;
  size_t descriptorStarts = 0;
  for (auto &solution : solutions) {
    if (solution.count && descriptorStarts >= 4)
      continue;
    if (std::any_of(tried.begin(), tried.end(), [&](const Pose &other) {
          Pose d = other.inverse() * solution.z;
          return d.translation().norm() < .015 && angle(d) < .004;
        }))
      continue;
    tried.push_back(solution.z);
    descriptorStarts += solution.count != 0;
    auto result = refine(solution.z, solution.count, grid, sample, cfg.minOverlap);
    if (!result || (heights && contradicts(*heights, source, result->z, cfg.context)))
      continue;
    const auto sameBasin = std::find_if(results.begin(), results.end(), [&](const Match &other) {
      Pose d = other.z.inverse() * result->z;
      return d.translation().norm() < .03 && angle(d) < .008;
    });
    if (sameBasin == results.end())
      results.push_back(*result);
    else if (result->overlap / (1 + result->rms * 3) >
             sameBasin->overlap / (1 + sameBasin->rms * 3))
      *sameBasin = *result;
  }
  if (cfg.btcPostIcpInliers && !cfg.legacy) {
    for (auto &result : results) {
      const auto support = btcCornerSupport(a, b, result.z, cfg.minDice);
      result.inliers = support.count;
      result.distributed = support.distributed;
    }
  }
  std::sort(results.begin(), results.end(), [](const Match &l, const Match &r) {
    return l.overlap / (1 + l.rms * 3) > r.overlap / (1 + r.rms * 3);
  });
  return results;
}

std::optional<Match> verify(const Features &a, const Cloud &target, const Features &b,
                            const Cloud &source, const Config &cfg, std::optional<Pose> initial) {
  auto results = verifyCandidates(a, target, b, source, cfg, initial);
  if (results.empty())
    return {};
  auto score = [](const Match &m) { return m.overlap / (1 + m.rms * 3); };
  if (results.size() > 1 && score(results[1]) > .96 * score(results[0]))
    return {};
  return results.front();
}
} // namespace lixvo
