// C++ adaptation of KAIST / Naver Labs Scan Context++ (T-RO), CC BY-NC-SA 4.0.
// Reference functions are in third_party/scancontext_tro/tro2022/scancontext.
#include "lixvo/scan_context.hpp"
#include <algorithm>
#include <numeric>
#include <stdexcept>

namespace lixvo::sc {
void Settings::validate() const {
  if (!(range > 0 && range <= 500 && std::isfinite(height) && voxel >= .005 && voxel <= 5 &&
        shift >= 0 && shift <= range && searchRatio >= 0 && searchRatio <= 1) ||
      rings < 1 || rings > 256 || sectors < 2 || sectors > 512 || longitudinal < 2 ||
      longitudinal > 256 || lateral < 2 || lateral > 512 || copies < 1 || copies > 7 || shortlist < 1)
    throw std::invalid_argument("invalid Scan Context++ settings");
}
void Image::keys(bool count) {
  if (rows < 1 || cols < 1 || bins.size() != size_t(rows) * cols)
    throw std::invalid_argument("invalid SC++ grid");
  invariant.assign(rows, 0);
  variant.assign(cols, 0);
  norms.assign(cols, 0);
  for (int j = 0; j < cols; j++) {
    for (int i = 0; i < rows; i++) {
      const double v = at(i, j);
      invariant[i] += count ? double(v != 0) : v / cols;
      variant[j] += v / rows;
      norms[j] += v * v;
    }
    norms[j] = std::sqrt(norms[j]);
  }
}
int polarCell(const Vec &p, const Settings &s) {
  if (p.x() == 0 && p.y() == 0)
    return -1;
  double theta = std::atan2(p.y(), p.x());
  if (theta < 0)
    theta += 2 * M_PI;
  // MATLAB uses floor for rings, ceil for sectors, and clamps distant points.
  const double radius = std::hypot(p.x(), p.y());
  int ring = radius >= s.range ? s.rings - 1 : int(radius / (s.range / s.rings));
  ring = std::min(ring, s.rings - 1);
  int sector = std::clamp(int(std::ceil(theta / (2 * M_PI / s.sectors))) - 1, 0, s.sectors - 1);
  return ring * s.sectors + sector;
}
namespace {
Image polar(const Cloud &cloud, const Settings &s, Vec origin) {
  Image img(s.rings, s.sectors);
  std::vector<int> hits(img.bins.size());
  for (const Vec &p : cloud) {
    int cell = polarCell(p - origin, s);
    if (cell < 0)
      continue;
    float &z = img.at(cell / s.sectors, cell % s.sectors);
    if (hits[cell]++ == 0 || p.z() > z)
      z = p.z();
  }
  for (int k = 0; k < int(hits.size()); k++)
    if (hits[k] < 5)
      img.at(k / s.sectors, k % s.sectors) = 0;
  img.keys(s.countKey);
  return img;
}
Image cartesian(const Cloud &cloud, const Settings &s, bool reverse) {
  Image img(s.longitudinal, s.lateral);
  const double dx = 2 * s.range / img.rows, dy = 2 * s.range / img.cols;
  for (const Vec &p : cloud) {
    if (!p.x() || !p.y() || std::abs(p.x()) >= s.range || std::abs(p.y()) >= s.range)
      continue;
    // sign(x)*floor(abs(x)/unit) in ptcloud2cartcontext.m is truncation toward zero.
    const int sign = reverse ? -1 : 1;
    const int row = img.rows / 2 + sign * int(p.x() / dx), col = img.cols / 2 + sign * int(p.y() / dy);
    if (row < 0 || row >= img.rows || col < 0 || col >= img.cols)
      continue;
    float &z = img.at(row, col);
    z = std::max(z, float(p.z()));
  }
  img.keys(s.countKey);
  return img;
}
Cloud prepare(const Cloud &leveled, const Settings &s) {
  s.validate();
  Cloud points = leveled;
  for (auto &p : points)
    p.z() += s.height;
  return downsample(points, s.voxel);
}
} // namespace
Image cartesianView(const Cloud &points, const Settings &s) {
  return cartesian(prepare(points, s), s, false);
}
Descriptor describe(const Cloud &leveled, const Settings &s) {
  auto points = prepare(leveled, s);
  Descriptor d;
  // ptcloud2polarcontextAug: express the SAME downsampled points in each displaced frame.
  const int moves[][2] = {{0, 0}, {0, -1}, {0, 1}, {-1, -1}, {1, -1}, {-1, 1}, {1, 1}};
  for (int k = 0; k < s.copies; k++)
    d.pc.push_back(polar(points, s, s.shift * Vec(moves[k][0], moves[k][1], 0)));
  d.cc.push_back(cartesian(points, s, false));
  if (s.copies > 1)
    d.cc.push_back(cartesian(points, s, true));
  return d;
}
double keyDistance(const Image &a, const Image &b) {
  if (a.rows != b.rows || a.cols != b.cols || a.invariant.empty() || b.invariant.empty())
    throw std::invalid_argument("incompatible SC++ keys");
  double dist = 0;
  for (int i = 0; i < a.rows; i++) {
    double e = a.invariant[i] - b.invariant[i];
    dist += e * e;
  }
  return dist;
}
Alignment compare(const Image &q, const Image &c, double ratio) {
  if (q.cols != c.cols || q.rows != c.rows || q.norms.empty() || c.norms.empty() ||
      !(ratio >= 0 && ratio <= 1))
    throw std::invalid_argument("incompatible SC++ inputs");
  const int n = q.cols;
  int init = 0;
  double minError = std::numeric_limits<double>::infinity();
  // alignUsingSectorKey: preserve the upstream search and tie order, 1..N.
  for (int k = 1; k <= n; k++) {
    double e = 0;
    for (int j = 0; j < n; j++) {
      double v = q.variant[j] - c.variant[(j + n - k) % n];
      e += v * v;
    }
    if (e < minError) {
      minError = e;
      init = k;
    }
  }
  std::vector<int> shifts;
  if (ratio == 1)
    for (int i = 1; i <= n; i++)
      shifts.push_back(i);
  else {
    shifts.push_back(init);
    for (int i = 1; i <= int(std::ceil(.5 * ratio * n)); i++) {
      shifts.push_back((init - i) % n);
      shifts.push_back((init + i) % n);
    }
    std::sort(shifts.begin(), shifts.end());
  }
  Alignment best;
  for (int k : shifts) {
    double sum = 0;
    int used = 0;
    for (int j = 0; j < n; j++) {
      int col = (j + n - k) % n;
      double denom = q.norms[j] * c.norms[col];
      if (denom == 0)
        continue;
      double dot = 0;
      for (int i = 0; i < q.rows; i++)
        dot += double(q.at(i, j)) * c.at(i, col);
      sum += dot / denom;
      ++used;
    }
    if (!used)
      continue;
    double dist = 1 - std::clamp(sum / used, -1., 1.);
    if (!best.engaged || dist < best.distance)
      best = {dist, k, used};
  }
  return best;
}
} // namespace lixvo::sc
