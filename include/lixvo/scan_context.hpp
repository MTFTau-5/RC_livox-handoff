// C++ adaptation of KAIST / Naver Labs Scan Context++ (T-RO), CC BY-NC-SA 4.0.
// See third_party/scancontext_tro/README.md and THIRD_PARTY.md.
#pragma once
#include "core.hpp"

namespace lixvo::sc {
struct Settings {
  double range = 12, height = 1.9, voxel = .15, shift = 1., searchRatio = .1;
  int rings = 12, sectors = 48, longitudinal = 24, lateral = 24;
  int copies = 3, shortlist = 10;
  bool countKey = false;
  void validate() const;
};
// Column-major: a column is a sector in PC or a lateral bin in CC.
struct Image {
  int rows = 0, cols = 0;
  std::vector<float> bins;
  std::vector<double> invariant, variant, norms;
  Image() = default;
  Image(int r, int c) : rows(r), cols(c), bins(r * c) {}
  float &at(int r, int c) { return bins[c * rows + r]; }
  float at(int r, int c) const { return bins[c * rows + r]; }
  void keys(bool count = false);
};
struct Descriptor {
  std::vector<Image> pc, cc;
};
struct Alignment {
  double distance = 1;
  int shift = 0, engaged = 0;
};
int polarCell(const Vec &, const Settings &);
Image cartesianView(const Cloud &, const Settings &);
Descriptor describe(const Cloud &leveled, const Settings &);
// Positive shift moves the candidate's columns to the right to match query.
Alignment compare(const Image &query, const Image &candidate, double searchRatio);
double keyDistance(const Image &a, const Image &b);
} // namespace lixvo::sc
