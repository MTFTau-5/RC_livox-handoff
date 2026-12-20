#include "lixvo/scan_context.hpp"
#include <stdexcept>

namespace lixvo::sc {
void Settings::validate() const {
  if (!(range > 0) || !(voxel > 0) || rings < 1 || sectors < 2 ||
      longitudinal < 2 || lateral < 2 || copies < 1 || shortlist < 1)
    throw std::invalid_argument("invalid Scan Context settings");
}

int polarCell(const Vec &, const Settings &) {
  return -1;
}

Image cartesianView(const Cloud &, const Settings &) {
  throw std::runtime_error(
      "Scan Context++ is disabled. Reconfigure with -DWITH_RESTRICTED_DESCRIPTORS=ON "
      "after reviewing THIRD_PARTY.md");
}

Descriptor describe(const Cloud &, const Settings &) {
  throw std::runtime_error(
      "Scan Context++ is disabled. Reconfigure with -DWITH_RESTRICTED_DESCRIPTORS=ON "
      "after reviewing THIRD_PARTY.md");
}

void Image::keys(bool) {
  invariant.clear();
  variant.clear();
  norms.clear();
}

Alignment compare(const Image &, const Image &, double) {
  throw std::runtime_error(
      "Scan Context++ is disabled. Reconfigure with -DWITH_RESTRICTED_DESCRIPTORS=ON "
      "after reviewing THIRD_PARTY.md");
}

double keyDistance(const Image &, const Image &) {
  throw std::runtime_error(
      "Scan Context++ is disabled. Reconfigure with -DWITH_RESTRICTED_DESCRIPTORS=ON "
      "after reviewing THIRD_PARTY.md");
}
} // namespace lixvo::sc
