#include "lixvo/slam.hpp"
#include <stdexcept>

namespace lixvo {
Features extract(const Submap &s, const Config &c) {
  if (!c.legacy)
    throw std::runtime_error(
        "BTC and Scan Context++ are disabled. Reconfigure with "
        "-DWITH_RESTRICTED_DESCRIPTORS=ON after reviewing THIRD_PARTY.md");
  return legacyExtract(s, c);
}
} // namespace lixvo
