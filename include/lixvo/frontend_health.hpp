#pragma once
#include "core.hpp"

namespace lixvo {
// Translation observability from the distribution of planar normals in the
// window endpoint frame. This is an independent geometry diagnostic.
struct GeometryHealth {
  Time stamp = 0;
  size_t planes = 0;
  double ratio = 0;
  Vec weakest = Vec::Zero();
  bool degraded() const { return planes < 10 || ratio < .01; }
};
GeometryHealth geometryHealth(const Submap &);

// The sensor stamp is used for kinematics. A separate clock detects a silent
// stream even when no more sensor messages arrive.
class FrontendHealth {
public:
  enum class Level { Waiting, Ok, Degraded, Lost };
  struct Status {
    Level level = Level::Waiting;
    const char *reason = "waiting";
    unsigned bad = 0, good = 0;
    size_t rejected = 0;
    std::optional<Time> stamp;
    std::optional<double> positionInnovation, rotationInnovation;
    double age = 0, unhealthySeconds = 0;
  };
  explicit FrontendHealth(Time now) : lastArrival(now) {}
  const Status &status() const { return state; }
  void observe(Time now, Time stamp, const Pose &lio, const std::optional<Pose> &prediction = {},
               bool accepted = true);
  void invalid(Time now);
  void poll(Time now);

private:
  Time lastArrival;
  std::optional<Time> unhealthySince;
  Pose previous = Pose::Identity();
  Status state;
  void fault(const char *reason);
  void duration(Time now);
};
} // namespace lixvo
