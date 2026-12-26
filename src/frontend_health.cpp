#include "lixvo/frontend_health.hpp"

namespace lixvo {
void FrontendHealth::duration(Time now) {
  if (state.level == Level::Ok || state.level == Level::Waiting)
    unhealthySince.reset();
  else if (!unhealthySince)
    unhealthySince = now;
  state.unhealthySeconds = unhealthySince ? std::max(0., double(now - *unhealthySince) / second) : 0.;
}

void FrontendHealth::fault(const char *reason) {
  state.good = 0;
  ++state.bad;
  state.reason = reason;
  state.level = state.bad >= 3 || state.level == Level::Lost ? Level::Lost : Level::Degraded;
  duration(lastArrival);
}

void FrontendHealth::invalid(Time now) {
  lastArrival = now;
  state.age = 0;
  state.positionInnovation.reset();
  state.rotationInnovation.reset();
  ++state.rejected;
  fault("invalid_odom");
}

void FrontendHealth::observe(Time now, Time stamp, const Pose &lio,
                             const std::optional<Pose> &prediction, bool accepted) {
  if (!lio.matrix().allFinite()) {
    invalid(now);
    return;
  }
  lastArrival = now;
  state.age = 0;
  state.positionInnovation.reset();
  state.rotationInnovation.reset();
  if (!accepted)
    ++state.rejected;
  if (state.stamp && stamp <= *state.stamp) {
    fault("nonmonotonic_stamp");
    return;
  }
  const double dt = state.stamp ? double(stamp - *state.stamp) / second : 0.;
  const Pose step = previous.inverse() * lio;
  previous = lio;
  state.stamp = stamp;
  if (prediction) {
    const Pose delta = prediction->inverse() * lio;
    state.positionInnovation = delta.translation().norm();
    state.rotationInnovation = angle(delta);
  }
  if (!accepted)
    fault("eskf_rejected");
  else if (dt > .30)
    fault("odom_gap");
  else if (prediction && (!prediction->matrix().allFinite() ||
                          *state.positionInnovation > .20 || *state.rotationInnovation > .12))
    fault("imu_innovation");
  else if (dt > 0 && (step.translation().norm() > 8. * dt || angle(step) > 6. * dt))
    fault("pose_jump");
  else {
    state.bad = 0;
    ++state.good;
    if (state.level == Level::Waiting || state.level == Level::Ok || state.good >= 5) {
      state.level = Level::Ok;
      state.reason = "tracking";
    } else
      state.reason = "recovering";
    duration(now);
  }
}

void FrontendHealth::poll(Time now) {
  state.age = std::max(0., double(now - lastArrival) / second);
  if (state.age >= (state.stamp ? 1. : 3.)) {
    state.good = 0;
    state.level = Level::Lost;
    state.reason = "odom_timeout";
  }
  duration(now);
}
} // namespace lixvo
