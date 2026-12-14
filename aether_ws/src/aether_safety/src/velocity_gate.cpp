#include "aether_safety/velocity_gate.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace aether_safety
{
namespace
{

constexpr double kTimeStep = 0.02;        // s
constexpr int kCandidates = 20;
// Approaching by less than this does not count as getting closer (m).
constexpr double kTolerance = 2e-4;
// Distance that must remain even when the margin is already used up (m).
constexpr double kMinimumDistance = 0.02;

struct Motion
{
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  Velocity velocity{0.0, 0.0};

  void advance(const GateLimits & limits, const Velocity & target, double dt)
  {
    const double dv = limits.linear_braking * dt;
    const double dw = limits.angular_braking * dt;
    velocity.linear += std::clamp(target.linear - velocity.linear, -dv, dv);
    velocity.angular += std::clamp(target.angular - velocity.angular, -dw, dw);
    const double heading = yaw + velocity.angular * dt / 2;
    x += velocity.linear * std::cos(heading) * dt;
    y += velocity.linear * std::sin(heading) * dt;
    yaw += velocity.angular * dt;
  }

  bool stopped() const
  {
    return std::abs(velocity.linear) < 1e-6 && std::abs(velocity.angular) < 1e-6;
  }

  Point see(const Point & point) const
  {
    const double c = std::cos(yaw), s = std::sin(yaw);
    const double dx = point.x - x, dy = point.y - y;
    return {c * dx + s * dy, -s * dx + c * dy};
  }
};

struct Watched
{
  Point point;
  bool moving;
  double at_scan;  // distance when the scan was taken
  double now;      // distance at the robot's present position
  double keep;     // distance that must remain in the end
};

bool is_safe(const GateLimits & limits, const Motion & motion, const std::vector<Watched> & points)
{
  return std::all_of(
    points.begin(), points.end(), [&](const Watched & watched) {
      const double distance = signed_distance(limits, motion.see(watched.point));
      if (distance >= watched.now - kTolerance) {
        return true;  // not getting closer
      }
      if (watched.moving) {
        // The obstacle may have come as much closer as the robot has.
        return distance - std::max(watched.at_scan - distance, 0.0) >= watched.keep;
      }
      // The obstacle may have moved as far as the robot, in the opposite direction.
      const Point met{watched.point.x - motion.x, watched.point.y - motion.y};
      return signed_distance(limits, motion.see(met)) >= watched.keep;
    });
}

double distance_to_segment(const Point & point, const Point & a, const Point & b)
{
  const double dx = b.x - a.x, dy = b.y - a.y;
  const double squared = dx * dx + dy * dy;
  const double t = squared > 0.0 ?
    std::clamp(((point.x - a.x) * dx + (point.y - a.y) * dy) / squared, 0.0, 1.0) : 0.0;
  return std::hypot(point.x - (a.x + t * dx), point.y - (a.y + t * dy));
}

}  // namespace

std::vector<Obstacle> find_moving(
  const std::vector<Point> & earlier, const std::vector<Point> & current, double tolerance)
{
  // Neighbouring points further apart than this belong to different surfaces (m).
  constexpr double kLargestGap = 0.3;

  std::vector<Obstacle> result;
  result.reserve(current.size());
  for (const Point & point : current) {
    bool moving = true;
    for (size_t i = 0; i < earlier.size() && moving; ++i) {
      const Point & a = earlier[i];
      const Point & b = earlier[(i + 1) % earlier.size()];
      const bool connected = std::hypot(b.x - a.x, b.y - a.y) < kLargestGap;
      moving = distance_to_segment(point, a, connected ? b : a) > tolerance;
    }
    result.push_back({point, moving});
  }
  return result;
}

double signed_distance(const GateLimits & limits, const Point & point)
{
  const double dx = std::abs(point.x) - limits.length / 2;
  const double dy = std::abs(point.y) - limits.width / 2;
  const double outside = std::hypot(std::max(dx, 0.0), std::max(dy, 0.0));
  return outside + std::min(std::max(dx, dy), 0.0);
}

Decision limit_velocity(
  const GateLimits & limits, const Velocity & request, const Velocity & current,
  const Velocity & previous_command, const std::vector<Obstacle> & obstacles, double scan_age)
{
  // Where the robot is now, relative to where it was when the scan was taken.
  Motion now;
  now.velocity = current;
  const int age_steps = static_cast<int>(std::ceil(std::max(scan_age, 0.0) / kTimeStep));
  for (int i = 0; i < age_steps; ++i) {
    now.advance(limits, current, scan_age / age_steps);
  }

  Decision decision{{0.0, 0.0}, 0.0, std::numeric_limits<double>::infinity()};
  for (const Obstacle & obstacle : obstacles) {
    decision.clearance =
      std::min(decision.clearance, signed_distance(limits, now.see(obstacle.position)));
  }
  if (!std::isfinite(request.linear) || !std::isfinite(request.angular)) {
    return decision;
  }

  // Apply the speed limits with one common factor, to keep the path's curvature.
  double factor = 1.0;
  const double max_linear = request.linear >= 0.0 ? limits.max_forward : limits.max_reverse;
  if (std::abs(request.linear) > max_linear) {
    factor = std::min(factor, max_linear / std::abs(request.linear));
  }
  if (std::abs(request.angular) > limits.max_angular) {
    factor = std::min(factor, limits.max_angular / std::abs(request.angular));
  }
  const Velocity wanted{request.linear * factor, request.angular * factor};

  // Only points within reach before standstill matter.
  const double corner = std::hypot(limits.length, limits.width) / 2;
  const double linear = std::max(
    {std::abs(current.linear), std::abs(previous_command.linear), std::abs(wanted.linear)});
  const double angular = std::max(
    {std::abs(current.angular), std::abs(previous_command.angular), std::abs(wanted.angular)});
  const double duration = 2 * limits.reaction_time + limits.period +
    std::max(linear / limits.linear_braking, angular / limits.angular_braking);
  const double reach =
    limits.margin + 2 * (linear + angular * corner) * (duration + std::max(scan_age, 0.0));

  const double keep = std::clamp(
    decision.clearance - kTolerance, std::min(kMinimumDistance, limits.margin), limits.margin);
  std::vector<Watched> watched;
  for (const Obstacle & obstacle : obstacles) {
    const Point & point = obstacle.position;
    const double distance = signed_distance(limits, now.see(point));
    if (distance < reach) {
      watched.push_back({point, obstacle.moving, signed_distance(limits, point), distance, keep});
    }
  }
  if (watched.empty()) {
    decision.scale = 1.0;
    decision.velocity = wanted;
    return decision;
  }

  // Until the new command takes effect, every candidate moves in the same way.
  Motion start = now;
  const int delay_steps = static_cast<int>(std::ceil(limits.reaction_time / kTimeStep));
  bool safe_until_effect = true;
  for (int i = 0; i < delay_steps && safe_until_effect; ++i) {
    start.advance(limits, previous_command, limits.reaction_time / delay_steps);
    safe_until_effect = is_safe(limits, start, watched);
  }
  if (!safe_until_effect) {
    return decision;
  }

  // A command stays active until the next decision has taken effect. Checking
  // that whole time guarantees that braking is still an option at that decision.
  const double hold = limits.period + limits.reaction_time;
  const int hold_steps = static_cast<int>(std::ceil(hold / kTimeStep));
  for (int candidate = kCandidates; candidate > 0; --candidate) {
    const double scale = static_cast<double>(candidate) / kCandidates;
    const Velocity command{wanted.linear * scale, wanted.angular * scale};
    Motion motion = start;
    bool safe = true;
    for (int i = 0; i < hold_steps && safe; ++i) {
      motion.advance(limits, command, hold / hold_steps);
      safe = is_safe(limits, motion, watched);
    }
    while (safe && !motion.stopped()) {
      motion.advance(limits, {0.0, 0.0}, kTimeStep);
      safe = is_safe(limits, motion, watched);
    }
    if (safe) {
      decision.scale = scale;
      decision.velocity = command;
      return decision;
    }
  }
  return decision;
}

}  // namespace aether_safety
