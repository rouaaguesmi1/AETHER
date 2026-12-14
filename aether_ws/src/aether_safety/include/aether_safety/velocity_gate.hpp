// Decides how much of a requested velocity is safe to execute.

#ifndef AETHER_SAFETY__VELOCITY_GATE_HPP_
#define AETHER_SAFETY__VELOCITY_GATE_HPP_

#include <vector>

namespace aether_safety
{

struct Point
{
  double x;
  double y;
};

struct Obstacle
{
  Point position;
  bool moving;
};

struct Velocity
{
  double linear;
  double angular;
};

struct GateLimits
{
  // Outer dimensions of the robot, centred on its turning point (m).
  double length = 0.50;
  double width = 0.44;
  // Free space to keep around the robot (m).
  double margin = 0.08;

  double max_forward = 1.0;      // m/s
  double max_reverse = 0.5;      // m/s
  double max_angular = 1.5;      // rad/s

  // Braking the robot can be relied on to achieve. Keep below its real ability.
  double linear_braking = 1.2;   // m/s^2
  double angular_braking = 2.4;  // rad/s^2
  // Time until a new command takes effect at the wheels (s).
  double reaction_time = 0.15;
  // Time between two decisions (s).
  double period = 0.05;
};

struct Decision
{
  Velocity velocity;
  // Share of the (limited) request that was allowed, from 0 to 1.
  double scale;
  // Distance from the robot's outline to the nearest obstacle (m); infinite if none.
  double clearance;
};

// Distance from the outline of a robot at the origin to a point; negative inside.
double signed_distance(const GateLimits & limits, const Point & point);

// Tell moving obstacles from stationary ones by comparing two scans.
//
// Both scans must be in the robot's present frame and in scanning order. A
// point counts as stationary if it lies within the tolerance of a surface seen
// in the earlier scan. Anything that was not visible before counts as moving.
std::vector<Obstacle> find_moving(
  const std::vector<Point> & earlier, const std::vector<Point> & current, double tolerance);

// Find the largest share of a request after which the robot can still stop
// before its outline, grown by the margin, reaches an obstacle.
//
// For each candidate share this predicts what the robot will really do: move
// on at its present velocity since the scan was taken, follow the previous
// command until the new one takes effect, follow the new one until the next
// decision takes effect, then brake. Linear and angular speed are scaled together, so the
// robot slows down along the path it was asked to follow instead of leaving it.
//
// Obstacles are points in the robot's frame at the time of the scan, scan_age
// seconds ago. All are assumed to move as fast as the robot itself, so that two
// robots using this function leave each other room to stop. A moving obstacle
// may come from any direction. A stationary one may start to move, but only
// against the robot's direction of travel: expecting more would prevent the
// robot from passing a wall. This greatly reduces collisions but cannot
// exclude them: anything faster than the robot, or starting to move right
// beside it, can still touch it.
//
// A robot that is already closer to something than the margin may still move,
// as long as it gets no closer and keeps a small minimum distance.
Decision limit_velocity(
  const GateLimits & limits, const Velocity & request, const Velocity & current,
  const Velocity & previous_command, const std::vector<Obstacle> & obstacles, double scan_age);

}  // namespace aether_safety

#endif  // AETHER_SAFETY__VELOCITY_GATE_HPP_
