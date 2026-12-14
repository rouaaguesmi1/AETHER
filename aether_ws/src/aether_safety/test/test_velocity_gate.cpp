#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <vector>

#include "aether_safety/velocity_gate.hpp"

using aether_safety::Decision;
using aether_safety::find_moving;
using aether_safety::GateLimits;
using aether_safety::limit_velocity;
using aether_safety::Obstacle;
using aether_safety::Point;
using aether_safety::signed_distance;
using aether_safety::Velocity;

namespace
{
const GateLimits kLimits;
constexpr double kFront = 0.25;

std::vector<Obstacle> stationary(const std::vector<Point> & points)
{
  return find_moving(points, points, 0.01);
}

// The decision for a robot already moving as requested, which is the hardest
// steady case.
Decision decide(const Velocity & request, const std::vector<Point> & obstacles, double age = 0.0)
{
  const Velocity settled = limit_velocity(kLimits, request, {}, {}, {}, 0.0).velocity;
  return limit_velocity(kLimits, request, settled, settled, stationary(obstacles), age);
}

Decision from_rest(const Velocity & request, const std::vector<Point> & obstacles)
{
  return limit_velocity(kLimits, request, {0.0, 0.0}, {0.0, 0.0}, stationary(obstacles), 0.0);
}
}  // namespace

TEST(SignedDistance, MeasuresFromTheOutline)
{
  EXPECT_NEAR(signed_distance(kLimits, {1.25, 0.0}), 1.0, 1e-9);
  EXPECT_NEAR(signed_distance(kLimits, {0.0, -0.32}), 0.10, 1e-9);
  EXPECT_NEAR(signed_distance(kLimits, {0.25 + 0.3, 0.22 + 0.4}), 0.5, 1e-9);
  EXPECT_LT(signed_distance(kLimits, {0.0, 0.0}), 0.0);
}

TEST(VelocityGate, LeavesSafeCommandsUnchanged)
{
  const Decision decision = decide({0.8, 0.4}, {{5.0, 0.0}});
  EXPECT_DOUBLE_EQ(decision.velocity.linear, 0.8);
  EXPECT_DOUBLE_EQ(decision.velocity.angular, 0.4);
  EXPECT_DOUBLE_EQ(decision.scale, 1.0);
}

TEST(VelocityGate, AppliesSpeedLimitsWithoutChangingThePath)
{
  const Decision decision = decide({4.0, 2.0}, {});
  EXPECT_DOUBLE_EQ(decision.velocity.linear, 1.0);
  EXPECT_DOUBLE_EQ(decision.velocity.angular, 0.5);
  EXPECT_DOUBLE_EQ(decide({-4.0, 0.0}, {}).velocity.linear, -0.5);
}

TEST(VelocityGate, RefusesCommandsThatAreNotNumbers)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const Velocity & bad : {Velocity{nan, 0.0}, Velocity{0.5, nan}}) {
    const Decision decision = decide(bad, {});
    EXPECT_EQ(decision.velocity.linear, 0.0);
    EXPECT_EQ(decision.velocity.angular, 0.0);
  }
}

TEST(VelocityGate, IgnoresObstaclesBesideThePath)
{
  const std::vector<Point> corridor = {{0.5, 0.35}, {0.5, -0.35}, {1.0, 0.35}, {1.0, -0.35}};
  EXPECT_DOUBLE_EQ(decide({0.6, 0.0}, corridor).scale, 1.0);
}

TEST(VelocityGate, StopsInFrontOfAnObstacleButAllowsBackingAway)
{
  const std::vector<Point> wall = {{kFront + 0.03, 0.0}};
  EXPECT_LT(from_rest({0.5, 0.0}, wall).velocity.linear, 0.05);
  EXPECT_DOUBLE_EQ(from_rest({-0.3, 0.0}, wall).velocity.linear, -0.3);
}

TEST(VelocityGate, PreventsCornersFromSwingingIntoAWall)
{
  // The wall is clear of the side, but not of the corners when turning.
  std::vector<Point> wall;
  for (double x = -1.0; x <= 1.0; x += 0.02) {
    wall.push_back({x, 0.22 + 0.07});
  }
  EXPECT_DOUBLE_EQ(from_rest({0.3, 0.0}, wall).scale, 1.0);
  EXPECT_LT(from_rest({0.0, 1.0}, wall).scale, 0.5);
}

TEST(VelocityGate, TakesTheRobotsMomentumIntoAccount)
{
  // Turning on the spot is harmless here for a robot at rest. One at full
  // speed would slide forward while it turns, so it must brake instead.
  const std::vector<Point> wall = {{kFront + 0.60, 0.0}};
  const Velocity turn{0.0, 1.0};
  EXPECT_DOUBLE_EQ(from_rest(turn, wall).scale, 1.0);
  const Velocity fast{1.0, 0.0};
  EXPECT_EQ(limit_velocity(kLimits, turn, fast, fast, stationary(wall), 0.0).scale, 0.0);
}

TEST(VelocityGate, SlowsDownEarlierWhenTheScanIsOld)
{
  const std::vector<Point> wall = {{kFront + 1.9, 0.0}};
  const double fresh = decide({1.0, 0.0}, wall).velocity.linear;
  const double old = decide({1.0, 0.0}, wall, 0.3).velocity.linear;
  EXPECT_LT(old, fresh);
}

// Drive a robot with the assumed delay and braking through random obstacles and
// commands. Whatever is requested, its outline must never reach an obstacle.
TEST(VelocityGate, RobotNeverTouchesAStationaryObstacle)
{
  std::mt19937 random(7);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  constexpr double kDt = 0.01;
  const int delay_steps = static_cast<int>(kLimits.reaction_time / kDt);
  double closest_stop = std::numeric_limits<double>::infinity();
  int limited = 0;

  for (int run = 0; run < 300; ++run) {
    std::vector<Point> world;
    while (world.size() < 12) {
      const Point point{3.0 * unit(random), 3.0 * unit(random)};
      if (std::hypot(point.x, point.y) > 0.6) {
        world.push_back(point);
      }
    }
    double x = 0.0, y = 0.0, yaw = 0.0;
    Velocity actual{0.0, 0.0};
    Velocity request{unit(random), 1.5 * unit(random)};
    std::vector<Velocity> in_transit(delay_steps, Velocity{0.0, 0.0});

    for (int step = 0; step < 600; ++step) {
      if (step % 100 == 0) {
        request = {unit(random), 1.5 * unit(random)};
      }
      std::vector<Point> seen;
      for (const Point & point : world) {
        const double dx = point.x - x, dy = point.y - y;
        const double c = std::cos(yaw), s = std::sin(yaw);
        seen.push_back({c * dx + s * dy, -s * dx + c * dy});
      }
      const Decision decision = limit_velocity(
        kLimits, request, actual, in_transit.back(), stationary(seen), 0.0);
      ASSERT_GT(decision.clearance, 0.0) << "run " << run << ", step " << step;
      closest_stop = std::min(closest_stop, decision.clearance);
      limited += decision.scale < 1.0;

      in_transit.push_back(decision.velocity);
      const Velocity target = in_transit.front();
      in_transit.erase(in_transit.begin());
      const double dv = kLimits.linear_braking * kDt, dw = kLimits.angular_braking * kDt;
      actual.linear += std::clamp(target.linear - actual.linear, -dv, dv);
      actual.angular += std::clamp(target.angular - actual.angular, -dw, dw);
      x += actual.linear * std::cos(yaw) * kDt;
      y += actual.linear * std::sin(yaw) * kDt;
      yaw += actual.angular * kDt;
    }
  }
  EXPECT_GT(closest_stop, kLimits.margin / 4);
  // The test means nothing unless the gate often had to act.
  EXPECT_GT(limited, 5000);
  std::cout << "smallest clearance: " << closest_stop << " m" << std::endl;
}

TEST(FindMoving, KnowsWallsFromMovingObjects)
{
  std::vector<Point> wall_before, wall_now;
  for (double y = -1.0; y <= 1.0; y += 0.1) {
    wall_before.push_back({2.0, y});
    wall_now.push_back({2.01, 0.95 * y});  // other points of the same wall, with noise
  }
  for (const Obstacle & obstacle : find_moving(wall_before, wall_now, 0.05)) {
    EXPECT_FALSE(obstacle.moving) << obstacle.position.y;
  }
  std::vector<Point> closer;
  for (const Point & point : wall_before) {
    closer.push_back({point.x - 0.1, point.y});
  }
  for (const Obstacle & obstacle : find_moving(wall_before, closer, 0.05)) {
    EXPECT_TRUE(obstacle.moving);
  }
  EXPECT_TRUE(find_moving({}, {{1.0, 0.0}}, 0.05).front().moving);
}

TEST(VelocityGate, GivesMovingObstaclesMoreRoom)
{
  const std::vector<Obstacle> parked = {{{0.6, 0.38}, false}};
  const std::vector<Obstacle> moving = {{{0.6, 0.38}, true}};
  const Velocity go{0.6, 0.0};
  EXPECT_DOUBLE_EQ(limit_velocity(kLimits, go, go, go, parked, 0.0).scale, 1.0);
  EXPECT_LT(limit_velocity(kLimits, go, go, go, moving, 0.0).scale, 1.0);
}

// Two robots, both behind a gate, are steered at random and often straight at
// each other. Their scans are up to 0.1 s old, as with a 10 Hz LiDAR.
//
// The gate cannot rule out every contact: two robots that stand side by side
// and start turning into each other at the same moment each learn too late
// that the other has begun to move. Such a contact can be hard: the simulated
// outlines, which pass through each other, overlap by up to 13 cm in 3000 runs.
// This test therefore bounds only how often it happens.
TEST(VelocityGate, TwoGatedRobotsRarelyTouch)
{
  struct Robot
  {
    Robot(double x_, double y_, double yaw_)
    : x(x_), y(y_), yaw(yaw_) {}
    double x, y, yaw;
    Velocity actual{0.0, 0.0};
    Velocity request{0.0, 0.0};
    Velocity command{0.0, 0.0};
    std::vector<Velocity> in_transit;
    std::vector<Obstacle> scan;
    int scan_step = 0;
    std::vector<std::vector<Point>> history;  // what it saw, in world coordinates
  };
  // Points on the sides of a robot that face the viewer, in scanning order.
  const auto outline = [](const Robot & robot, const Robot & viewer) {
      std::vector<Point> points;
      const double c = std::cos(robot.yaw), s = std::sin(robot.yaw);
      const double l = kLimits.length / 2, w = kLimits.width / 2;
      const double vx = c * (viewer.x - robot.x) + s * (viewer.y - robot.y);
      const double vy = -s * (viewer.x - robot.x) + c * (viewer.y - robot.y);
      const Point corners[5] = {{l, -w}, {l, w}, {-l, w}, {-l, -w}, {l, -w}};
      const bool visible[4] = {vx > l, vy > w, vx < -l, vy < -w};
      for (int side = 0; side < 4; ++side) {
        for (int i = 0; visible[side] && i <= 20; ++i) {
          const double t = i / 20.0;
          const double a = corners[side].x + t * (corners[side + 1].x - corners[side].x);
          const double b = corners[side].y + t * (corners[side + 1].y - corners[side].y);
          points.push_back({robot.x + c * a - s * b, robot.y + s * a + c * b});
        }
      }
      return points;
    };
  const auto in_frame_of = [](const Robot & robot, const std::vector<Point> & world) {
      std::vector<Point> points;
      const double c = std::cos(robot.yaw), s = std::sin(robot.yaw);
      for (const Point & point : world) {
        const double dx = point.x - robot.x, dy = point.y - robot.y;
        points.push_back({c * dx + s * dy, -s * dx + c * dy});
      }
      return points;
    };

  std::mt19937 random(11);
  std::uniform_real_distribution<double> unit(-1.0, 1.0);
  constexpr double kDt = 0.01;
  double closest = std::numeric_limits<double>::infinity();
  int limited = 0;
  int touches = 0;
  constexpr int kRuns = 500;
  for (int run = 0; run < kRuns; ++run) {
    double closest_in_run = std::numeric_limits<double>::infinity();
    Robot robots[2] = {{-1.5, 0.3 * unit(random), 0.0}, {1.5, 0.3 * unit(random), M_PI}};
    for (Robot & robot : robots) {
      robot.in_transit.assign(static_cast<int>(kLimits.reaction_time / kDt), {0.0, 0.0});
    }
    const int offset = run % 10;  // the two LiDARs are not synchronised
    for (int step = 0; step < 800; ++step) {
      for (int i = 0; i < 2; ++i) {
        Robot & robot = robots[i];
        const Robot & other = robots[1 - i];
        if ((step + i * offset) % 10 == 0) {
          robot.history.push_back(outline(other, robot));
          const size_t count = robot.history.size();
          robot.scan = find_moving(
            in_frame_of(robot, robot.history[count > 3 ? count - 4 : 0]),
            in_frame_of(robot, robot.history.back()), 0.05);
          robot.scan_step = step;
        }
        if (step % 80 == 0) {
          // Half of the time, head straight for the other robot.
          const double bearing = std::remainder(
            std::atan2(other.y - robot.y, other.x - robot.x) - robot.yaw, 2 * M_PI);
          robot.request = unit(random) > 0 ?
            Velocity{0.9, std::clamp(bearing, -1.0, 1.0)} :
            Velocity{unit(random), 1.5 * unit(random)};
        }
        if ((step + 2 * i) % 5 == 0) {
          const Decision decision = limit_velocity(
            kLimits, robot.request, robot.actual, robot.command, robot.scan,
            (step - robot.scan_step) * kDt);
          robot.command = decision.velocity;
          limited += decision.scale < 1.0;
        }
      }
      for (int i = 0; i < 2; ++i) {
        Robot & robot = robots[i];
        robot.in_transit.push_back(robot.command);
        const Velocity target = robot.in_transit.front();
        robot.in_transit.erase(robot.in_transit.begin());
        const double dv = kLimits.linear_braking * kDt, dw = kLimits.angular_braking * kDt;
        robot.actual.linear += std::clamp(target.linear - robot.actual.linear, -dv, dv);
        robot.actual.angular += std::clamp(target.angular - robot.actual.angular, -dw, dw);
        robot.x += robot.actual.linear * std::cos(robot.yaw) * kDt;
        robot.y += robot.actual.linear * std::sin(robot.yaw) * kDt;
        robot.yaw += robot.actual.angular * kDt;
      }
      for (int i = 0; i < 2; ++i) {
        for (const Point & point :
          in_frame_of(robots[i], outline(robots[1 - i], robots[i])))
        {
          closest_in_run = std::min(closest_in_run, signed_distance(kLimits, point));
        }
      }
    }
    touches += closest_in_run <= 0.0;
    closest = std::min(closest, closest_in_run);
  }
  EXPECT_LE(touches, kRuns / 100);
  EXPECT_GT(limited, 5000);
  std::cout << "contact in " << touches << " of " << kRuns << " runs, smallest distance " <<
    closest << " m" << std::endl;
}
