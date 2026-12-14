// The last node before a robot's wheels.
//
// Everything that wants to move the robot publishes on cmd_vel_request. This
// node publishes cmd_vel: the request, slowed down or stopped as needed. It
// stops the robot when requests or scans stop arriving, and it counts
// collisions (bumper contact) and near misses (little clearance) separately.
//
// The LiDAR is assumed to sit at the robot's turning point, facing forward.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "aether_safety/velocity_gate.hpp"
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "ros_gz_interfaces/msg/contacts.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace aether_safety
{

using diagnostic_msgs::msg::DiagnosticStatus;
using std::placeholders::_1;

class VelocityGateNode : public rclcpp::Node
{
public:
  VelocityGateNode()
  : Node("velocity_gate")
  {
    limits_.margin = declare_parameter("margin", limits_.margin);
    limits_.max_forward = declare_parameter("max_forward", limits_.max_forward);
    limits_.max_reverse = declare_parameter("max_reverse", limits_.max_reverse);
    limits_.max_angular = declare_parameter("max_angular", limits_.max_angular);
    request_timeout_ = declare_parameter("request_timeout", 0.5);
    scan_timeout_ = declare_parameter("scan_timeout", 0.5);
    near_miss_distance_ = declare_parameter("near_miss_distance", 0.04);

    command_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", 10);
    request_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel_request", 1, std::bind(&VelocityGateNode::on_request, this, _1));
    scan_subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
      "scan", rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&VelocityGateNode::on_scan, this, _1));
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", rclcpp::SensorDataQoS().keep_last(1),
      [this](const nav_msgs::msg::Odometry & message) {
        current_ = {message.twist.twist.linear.x, message.twist.twist.angular.z};
        const auto & q = message.pose.pose.orientation;
        poses_.push_back({
          message.header.stamp, message.pose.pose.position.x, message.pose.pose.position.y,
          std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))});
        if (poses_.size() > 50) {
          poses_.pop_front();
        }
      });
    contacts_subscription_ = create_subscription<ros_gz_interfaces::msg::Contacts>(
      "contacts", 10, std::bind(&VelocityGateNode::on_contacts, this, _1));

    using std::chrono::milliseconds;
    control_timer_ = rclcpp::create_timer(
      this, get_clock(), std::chrono::duration<double>(limits_.period), std::bind(&VelocityGateNode::control, this));
    diagnostics_timer_ = rclcpp::create_timer(
      this, get_clock(), milliseconds(500), std::bind(&VelocityGateNode::report, this));
  }

private:
  struct StampedPose
  {
    rclcpp::Time time;
    double x;
    double y;
    double yaw;
  };

  // A scan and the odometry pose it was taken from.
  struct PastScan
  {
    StampedPose pose;
    std::vector<Point> points;
  };

  void on_request(const geometry_msgs::msg::Twist & message)
  {
    request_ = {message.linear.x, message.angular.z};
    request_time_ = now();
    has_request_ = true;
  }

  void on_scan(const sensor_msgs::msg::LaserScan & scan)
  {
    std::vector<Point> points;
    double nearest = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < scan.ranges.size(); ++i) {
      const double range = scan.ranges[i];
      if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max) {
        continue;
      }
      const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      points.push_back({range * std::cos(angle), range * std::sin(angle)});
      nearest = std::min(nearest, signed_distance(limits_, points.back()));
    }
    scan_time_ = scan.header.stamp;
    has_scan_ = true;
    update_obstacles(points);

    // The gap between the two thresholds stops one approach counting twice.
    if (!near_miss_active_ && nearest < near_miss_distance_) {
      near_miss_active_ = true;
      ++near_misses_;
      RCLCPP_WARN(get_logger(), "Near miss: %.3f m from an obstacle", nearest);
    } else if (nearest > near_miss_distance_ + 0.05) {
      near_miss_active_ = false;
    }
  }

  // Compare the new scan with one from about 0.3 s earlier, to see what moves.
  void update_obstacles(const std::vector<Point> & points)
  {
    StampedPose here{scan_time_, 0.0, 0.0, 0.0};
    double smallest_difference = std::numeric_limits<double>::infinity();
    for (const StampedPose & pose : poses_) {
      const double difference = std::abs((pose.time - scan_time_).seconds());
      if (difference < smallest_difference) {
        smallest_difference = difference;
        here = pose;
      }
    }

    std::vector<Point> earlier;
    if (!history_.empty()) {
      const PastScan & past = history_.front();
      const double turn = past.pose.yaw - here.yaw;
      const double dx = past.pose.x - here.x, dy = past.pose.y - here.y;
      const double x = std::cos(here.yaw) * dx + std::sin(here.yaw) * dy;
      const double y = -std::sin(here.yaw) * dx + std::cos(here.yaw) * dy;
      for (const Point & point : past.points) {
        earlier.push_back({
          x + std::cos(turn) * point.x - std::sin(turn) * point.y,
          y + std::sin(turn) * point.x + std::cos(turn) * point.y});
      }
    }
    obstacles_ = find_moving(earlier, points, 0.05);
    history_.push_back({here, points});
    if (history_.size() > 3) {
      history_.pop_front();
    }
  }

  void on_contacts(const ros_gz_interfaces::msg::Contacts & message)
  {
    if (message.contacts.empty()) {
      return;
    }
    // Contact is reported continuously; a pause of one second starts a new event.
    const rclcpp::Time time = now();
    if (!has_contact_ || (time - contact_time_).seconds() > 1.0) {
      ++collisions_;
      const auto & contact = message.contacts.front();
      RCLCPP_ERROR(
        get_logger(), "Collision between %s and %s",
        contact.collision1.name.c_str(), contact.collision2.name.c_str());
    }
    contact_time_ = time;
    has_contact_ = true;
  }

  void control()
  {
    const rclcpp::Time time = now();
    const double scan_age = has_scan_ ?
      (time - scan_time_).seconds() : std::numeric_limits<double>::infinity();

    geometry_msgs::msg::Twist command;
    std::string state;
    if (!has_request_) {
      state = "IDLE";
    } else if ((time - request_time_).seconds() > request_timeout_) {
      state = "REQUEST_TIMEOUT";
    } else if (scan_age > scan_timeout_) {
      state = "SCAN_TIMEOUT";
    } else {
      const Decision decision = limit_velocity(
        limits_, request_, current_, previous_command_, obstacles_, scan_age);
      command.linear.x = decision.velocity.linear;
      command.angular.z = decision.velocity.angular;
      clearance_ = decision.clearance;
      state = decision.scale >= 1.0 ? "CLEAR" : decision.scale > 0.05 ? "SLOWING" : "BLOCKED";
    }
    command_->publish(command);
    previous_command_ = {command.linear.x, command.angular.z};

    if (state != state_) {
      state_ = state;
      report();
    }
  }

  void report()
  {
    DiagnosticStatus status;
    status.name = "velocity_gate";
    status.hardware_id = get_namespace();
    status.message = state_;
    if (state_ == "SCAN_TIMEOUT") {
      status.level = DiagnosticStatus::ERROR;
    } else if (state_ == "SLOWING" || state_ == "BLOCKED") {
      status.level = DiagnosticStatus::WARN;
    } else {
      status.level = DiagnosticStatus::OK;
    }
    const auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue pair;
        pair.key = key;
        pair.value = value;
        status.values.push_back(pair);
      };
    add("clearance", std::to_string(clearance_));
    add("near_misses", std::to_string(near_misses_));
    add("collisions", std::to_string(collisions_));

    diagnostic_msgs::msg::DiagnosticArray message;
    message.header.stamp = now();
    message.status.push_back(status);
    diagnostics_->publish(message);
  }

  GateLimits limits_;
  double request_timeout_;
  double scan_timeout_;
  double near_miss_distance_;

  Velocity request_{0.0, 0.0};
  rclcpp::Time request_time_;
  bool has_request_ = false;

  Velocity current_{0.0, 0.0};
  Velocity previous_command_{0.0, 0.0};

  std::vector<Obstacle> obstacles_;
  std::deque<StampedPose> poses_;
  std::deque<PastScan> history_;
  rclcpp::Time scan_time_;
  bool has_scan_ = false;

  rclcpp::Time contact_time_;
  bool has_contact_ = false;
  bool near_miss_active_ = false;
  int near_misses_ = 0;
  int collisions_ = 0;

  std::string state_;
  double clearance_ = std::numeric_limits<double>::infinity();

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr request_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
  rclcpp::Subscription<ros_gz_interfaces::msg::Contacts>::SharedPtr contacts_subscription_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
};

}  // namespace aether_safety

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<aether_safety::VelocityGateNode>());
  rclcpp::shutdown();
  return 0;
}
