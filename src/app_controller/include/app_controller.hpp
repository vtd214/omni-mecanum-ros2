#ifndef APP_CONTROLLER_HPP_
#define APP_CONTROLLER_HPP_

#include <chrono>
#include <functional>
#include <memory>
#include <string>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <cstdio>

// Serial
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

// ROS2
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"

class AppController : public rclcpp::Node
{
public:
  AppController();
  ~AppController();

private:
  void init_serial();

  bool read_hardware_velocities(
    double &v1,
    double &v2,
    double &v3,
    double &v4
  );

  void update_loop();

  void cmd_vel_callback(
    const geometry_msgs::msg::Twist::SharedPtr msg
  );

  void compute_wheel_targets(
    double vx,
    double vy,
    double wz,
    double &w1,
    double &w2,
    double &w3,
    double &w4
  );

  void send_wheel_targets(
    double w1,
    double w2,
    double w3,
    double w4
  );

  // Serial
  std::string port_name_;
  int serial_fd_{-1};

  // Robot parameters
  double r_{0.075};
  double lx_{0.25};
  double ly_{0.25};

  // Velocity compensation
  double longitudinal_gain_{1.0};
  double lateral_gain_{1.0};
  double angular_gain_{1.0};

  // Target velocity from /cmd_vel
  double target_vx_{0.0};
  double target_vy_{0.0};
  double target_wz_{0.0};

  // Odometry states
  double x_{0.0};
  double y_{0.0};
  double theta_{0.0};
  rclcpp::Time last_time_;

  // ROS2 handles
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif