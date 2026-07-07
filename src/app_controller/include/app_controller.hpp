// Necessary libraries c++
#include <chrono> // ==> Compute time
#include <functional>
#include <memory> // Vector, array
#include <string> // String: I'm master 
#include <cmath> // abs, sqrt

// Serial libraries
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

// Ros2 core infrastructure
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

class AppController : public rclcpp::Node {
    public:
        AppController();
        ~AppController();

    private:
        void init_serial();
        bool read_hardware_velocities(double &v1, 
                                      double &v2, 
                                      double &v3, 
                                      double &v4);
        
        void update_loop(); // Compute odometry, particularly vx, vy, theta

        std::string port_name_;
        int serial_fd_ = -1;
        double r_, lx_, ly_;

        // Odometry States
        double x_, y_, theta_;
        rclcpp::Time last_time_; // deltaTime = time - last_time

        // ROS2 handles
        rclcpp::TimerBase::SharedPtr timer_;
        rclcpp::SharedPtr<rclcpp::Publisher<nav_msgs::msg::Odometry>> odom_pub_;
        std::unique_ptr<tf2_ros::TranformBoardcaster> tf_broadcaster_;
};