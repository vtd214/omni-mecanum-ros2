#include "app_controller/include/app_controller.hpp"

AppController::AppController() : Node("app_controller") {
  this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
  this->declare_parameter<double>("wheel_radius", "0.075");
  this->declare_parameter<double>("wheel_base_x", "0.25");
  this->declare_parameter<double>("wheel_base_y", "0.25");

  port_name_ = this->get_parameter("serial_port").as_string();
  r_ = this->get_parameter("wheel_radius").as_double();
  lx_ = this->get_parameter("wheel_base_x").as_double();
  ly_ = this->get_parameter("wheel_base_y").as_double();
  
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  tf_boardcaster_ = std::make_unique<tf2_ros::TranformBroadcaster>(this);

  // Initialize robot state coordinates 
  x_ = 0.0; y_ = 0.0; theta_ = 0.0;
  last_time_ = this->get_clock()->now();

  init_serial();

  timer = this->create_wall_timer(20ms, std::bind(&AppController::update_loop, this));

  RCLCPP_INFO(this->get_logger(), "AppController node successfully initialized");
}

AppController::~AppController() {
  if (serial_fd_ >= 0 ) {
    close(serial_fd_);
    RCLCPP_INFO(this->get_logger(), "Serial port closed");
  }
}

void AppController::init_serial() {
  serial_fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);
  if (serial_fd_ < 0) {
    RCLCPP_FATAL(this->get_logger(), "Failed to open serial port: %s. Check permissions!", port_name_.c_str());
    return;
  }

  struct termios tty;
  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_FATAL(this->get_logger(), "Error getting serial attributes.");
    return;
  }

  // Set standard baudrate (115200)
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);

  // 8N1 standard configuration
  tty.c_cflag &= ~PARENB;        // No parity bit
  tty.c_cflag &= ~CSTOPB;        // 1 stop bit
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;            // 8 data bits
  tty.c_cflag |= (CLOCAL | CREAD); // Enable receiver, ignore modem control lines

  // Raw mode handling
  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK);
  tty.c_oflag &= ~OPOST;

  tcflush(serial_fd_, TCIFLUSH);
  tcsetattr(serial_fd_, TCSANOW, &tty);
}

bool AppController::read_hardware_velocities(double &v1, 
                                      double &v2, 
                                      double &v3, 
                                      double &v4) {
  // Layout: [HEADER0][HEADER1][FLOAT1][FLOAT2][FLOAT3][FLOAT4][CRC]
                                        uint8_t buf[64];
  int bytes_read = read(serial_fd_, buf, sizeof(buf));

  if (bytes_read < 20) {
    return false;
  }

  // v1 = float 1, v2 = float 2, ... v4 = float 4

  return true
}


void AppController::update_loop() {
  double u1 = 0.0, u2 = 0.0, u3 = 0.0, u4 = 0.0;

  if (!read_hardware_velocities(u1, u2, u3, u4)) {
    return;
  }
  
  rclcpp::Time current_time = this->get_clock()->now();
  double dt = (current_time - last_time_).seconds();

  if (dt <= 0.0) continue;

  // Forward kinematic
  double vx;
  double vy;
  double wz;

  double delta_x; // multiple dt
  double delta_y;
  double delta_theta;

  x_ += delta_x;
  y_ += delta_y;
  theta_ += delta_theta;

  geometry_msgs::msg::TranformStamped tf_msg;
  tf_msg.header.stamp = current_time;
  tf_msg.header.frame_id = "odom";
  tf_msg.child_frame_id = "base_footprint";
  tf_msg.transform.translation.x = x_;
  tf_msg.transform.translation.y = y_;
  tf_msg.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0, 0, theta_);
  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();
  tf_msg.transform.rotation.w = q.w();

  tf_broadcaster_->sendTransform(tf_msg);

  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = current_time;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_link";

  odom_msg.pose.pose.position.x = x_;
  odom_msg.pose.pose.position.y = y_;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation = tf_msg.transform.rotation;

  odom_msg.twist.twist.linear.x = vx;
  odom_msg.twist.twist.linear.y = vy;
  odom_msg.twist.twist.linear.z = wz;

  odom_pub_->publish(odom_msg);
  last_time_ = current_time;
}