#include "app_controller.hpp"

using namespace std::chrono_literals;

AppController::AppController() : Node("app_controller")
{
  this->declare_parameter<std::string>("serial_port", "/dev/ttyUSB0");
  this->declare_parameter<double>("wheel_radius", 0.075);
  this->declare_parameter<double>("wheel_base_x", 0.25);
  this->declare_parameter<double>("wheel_base_y", 0.25);

  port_name_ = this->get_parameter("serial_port").as_string();
  r_ = this->get_parameter("wheel_radius").as_double();
  lx_ = this->get_parameter("wheel_base_x").as_double();
  ly_ = this->get_parameter("wheel_base_y").as_double();

  //khai báo parameter bù trượt:
  this->declare_parameter<double>("longitudinal_gain", 1.0);
  this->declare_parameter<double>("lateral_gain", 1.0);
  this->declare_parameter<double>("angular_gain", 1.0);

  longitudinal_gain_ = this->get_parameter("longitudinal_gain").as_double();
  lateral_gain_ = this->get_parameter("lateral_gain").as_double();
  angular_gain_ = this->get_parameter("angular_gain").as_double();

  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  
  // Node app_controller sẽ nghe topic /cmd_vel.
  // Khi có lệnh vận tốc gửi tới, nó gọi hàm cmd_vel_callback().
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "/cmd_vel",
    10,
    std::bind(&AppController::cmd_vel_callback, this, std::placeholders::_1)
  );
  
  target_vx_ = 0.0;
  target_vy_ = 0.0;
  target_wz_ = 0.0;

  x_ = 0.0;
  y_ = 0.0;
  theta_ = 0.0;
  last_time_ = this->get_clock()->now();

  init_serial();

  timer_ = this->create_wall_timer(
    20ms,
    std::bind(&AppController::update_loop, this)
  );

  RCLCPP_INFO(this->get_logger(), "AppController node initialized");
}

AppController::~AppController()
{
  if (serial_fd_ >= 0) {
    close(serial_fd_);
    RCLCPP_INFO(this->get_logger(), "Serial port closed");
  }
}

void AppController::init_serial()
{
  serial_fd_ = open(port_name_.c_str(), O_RDWR | O_NOCTTY | O_NDELAY);

  if (serial_fd_ < 0) {
    RCLCPP_WARN(
      this->get_logger(),
      "Failed to open serial port: %s. Node still runs for testing.",
      port_name_.c_str()
    );
    return;
  }

  struct termios tty;

  if (tcgetattr(serial_fd_, &tty) != 0) {
    RCLCPP_ERROR(this->get_logger(), "Error getting serial attributes");
    close(serial_fd_);
    serial_fd_ = -1;
    return;
  }

  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);

  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag |= CLOCAL | CREAD;

  tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
  tty.c_iflag &= ~(IXON | IXOFF | IXANY | IGNBRK);
  tty.c_oflag &= ~OPOST;

  tcflush(serial_fd_, TCIFLUSH);

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    RCLCPP_ERROR(this->get_logger(), "Error setting serial attributes");
    close(serial_fd_);
    serial_fd_ = -1;
    return;
  }

  RCLCPP_INFO(this->get_logger(), "Serial port opened: %s", port_name_.c_str());
}

bool AppController::read_hardware_velocities(
  double &v1,
  double &v2,
  double &v3,
  double &v4
)
{
  // Tạm thời chưa đọc thật từ STM32.
  // Bước này chỉ để build và test /odom trước.
  v1 = 0.0;
  v2 = 0.0;
  v3 = 0.0;
  v4 = 0.0;

  return true;
}

void AppController::update_loop()
{
  double w1_cmd = 0.0;
  double w2_cmd = 0.0;
  double w3_cmd = 0.0;
  double w4_cmd = 0.0;

  compute_wheel_targets(
    target_vx_,
    target_vy_,
    target_wz_,
    w1_cmd,
    w2_cmd,
    w3_cmd,
    w4_cmd
  );
  send_wheel_targets(w1_cmd, w2_cmd, w3_cmd, w4_cmd); 
  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    1000,
    "cmd_vel: vx=%.2f vy=%.2f wz=%.2f | wheel: %.2f %.2f %.2f %.2f",
    target_vx_,
    target_vy_,
    target_wz_,
    w1_cmd,
    w2_cmd,
    w3_cmd,
    w4_cmd
  );
  double u1 = 0.0;
  double u2 = 0.0;
  double u3 = 0.0;
  double u4 = 0.0;

  if (!read_hardware_velocities(u1, u2, u3, u4)) {
    return;
  }

  rclcpp::Time current_time = this->get_clock()->now();
  double dt = (current_time - last_time_).seconds();

  if (dt <= 0.0) {
    return;
  }

  double L = lx_ + ly_;

  // Forward kinematics: wheel rad/s -> robot velocity
  double vx = (r_ / 4.0) * (u1 + u2 + u3 + u4);
  double vy = (r_ / 4.0) * (-u1 + u2 + u3 - u4);
  double wz = (r_ / (4.0 * L)) * (-u1 + u2 - u3 + u4);

  double delta_x = (vx * std::cos(theta_) - vy * std::sin(theta_)) * dt;
  double delta_y = (vx * std::sin(theta_) + vy * std::cos(theta_)) * dt;
  double delta_theta = wz * dt;

  x_ += delta_x;
  y_ += delta_y;
  theta_ += delta_theta;

  theta_ = std::atan2(std::sin(theta_), std::cos(theta_));

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = current_time;
  tf_msg.header.frame_id = "odom";
  tf_msg.child_frame_id = "base_footprint";

  tf_msg.transform.translation.x = x_;
  tf_msg.transform.translation.y = y_;
  tf_msg.transform.translation.z = 0.0;

  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, theta_);

  tf_msg.transform.rotation.x = q.x();
  tf_msg.transform.rotation.y = q.y();
  tf_msg.transform.rotation.z = q.z();
  tf_msg.transform.rotation.w = q.w();

  tf_broadcaster_->sendTransform(tf_msg);

  nav_msgs::msg::Odometry odom_msg;
  odom_msg.header.stamp = current_time;
  odom_msg.header.frame_id = "odom";
  odom_msg.child_frame_id = "base_footprint";

  odom_msg.pose.pose.position.x = x_;
  odom_msg.pose.pose.position.y = y_;
  odom_msg.pose.pose.position.z = 0.0;
  odom_msg.pose.pose.orientation = tf_msg.transform.rotation;

  odom_msg.twist.twist.linear.x = vx;
  odom_msg.twist.twist.linear.y = vy;
  odom_msg.twist.twist.angular.z = wz;

  odom_pub_->publish(odom_msg);

  last_time_ = current_time;

  
}

//Nhận /cmd_vel và lưu vận tốc mục tiêu của robot.
//cmd_vel = command velocity = lệnh vận tốc
void AppController::cmd_vel_callback(const geometry_msgs::msg::Twist::SharedPtr msg)
{
  target_vx_ = msg->linear.x;
  target_vy_ = msg->linear.y;
  target_wz_ = msg->angular.z;
}

void AppController::compute_wheel_targets(
  double vx,
  double vy,
  double wz,
  double &w1,
  double &w2,
  double &w3,
  double &w4
)
{
  double L = lx_ + ly_;

  // Velocity compensation
  double vx_comp = vx * longitudinal_gain_;
  double vy_comp = vy * lateral_gain_;
  double wz_comp = wz * angular_gain_;

  // Inverse kinematics mecanum
  w1 = (1.0 / r_) * (vx_comp - vy_comp - L * wz_comp);
  w2 = (1.0 / r_) * (vx_comp + vy_comp + L * wz_comp);
  w3 = (1.0 / r_) * (vx_comp + vy_comp - L * wz_comp);
  w4 = (1.0 / r_) * (vx_comp - vy_comp + L * wz_comp);
}

void AppController::send_wheel_targets(
  double w1,
  double w2,
  double w3,
  double w4
)
{
  if (serial_fd_ < 0) {
    return;
  }

  double m1 = w1 * r_;
  double m2 = w2 * r_;
  double m3 = w3 * r_;
  double m4 = w4 * r_;

  char cmd[128];

  int len = std::snprintf(
    cmd,
    sizeof(cmd),
    "V %.3f %.3f %.3f %.3f\r\n",
    m1,
    m2,
    m3,
    m4
  );

  if (len <= 0) {
    return;
  }

  ssize_t bytes_written = write(serial_fd_, cmd, len);

  RCLCPP_INFO_THROTTLE(
    this->get_logger(),
    *this->get_clock(),
    1000,
    "Sent to STM32: %s",
    cmd
  );

  if (bytes_written != len) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      1000,
      "Failed to send complete text command"
    );
  }
}