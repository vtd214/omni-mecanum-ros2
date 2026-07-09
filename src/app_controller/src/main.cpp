#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "app_controller.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);    // khởi động ROS2

  auto node = std::make_shared<AppController>();  //tạo node AppController, sẽ gọi constructor AppController::AppController()
  rclcpp::spin(node);   //giữ node chạy liên tục

  rclcpp::shutdown(); //tắt ROS2 khi node dừng
  return 0;
}

// flow trong contructor AppController()
// 1. Tạo node tên "app_controller"
// 2. Khai báo parameter
// 3. Đọc parameter
// 4. Tạo publisher /odom
// 5. Tạo tf broadcaster
// 6. Khởi tạo biến x, y, theta
// 7. Mở serial port
// 8. Tạo timer 20ms