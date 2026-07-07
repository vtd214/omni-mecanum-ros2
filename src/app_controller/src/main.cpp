#include <cstdio>
#include "app_controller/include/app_controller.hpp"

int main(int argc, char ** argv)
{
  (void) argc;
  (void) argv;
  rclcpp::init(argc, argv);
  auto node = std::make_shared<AppController>();
  rclcpp::spin(node);
  rclcpp::shutdown();

  printf("hello world app_controller package\n");
  return 0;
}
