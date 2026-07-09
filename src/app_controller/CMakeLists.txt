cmake_minimum_required(VERSION 3.8)
project(app_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
# Các dòng find_package(...) trong CMakeLists.txt dùng để khai báo 
# các thư viện ROS2 mà node C++ cần sử dụng khi biên dịch.
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

#khi chay ros run app_controller app_controller_node thì hai file main.cpp và app_controller.cpp sẽ chạy.
# app_controller_node chứa cả 2 file trên.
add_executable(app_controller_node  
  src/main.cpp
  src/app_controller.cpp
)

#Khai báo thư mục include để code tìm được file .hpp.
target_include_directories(app_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_features(app_controller_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(app_controller_node
  rclcpp
  nav_msgs
  geometry_msgs
  tf2
  tf2_ros
)

#Đưa chương trình app_controller_node sau khi build vào đúng chỗ để ros2 run tìm thấy.
install(TARGETS app_controller_node
  DESTINATION lib/${PROJECT_NAME})   # nơi sẽ đặt chương trình

install(DIRECTORY    # Copy config vào install để ROS2 đọc file cấu hình.
  config
  DESTINATION share/${PROJECT_NAME}
)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
