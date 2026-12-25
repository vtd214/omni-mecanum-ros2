# Omni Mecanum ROS 2

A ROS 2 C++ node that connects a mecanum-wheel robot to an STM32 motor controller. It converts `/cmd_vel` into wheel speeds, sends them over serial, and publishes odometry from the wheel feedback.

> Development of the full robot continues in [amr-navigation](https://github.com/vtd214/amr-navigation).

## Interfaces

| Name | Type | Direction |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | Subscribed |
| `/odom` | `nav_msgs/Odometry` | Published |
| `odom` → `base_footprint` | TF | Broadcast |

The control loop runs at 50 Hz.

## Build and run

From the repository root:

```bash
colcon build --packages-select app_controller
source install/setup.bash
ros2 run app_controller app_controller_node --ros-args \
  --params-file src/app_controller/config/config.yaml
```

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `serial_port` | `/dev/ttyACM1` | STM32 serial device |
| `wheel_radius` | `0.0485` | Wheel radius (m) |
| `wheel_base_x`, `wheel_base_y` | `0.25` | Chassis geometry used in the kinematics (m) |
| `max_wheel_speed_mps` | `2.0` | Wheel speed limit (m/s) |
| `cmd_vel_timeout` | `0.5` | Command timeout (s) |
| `longitudinal_gain`, `lateral_gain`, `angular_gain` | `1.0` | Motion correction gains |

## Serial protocol

115200 baud, 11 bytes per command frame:

| Bytes | Content |
| --- | --- |
| 0–1 | Header `0xAA 0x55` |
| 2–9 | Four wheel speeds, `int16` little-endian, mm/s |
| 10 | XOR of bytes 0–9 |

Feedback frames are also 11 bytes, with header `0xAB 0xCD`.

This format differs from the one in [stm32-mecanum-controller](https://github.com/vtd214/stm32-mecanum-controller), so the two are not directly compatible.

## License

Apache-2.0. See [LICENSE](src/app_controller/LICENSE).
