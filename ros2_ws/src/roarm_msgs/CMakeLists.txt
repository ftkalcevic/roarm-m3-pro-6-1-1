cmake_minimum_required(VERSION 3.8)
project(roarm_msgs)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/JointRow.msg"
  "msg/JointTable.msg"
  "srv/SetTorque.srv"
  "srv/CalibrateJoint.srv"
  "srv/SetGains.srv"
  "srv/ServoRegister.srv"
  "srv/MoveTo.srv"
  DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
