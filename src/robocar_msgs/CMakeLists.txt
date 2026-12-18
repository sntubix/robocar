cmake_minimum_required(VERSION 3.28)
project(robocar_msgs)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(
    ${PROJECT_NAME}
    "msg/ActCmd.msg"
    "msg/ActStatus.msg"
    "msg/ActToggle.msg"
    "msg/AdToggle.msg"
    "msg/GNSS.msg"
    "msg/Localization.msg"
    "msg/Logging.msg"
    "msg/Mapping.msg"
    "msg/MapWaypoint.msg"
    "msg/Object2d.msg"
    "msg/Object3d.msg"
    "msg/Objects2d.msg"
    "msg/Objects3d.msg"
    "msg/Path.msg"
    "msg/Planning.msg"
    "msg/TargetSpeed.msg"
    "msg/TrafficLight.msg"
    "msg/Vehicle.msg"
    DEPENDENCIES
        builtin_interfaces
        std_msgs
        geometry_msgs
        nav_msgs
)

ament_package()