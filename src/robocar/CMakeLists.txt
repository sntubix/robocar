cmake_minimum_required(VERSION 3.28)
project(robocar)

if(POLICY CMP0167)
    cmake_policy(SET CMP0167 NEW)
endif()

set(CMAKE_CXX_STANDARD 17)
set(SANITIZER_FLAGS
    $<$<CONFIG:Debug>:-fsanitize=address,undefined>
    $<$<CONFIG:Debug>:-fno-omit-frame-pointer>
)

find_package(OpenSSL REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(OpenCV REQUIRED)
find_package(OpenCL REQUIRED)
find_package(CURL REQUIRED)
find_package(Boost REQUIRED COMPONENTS process)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBAV REQUIRED IMPORTED_TARGET
    libavcodec
    libavutil
    libswscale
)
pkg_check_modules(QUICHE REQUIRED IMPORTED_TARGET
    quiche
)

set(CMAKE_AUTOMOC ON)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rviz2 REQUIRED)
find_package(rviz_common REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(robocar_msgs REQUIRED)

find_package(oscc REQUIRED)
find_package(OusterSDK REQUIRED)
find_package(linefit_ground_segmentation REQUIRED)

include_directories(
    include
)

add_executable(robocar
    src/main.cc
    src/drivers/actuator/actuator_component.cc
    src/drivers/camera/camera_component.cc
    src/drivers/gnss/gsof_component.cc
    src/drivers/lidar/ouster_component.cc
    src/tod/tod_component.cc
    src/tod/encoder.cc
    src/tod/quic.cc
    src/control/control_component.cc
    src/localization/localization_component.cc
    src/logging/logging_component.cc
    src/map/routing_component.cc
    src/map/map_component.cc
    src/map/mapping_component.cc
    src/perception/perception_component.cc
    src/planning/planning_component.cc
    src/planning/mppi/mppi.cc
    src/simulation/sim_vehicle_component.cc
    src/simulation/sim_objects_component.cc
    src/simulation/sim_objects_agent.cc
    src/vehicle/vehicle_component.cc
    include/robocar/hmi/hmi_component.h
    src/hmi/hmi_component.cc
)
target_link_libraries(robocar
    ${PCL_LIBRARIES}
    ${OpenCV_LIBS}
    PkgConfig::LIBAV
    PkgConfig::QUICHE
    OpenSSL::Crypto
    nlohmann_json::nlohmann_json
    Eigen3::Eigen
    OpenCL::OpenCL
    CURL::libcurl
    Boost::boost
    Boost::process
    Qt6::Widgets
    # ROS2
    ament_index_cpp::ament_index_cpp
    rclcpp::rclcpp
    image_transport::image_transport
    cv_bridge::cv_bridge
    pcl_conversions::pcl_conversions
    rviz_common::rviz_common
    # ROS2 messages
    std_msgs::std_msgs
    sensor_msgs::sensor_msgs
    geometry_msgs::geometry_msgs
    visualization_msgs::visualization_msgs
    tf2_geometry_msgs::tf2_geometry_msgs
    robocar_msgs::robocar_msgs
    # libs
    oscc::oscc_shared_lib
    OusterSDK::ouster_client
    linefit_ground_segmentation::linefit_ground_segmentation
)

target_compile_options(robocar PRIVATE
    ${SANITIZER_FLAGS}
    $<$<CONFIG:Debug>:-g>
)

target_link_options(robocar PRIVATE
    ${SANITIZER_FLAGS}
)

install(
    TARGETS robocar
    DESTINATION lib/${PROJECT_NAME}
)
install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)
install(
    FILES
        config/robocar.rviz
        mesh/low_poly_car.fbx
        src/planning/mppi/mppi.cl
    DESTINATION share/${PROJECT_NAME}
)

ament_package()