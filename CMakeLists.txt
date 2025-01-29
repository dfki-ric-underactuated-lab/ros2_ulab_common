cmake_minimum_required(VERSION 3.8)
project(ros2_ulab_common)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# set the same behavior for windows as it is on linux
set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)

# find dependencies
set(THIS_PACKAGE_INCLUDE_DEPENDS
    rclcpp
    rosidl_typesupport_introspection_cpp
    rosidl_typesupport_cpp
    std_msgs
)

set(msg_files 
        "msg/JointCmdSixJoints.msg"
        "msg/RobotStateTwoLegs.msg"
        "msg/JointStateSixJoints.msg"
        "msg/ContactStateTwoLegs.msg"
        "msg/FeetContactStateSingleLeg.msg"
)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()


# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rosidl_typesupport_introspection_cpp REQUIRED)
find_package(rosidl_typesupport_cpp REQUIRED)

rosidl_generate_interfaces(
        ${PROJECT_NAME}
        ${msg_files}
        DEPENDENCIES
        std_msgs
        builtin_interfaces
        geometry_msgs
        sensor_msgs
        )

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
ament_export_dependencies(rosidl_typesupport_introspection_cpp)

# Install targets
install(DIRECTORY include DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()
