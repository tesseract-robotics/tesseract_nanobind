cmake_minimum_required(VERSION 3.22)
project(tesseract_preview_msgs)

# In the Mac Pixi environment, build and install share one dependency prefix.
# Link with its final search path so another install never edits the same Mach-O twice.
if(APPLE AND CMAKE_INSTALL_RPATH)
  set(CMAKE_BUILD_WITH_INSTALL_RPATH ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(action_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PreviewJointMotion.action"
  DEPENDENCIES action_msgs builtin_interfaces sensor_msgs trajectory_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
