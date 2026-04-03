cmake_minimum_required(VERSION 3.16)
project(esp32_gripper_driver LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra)
endif()

# 1. Define Dependencies (standard ROS stuff)
set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# 2. Find ROS Packages
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()

# 3. Create Library
add_library(
  esp32_gripper_driver
  SHARED
  src/esp32_gripper_hardware.cpp  
)

target_compile_features(esp32_gripper_driver PUBLIC cxx_std_17)

target_include_directories(esp32_gripper_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/esp32_gripper_driver>
)

ament_target_dependencies(
  esp32_gripper_driver PUBLIC
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# =========================================================
# CRITICAL STEP: This is what you were missing!
# This links the "serial" library (libserial) to your driver
# =========================================================
target_link_libraries(esp32_gripper_driver PUBLIC serial)


# Export hardware plugins
pluginlib_export_plugin_description_file(hardware_interface esp32_gripper_plugins.xml)

# Install
install(
  TARGETS esp32_gripper_driver
  EXPORT export_esp32_gripper_driver
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  FILES esp32_gripper_plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_esp32_gripper_driver HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()