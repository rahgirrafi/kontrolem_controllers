cmake_minimum_required(VERSION 3.16)
project(lqr_controller)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(THIS_PACKAGE_DEPENDS
  kontrolem_controllers_base
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

find_package(ament_cmake REQUIRED)
foreach(dep ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

add_library(${PROJECT_NAME} SHARED src/lqr_controller.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPENDS})

pluginlib_export_plugin_description_file(controller_interface lqr_controller_plugin.xml)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  ament_add_gtest(test_load_lqr_controller test/test_load_lqr_controller.cpp)
  target_link_libraries(test_load_lqr_controller ${PROJECT_NAME})
  ament_target_dependencies(test_load_lqr_controller
    controller_manager ros2_control_test_assets)

  ament_add_gtest(test_lqr_controller test/test_lqr_controller.cpp)
  target_link_libraries(test_lqr_controller ${PROJECT_NAME})
  ament_target_dependencies(test_lqr_controller
    controller_manager ros2_control_test_assets)
  target_compile_definitions(test_lqr_controller
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/../kontrolem_controllers_base/test/artifacts\"")

  ament_add_gtest(test_lqr_diagnostics test/test_lqr_diagnostics.cpp)
  target_link_libraries(test_lqr_diagnostics ${PROJECT_NAME})
  ament_target_dependencies(test_lqr_diagnostics
    controller_manager ros2_control_test_assets)
  target_compile_definitions(test_lqr_diagnostics
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/../kontrolem_controllers_base/test/artifacts\"")

  add_launch_test(test/test_e2e_mock_hardware.py
    TIMEOUT 120
  )
  add_launch_test(test/test_chaining_mock_hardware.py
    TIMEOUT 120
  )
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_DEPENDS})
ament_package()
