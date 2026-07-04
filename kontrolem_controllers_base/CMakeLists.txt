cmake_minimum_required(VERSION 3.16)
project(kontrolem_controllers_base)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(THIS_PACKAGE_DEPENDS
  ament_index_cpp
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

find_package(ament_cmake REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
foreach(dep ${THIS_PACKAGE_DEPENDS})
  find_package(${dep} REQUIRED)
endforeach()

generate_parameter_library(kontrolem_controller_parameters
  src/kontrolem_controller_parameters.yaml
)

add_library(${PROJECT_NAME} SHARED
  src/artifact.cpp
  src/dynamic_compensator_core.cpp
  src/chainable_controller_base.cpp
  src/state_feedback_controller.cpp
  src/output_feedback_controller.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  yaml-cpp
  kontrolem_controller_parameters
)
ament_target_dependencies(${PROJECT_NAME} ${THIS_PACKAGE_DEPENDS})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} kontrolem_controller_parameters
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  install(DIRECTORY test/artifacts DESTINATION share/${PROJECT_NAME}/test)

  ament_add_gtest(test_artifact test/test_artifact.cpp)
  target_link_libraries(test_artifact ${PROJECT_NAME})
  target_compile_definitions(test_artifact
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/artifacts\"")

  ament_add_gtest(test_cores test/test_cores.cpp)
  target_link_libraries(test_cores ${PROJECT_NAME})
  target_compile_definitions(test_cores
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/artifacts\"")

  ament_add_gtest(test_equivalence test/test_equivalence.cpp)
  target_link_libraries(test_equivalence ${PROJECT_NAME})
  target_compile_definitions(test_equivalence
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/artifacts\"")

  ament_add_gtest(test_validity_guard test/test_validity_guard.cpp)
  target_link_libraries(test_validity_guard ${PROJECT_NAME})

  ament_add_gtest(test_rt_allocation test/test_rt_allocation.cpp)
  target_link_libraries(test_rt_allocation ${PROJECT_NAME})
  target_compile_definitions(test_rt_allocation
    PRIVATE "TEST_ARTIFACT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/test/artifacts\"")
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_DEPENDS} Eigen3 yaml_cpp_vendor)
ament_package()
