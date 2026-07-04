cmake_minimum_required(VERSION 3.16)
project(kontrolem_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  add_launch_test(test/test_lqr_gz_stabilizes.py
    TIMEOUT 180
  )
endif()

ament_package()
