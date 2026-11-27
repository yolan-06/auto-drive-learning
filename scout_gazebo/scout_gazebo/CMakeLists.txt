cmake_minimum_required(VERSION 3.8)
project(scout_gazebo)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config meshes urdf worlds DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.py")
install(PROGRAMS scripts/tracking_bridge.py scripts/reset_pose.py DESTINATION lib/${PROJECT_NAME})
ament_package()
