cmake_minimum_required(VERSION 3.8)
project(pure_pursuit)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

set(tracker_dependencies
  ament_index_cpp geometry_msgs nav_msgs rclcpp std_msgs
  tf2 tf2_eigen tf2_geometry_msgs visualization_msgs
)
foreach(dependency IN LISTS tracker_dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(pure_pursuit_node
  src/pure_pursuit.cpp src/pure_pursuit_core.cpp
  src/pure_pursuit_node.cpp src/pure_pursuit_viz.cpp
)
set_target_properties(pure_pursuit_node PROPERTIES OUTPUT_NAME pure_pursuit)
add_executable(stanley
  src/Stanley.cpp src/stanley_core.cpp src/stanley_node.cpp src/stanley_viz.cpp
)
add_executable(LQR
  src/KinematicModel.cpp src/LQR.cpp src/LQR_core.cpp src/LQR_node.cpp src/LQR_viz.cpp
)
add_executable(LQR_raw
  src/KinematicModel_raw.cpp src/LQR_raw.cpp src/LQR_core_raw.cpp
  src/LQR_node_raw.cpp src/LQR_viz_raw.cpp
)
add_executable(pure_pursuit_new
  src/new_pure_pursuit/pure_pursuit_new.cpp
  src/new_pure_pursuit/pure_pursuit_core_new.cpp
  src/new_pure_pursuit/pure_pursuit_node_new.cpp
  src/new_pure_pursuit/pure_pursuit_viz_new.cpp)
foreach(tracker IN ITEMS pure_pursuit_node pure_pursuit_new stanley LQR LQR_raw)
  target_compile_features(${tracker} PRIVATE cxx_std_17)
  target_include_directories(${tracker} PRIVATE include)
  target_link_libraries(${tracker} Eigen3::Eigen)
  ament_target_dependencies(${tracker} ${tracker_dependencies})
  install(TARGETS ${tracker} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(PROGRAMS scripts/frenet_planner.py scripts/kinematic_vehicle.py
  scripts/frenet_planner_final1.py scripts/frenet_planner_final2.py
  scripts/frenet_planner_old1.py scripts/frenet_planner_old2.py scripts/frenet_planner_old3.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES src/global_path_with_velocity.csv paths/simulation_path.csv scripts/global_path36412.csv
  DESTINATION share/${PROJECT_NAME}/paths)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch
  FILES_MATCHING PATTERN "*.launch.xml")
ament_package()
