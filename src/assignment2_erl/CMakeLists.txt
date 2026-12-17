cmake_minimum_required(VERSION 3.20)
project(assignment2_erl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(assignment_msg REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(plansys2_executor REQUIRED)
find_package(plansys2_problem_expert REQUIRED)
find_package(plansys2_domain_expert REQUIRED)
find_package(plansys2_planner REQUIRED)
find_package(plansys2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(aruco_opencv_msgs REQUIRED)
find_package(image_transport REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(treasure_hunt_interfaces REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# Image detection component
add_library(image_detection_comp SHARED src/image_detection.cpp)
target_include_directories(image_detection_comp PRIVATE include)
target_link_libraries(image_detection_comp PUBLIC
  rclcpp::rclcpp
  rclcpp_components::component
  ${sensor_msgs_TARGETS}
  ${aruco_opencv_msgs_TARGETS}
  ${assignment_msg_TARGETS}
)
rclcpp_components_register_node(image_detection_comp
  PLUGIN "assignment2_erl::DetectionManager"
  EXECUTABLE image_detection_node
)

# Image annotator component
# add_library(image_annotator_comp SHARED src/image_annotator.cpp)
# target_include_directories(image_annotator_comp PRIVATE include ${OpenCV_INCLUDE_DIRS})
# target_link_libraries(image_annotator_comp PUBLIC
#   rclcpp::rclcpp
#   rclcpp_components::component
#   ${sensor_msgs_TARGETS}
#   image_transport::image_transport
#   cv_bridge::cv_bridge
#   ${OpenCV_LIBS}
#   ${assignment_msg_TARGETS}
# )
# rclcpp_components_register_node(image_annotator_comp
#   PLUGIN "assignment2_erl::ImageAnnotator"
#   EXECUTABLE image_annotator_node
# )

# PlanSys2 action executors
add_executable(search_marker_action src/search_marker_action.cpp)
ament_target_dependencies(search_marker_action
  assignment_msg
  geometry_msgs
  lifecycle_msgs
  plansys2_executor
  rclcpp
)

add_executable(read_clue_action src/read_clue_action.cpp)
ament_target_dependencies(read_clue_action
  assignment_msg
  lifecycle_msgs
  plansys2_executor
  plansys2_problem_expert
  rclcpp
  treasure_hunt_interfaces
)

add_executable(pick_key_action src/pick_key_action.cpp)
ament_target_dependencies(pick_key_action
  lifecycle_msgs
  plansys2_executor
  rclcpp
)

add_executable(claim_treasure_action src/claim_treasure_action.cpp)
ament_target_dependencies(claim_treasure_action
  lifecycle_msgs
  plansys2_executor
  rclcpp
  geometry_msgs
)

add_executable(move_to_action src/move_to_action.cpp)
ament_target_dependencies(move_to_action
  lifecycle_msgs
  nav2_msgs
  nav_msgs
  plansys2_executor
  rclcpp
  rclcpp_action
)
target_link_libraries(move_to_action yaml-cpp::yaml-cpp)

add_executable(mission_controller src/mission_controller.cpp)
ament_target_dependencies(mission_controller
  plansys2_domain_expert
  plansys2_executor
  plansys2_msgs
  plansys2_planner
  plansys2_problem_expert
  rclcpp
)

# Install
install(TARGETS
  image_detection_comp
  search_marker_action
  read_clue_action
  pick_key_action
  claim_treasure_action
  move_to_action
  mission_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  models
  worlds
  urdf
  rviz
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()