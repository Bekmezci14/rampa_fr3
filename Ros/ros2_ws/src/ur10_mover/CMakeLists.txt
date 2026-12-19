cmake_minimum_required(VERSION 3.8)
project(ur10_mover)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/ListOfFloats.msg
  msg/ListOfPoses.msg
  srv/DiscardService.srv
  srv/ExecutionService.srv
  srv/GetTrainingDataService.srv
  srv/GripperService.srv
  srv/PlannerService.srv
  srv/SampleService.srv
  srv/StateService.srv
  srv/TrainingDataService.srv
  srv/TrainingService.srv
  DEPENDENCIES geometry_msgs moveit_msgs
)

# fr3_common.py is imported by the scripts next to it.
install(PROGRAMS
  scripts/mover.py
  scripts/go_home.py
  scripts/test_draw.py
  scripts/fr3_common.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
