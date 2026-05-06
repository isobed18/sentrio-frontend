cmake_minimum_required(VERSION 3.8)
project(sentrio_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  urdf
  worlds
  launch
  config
  description
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
