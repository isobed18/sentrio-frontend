cmake_minimum_required(VERSION 3.10)
project(sentrio_v2)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS
  scripts/pose_publisher.py
  scripts/navigator.py
  scripts/cmd_vel_mux.py
  scripts/kroki_saver.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
