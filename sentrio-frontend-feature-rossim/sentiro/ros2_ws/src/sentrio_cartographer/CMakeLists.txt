cmake_minimum_required(VERSION 3.5)
project(sentrio_cartographer)

find_package(ament_cmake REQUIRED)

# Config ve launch dosyalarını paylaşılan dizine kur
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS
  scripts/online_navigator.py
  scripts/offline_wander.py
  scripts/map_kroki.py
  scripts/realistic_scan_throttler.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()