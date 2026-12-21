cmake_minimum_required(VERSION 3.8)
project(car_sim LANGUAGES NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds urdf config
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/imu_sim.py
  scripts/imu_control.py
  scripts/keyboard_tilt.py
  scripts/imu_serial.py
  scripts/serial_monitor.py
  scripts/auto_lap.py
  scripts/cmd_mux.py
  scripts/view_control.py
  scripts/warehouse_ui.py
  scripts/fire_sim.py
  scripts/route_grid.py
  scripts/fire_marker.py
  scripts/drill_rules.py
  scripts/patrol.py
  scripts/observation.py
  scripts/scout.py
  scripts/response.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
