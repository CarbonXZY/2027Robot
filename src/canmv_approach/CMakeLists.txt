cmake_minimum_required(VERSION 3.8)
project(canmv_approach)
find_package(ament_cmake REQUIRED)
install(PROGRAMS approach.py DESTINATION lib/${PROJECT_NAME} RENAME approach)
install(PROGRAMS run_camera.py DESTINATION lib/${PROJECT_NAME} RENAME run_camera)
install(FILES red_cube_canmv.py camera_board_02_320x240.json
  DESTINATION share/${PROJECT_NAME})
ament_package()
