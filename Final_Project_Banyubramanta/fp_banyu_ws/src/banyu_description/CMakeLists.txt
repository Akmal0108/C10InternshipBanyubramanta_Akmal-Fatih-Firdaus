cmake_minimum_required(VERSION 3.8)
project(banyu_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

ament_python_install_package(${PROJECT_NAME})

add_library(lumen_light_controller SHARED
  src/lumen_light_controller.cpp
)
target_compile_features(lumen_light_controller PUBLIC cxx_std_17)
target_link_libraries(lumen_light_controller
  gz-sim8::gz-sim8
  gz-plugin2::gz-plugin2
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

install(TARGETS lumen_light_controller
  LIBRARY DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  materials
  meshes
  urdf
  worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/sim_suction_manager.py
  scripts/rov_camera_viewer.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
