cmake_minimum_required(VERSION 3.8)
project(cell_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch meshes rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/tcp_table.py DESTINATION lib/${PROJECT_NAME})

ament_package()
