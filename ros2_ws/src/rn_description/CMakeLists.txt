cmake_minimum_required(VERSION 3.8)
project(rn_description)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})
ament_package()
