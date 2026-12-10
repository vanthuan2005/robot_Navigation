cmake_minimum_required(VERSION 3.8)
project(rn_base)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/base_driver.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/base_protocol.py scripts/base_host.py scripts/base_publication.py scripts/publication_ipc.py DESTINATION lib/${PROJECT_NAME})
ament_package()
