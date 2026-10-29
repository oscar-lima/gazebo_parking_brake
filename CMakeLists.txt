cmake_minimum_required(VERSION 3.5.1)
project(gazebo_parking_brake)

find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs std_msgs)
find_package(gazebo REQUIRED)

catkin_package()

include_directories(${catkin_INCLUDE_DIRS} ${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})
set(CMAKE_CXX_STANDARD 17)

add_library(gazebo_parking_brake src/parking_brake_plugin.cpp)
target_link_libraries(gazebo_parking_brake ${catkin_LIBRARIES} ${GAZEBO_LIBRARIES})

install(TARGETS gazebo_parking_brake LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
