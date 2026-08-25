cmake_minimum_required(VERSION 3.5.1)
project(ximea_ros_cam)

set (CMAKE_CXX_STANDARD 17)

## Set ximea environment variables
set(XIMEA_INCLUDE_PATH /usr/include)
set(XIMEA_LIBRARY m3api)

# idl
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

find_package(ament_cmake REQUIRED)
find_package(rclcpp                    REQUIRED)
find_package(sensor_msgs               REQUIRED)
find_package(image_transport           REQUIRED)
find_package(camera_info_manager       REQUIRED)
find_package(std_msgs                  REQUIRED)
find_package(diagnostic_updater        REQUIRED)

set(AMENT_DEPS
    roscpp
    sensor_msgs
    image_transport
    camera_info_manager
    std_msgs
    message_generation
    diagnostic_updater
    rosidl_default_runtime
)

## Change to OpenCV 3 if necessary
# find_package(OpenCV 3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost COMPONENTS filesystem REQUIRED)

###########
## Build ##
###########

## Declare a C++ library
add_library(${PROJECT_NAME}_lib
            src/ximea_ros_cam.cpp
)


## Specify additional locations of header files
## Your package locations should be listed before other locations
# message(INFO "DIAGNOSTIC INCLUDE DIRS ${diagnostic_updater_INCLUDE_DIRS}")
ament_target_dependencies(${PROJECT_NAME}_lib
    rclcpp
    image_transport
    diagnostic_updater
    std_msgs
    camera_info_manager
)

target_include_directories(${PROJECT_NAME}_lib PUBLIC
    include
    ${XIMEA_INCLUDE_PATH}
    ${Boost_INCLUDE_DIR}
    ${OpenCV_INCLUDE_DIRS}
)

## Link the catkin libraries
target_link_libraries(${PROJECT_NAME}_lib
    ${XIMEA_LIBRARY}
    ${LIBS}
    ${Boost_LIBRARIES}
    ${OpenCV_LIBRARIES}
    yaml-cpp
)

## Package depends on its generated messages
add_dependencies(${PROJECT_NAME}_lib ${PROJECT_NAME})

## Declare a C++ executable
add_executable(${PROJECT_NAME}_node src/ximea_ros_cam_node.cpp)

## Specify libraries to link a library or executable target against
target_link_libraries(${PROJECT_NAME}_node
                      ${XIMEA_LIBRARY}
                      ${LIBS}
                      ${OpenCV_LIBRARIES}
                      yaml-cpp
                      ${PROJECT_NAME}_lib
)

# Generate messages
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/XiImageInfo.msg"
    DEPENDENCIES std_msgs
)

rosidl_target_interfaces(${PROJECT_NAME}_lib ${PROJECT_NAME} "rosidl_typesupport_cpp")
rosidl_target_interfaces(${PROJECT_NAME}_node ${PROJECT_NAME} "rosidl_typesupport_cpp")

ament_export_dependencies(${AMENT_DEPS})
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})



#############
## Install ##
#############

# all install targets should use catkin DESTINATION variables
# See http://ros.org/doc/api/catkin/html/adv_user_guide/variables.html

## Mark executables and/or libraries for installation
# install(TARGETS ${PROJECT_NAME} ${PROJECT_NAME}_node
#     ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#     LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#     RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

# ## Mark cpp header files for installation
# install(DIRECTORY include/${PROJECT_NAME}/
#     DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#     FILES_MATCHING PATTERN "*.hpp"
# )

# ## Mark other files for installation (e.g. launch and bag files, etc.)
# install(DIRECTORY launch config
#     DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(TARGETS
    ${PROJECT_NAME}_node
    DESTINATION lib/${PROJECT_NAME}
)

# Install launch files.
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)


ament_package()
