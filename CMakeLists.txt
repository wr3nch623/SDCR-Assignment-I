cmake_minimum_required(VERSION 3.20)

project(sdcr)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

# find dependencies
set(HW_IF_INCLUDE_DEPENDS
  pluginlib
  rcpputils
  hardware_interface
)
set(REF_GEN_INCLUDE_DEPENDS
  kdl_parser
  rclcpp
  trajectory_msgs
  sensor_msgs
)
set(CONTROLLER_INCLUDE_DEPENDS
  pluginlib
  rcpputils
  controller_interface
  realtime_tools
  trajectory_msgs
)

# find dependencies
find_package(backward_ros REQUIRED)
find_package(ament_cmake REQUIRED)
foreach(Dependency IN ITEMS ${HW_IF_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
foreach(Dependency IN ITEMS ${REF_GEN_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()
foreach(Dependency IN ITEMS ${CONTROLLER_INCLUDE_DEPENDS})
  find_package(${Dependency} REQUIRED)
endforeach()


set(COPPELIA_CPP_DIR
    "$ENV{COPPELIASIM_ROOT_DIR}/programming/zmqRemoteApi/clients/cpp")

add_subdirectory("${COPPELIA_CPP_DIR}"
                 "${CMAKE_CURRENT_BINARY_DIR}/coppelia_client"
                 EXCLUDE_FROM_ALL
)
set_target_properties(RemoteAPIClient PROPERTIES
  POSITION_INDEPENDENT_CODE ON
)

add_library(sdcr_sysinterface SHARED
  src/systeminterface/sysInterface.cpp
)

ament_target_dependencies(sdcr_sysinterface PUBLIC
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

## COMPILE
add_executable(send_trajectory Send_Trajectory/send_trajectory.cpp)

ament_target_dependencies(
  send_trajectory PUBLIC
  ${REF_GEN_INCLUDE_DEPENDS}

)


#add_executable(zeromq_wrapper src/zeromq_wrapper.cpp)
#target_include_directories(zeromq_wrapper PRIVATE "${COPPELIA_CPP_DIR}")
#target_link_libraries(zeromq_wrapper PRIVATE RemoteAPIClient)

install(TARGETS sdcr_sysinterface
  LIBRARY DESTINATION lib
)

install(DIRECTORY
  urdf
  bringup/launch
  bringup/config
  DESTINATION share/${PROJECT_NAME}
)

install(
    TARGETS send_trajectory
    RUNTIME DESTINATION lib/sdcr
)

target_include_directories(sdcr_sysinterface PRIVATE "${COPPELIA_CPP_DIR}")
target_link_libraries(sdcr_sysinterface PRIVATE RemoteAPIClient)

pluginlib_export_plugin_description_file(hardware_interface sdcr.xml)

install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})
ament_package()