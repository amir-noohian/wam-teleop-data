cmake_minimum_required(VERSION 3.14)
project(wam_teleop LANGUAGES CXX)

include(GNUInstallDirs)

option(BUILD_LEADER "Build the leader executable" ON)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()

find_package(Barrett REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem system thread)
find_package(gripper CONFIG REQUIRED)
find_package(yaml-cpp 0.8 QUIET CONFIG)
if(NOT TARGET yaml-cpp::yaml-cpp)
  include(FetchContent)
  FetchContent_Declare(
    yaml-cpp
    GIT_REPOSITORY https://github.com/jbeder/yaml-cpp.git
    GIT_TAG 0.8.0
  )
  FetchContent_MakeAvailable(yaml-cpp)
endif()

include_directories(${BARRETT_INCLUDE_DIRS})
link_directories(${BARRETT_LIBRARY_DIRS})
add_definitions(${BARRETT_DEFINITIONS})

add_library(wam_teleop_common STATIC src/lib/udp_common.cpp src/lib/utils.cpp)
target_link_libraries(wam_teleop_common PUBLIC
  ${BARRETT_LIBRARIES}
  Boost::filesystem Boost::system Boost::thread yaml-cpp::yaml-cpp
)

if(BUILD_LEADER)
  add_executable(leader src/leader.cpp src/lib/leader_udp_handler.cpp src/lib/gripper_joystick.cpp)
  target_link_libraries(leader PRIVATE wam_teleop_common)
  install(TARGETS leader RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()

add_executable(follower src/follower.cpp src/lib/follower_udp_handler.cpp
  src/lib/follower_gripper.cpp src/lib/policy_command_receiver.cpp)
target_link_libraries(follower PRIVATE wam_teleop_common gripper::gripper)
install(TARGETS follower RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
install(FILES config/teleop_config.yaml DESTINATION ${CMAKE_INSTALL_DATADIR}/wam_teleop/config)

find_path(SPINNAKER_INCLUDE_DIR Spinnaker.h HINTS /opt/spinnaker/include)
find_library(SPINNAKER_LIBRARY Spinnaker HINTS /opt/spinnaker/lib)
if(SPINNAKER_INCLUDE_DIR AND SPINNAKER_LIBRARY)
  add_executable(flir_capture src/flir_capture.cpp)
  target_include_directories(flir_capture SYSTEM PRIVATE ${SPINNAKER_INCLUDE_DIR})
  target_link_libraries(flir_capture PRIVATE ${SPINNAKER_LIBRARY})
  install(TARGETS flir_capture RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
endif()
