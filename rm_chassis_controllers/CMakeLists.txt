cmake_minimum_required(VERSION 3.10)
project(rm_chassis_controllers)

## Use C++14
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror -Wno-enum-compare)

## Find catkin macros and libraries
find_package(catkin REQUIRED
        COMPONENTS
        roscpp
        rm_msgs
        urdf

        rm_common

        controller_interface
        effort_controllers
        tf2_geometry_msgs
        nav_msgs
        angles
        dynamic_reconfigure
)

find_package(Eigen3 REQUIRED)

generate_dynamic_reconfigure_options(
  cfg/LQRWeight.cfg
)

###################################
## catkin specific configuration ##
###################################
## The catkin_package macro generates cmake config files for your package
## Declare things to be passed to dependent projects
## INCLUDE_DIRS: uncomment this if your package contains header files
## LIBRARIES: libraries you create in this project that dependent projects also need
## CATKIN_DEPENDS: catkin_packages dependent projects also need
## DEPENDS: system dependencies of this project that dependent projects also need
catkin_package(
        INCLUDE_DIRS
        include
        ${EIGEN3_INCLUDE_DIR}
        LIBRARIES
        CATKIN_DEPENDS
        roscpp
        rm_msgs
        urdf

        rm_common

        effort_controllers
        tf2_geometry_msgs
        nav_msgs
        angles
        dynamic_reconfigure
        LIBRARIES ${PROJECT_NAME}
)

###########
## Build ##
###########

## Specify additional locations of header files
include_directories(
        include
        include/rm_chassis_controllers
        ${catkin_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIR}
)

file(GLOB_RECURSE BIPEDAL_SOURCES
        "src/bipedal_wheel_controller/*.cpp"
        "src/bipedal_wheel_controller/*.c"
)

## Declare cpp executables
add_library(${PROJECT_NAME}
        src/chassis_base.cpp
        src/omni.cpp
        src/sentry.cpp
        src/swerve.cpp
        src/balance.cpp
        src/active_suspension.cpp
        ${BIPEDAL_SOURCES}
)

## Specify libraries to link executable targets against
target_link_libraries(${PROJECT_NAME}
        ${catkin_LIBRARIES}
)

add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})

option(RM_BUILD_SERIAL_LEG_RL "Build the serial-leg ONNX controller" OFF)
if(RM_BUILD_SERIAL_LEG_RL)
  set(ONNXRUNTIME_ROOT "" CACHE PATH "ONNX Runtime SDK directory")
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include")
  find_library(ONNXRUNTIME_LIBRARY onnxruntime HINTS "${ONNXRUNTIME_ROOT}/lib" "${ONNXRUNTIME_ROOT}/lib64")
  if(NOT ONNXRUNTIME_INCLUDE_DIR OR NOT ONNXRUNTIME_LIBRARY)
    message(FATAL_ERROR "Set ONNXRUNTIME_ROOT to the ONNX Runtime SDK directory")
  endif()
  find_package(Threads REQUIRED)
  add_library(rm_serial_leg_rl SHARED
    src/serial_leg_rl/controller.cpp
    src/serial_leg_rl/policy.cpp
  )
  target_link_libraries(rm_serial_leg_rl PRIVATE ${PROJECT_NAME} ${catkin_LIBRARIES}
    "${ONNXRUNTIME_LIBRARY}" Threads::Threads)
  target_include_directories(rm_serial_leg_rl SYSTEM PRIVATE "${ONNXRUNTIME_INCLUDE_DIR}")
  add_dependencies(rm_serial_leg_rl ${PROJECT_NAME}_gencfg ${catkin_EXPORTED_TARGETS})
  install(TARGETS rm_serial_leg_rl LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
endif()

#############
## Install ##
#############

# Mark executables and/or libraries for installation
install(
        TARGETS ${PROJECT_NAME}
        ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
        RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Mark cpp header files for installation
install(
        DIRECTORY include/${PROJECT_NAME}/
        DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
        FILES_MATCHING PATTERN "*.h"
)

# Mark other files for installation
install(
        DIRECTORY test policy
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(
        FILES rm_chassis_controllers_plugins.xml
        DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

#############
## Testing ##
#############

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  find_package(yaml-cpp REQUIRED)
  catkin_add_gtest(jump_state_machine_test test/jump_state_machine_test.cpp)
  if(TARGET jump_state_machine_test)
    target_link_libraries(jump_state_machine_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()
  add_executable(contact_estimator_replay test/contact_estimator_replay.cpp)
  target_link_libraries(contact_estimator_replay ${PROJECT_NAME} ${catkin_LIBRARIES} yaml-cpp)
  catkin_add_gtest(contact_estimator_test test/contact_estimator_test.cpp)
  if(TARGET contact_estimator_test)
    target_link_libraries(contact_estimator_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()
  add_rostest_gtest(bipedal_observation_test test/bipedal_observation.test test/bipedal_observation_test.cpp)
  if(TARGET bipedal_observation_test)
    target_link_libraries(bipedal_observation_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()
endif()
