cmake_minimum_required(VERSION 3.0.2)
project(multispectral_acquire)

add_compile_options(-std=c++17)
list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  camera_info_manager
  message_generation
  roslib
)

find_package(OpenCV REQUIRED)
find_package(yaml-cpp REQUIRED)
# Vendor camera SDKs (installed by hand, see the README): each camera handler
# is built only when its SDK is found, so messages, crop nodes, the dummy
# camera handler, the Python nodes and the tests also build off the robot.
find_package(pylon QUIET)
find_package(Spinnaker QUIET) # cmake/FindSpinnaker.cmake

# Python module src/multispectral_acquire (version_info, shared by the scripts);
# must come before generate_messages()
catkin_python_setup()

add_message_files(
  DIRECTORY msg
  FILES 
    ImageMetadata.msg
    ImageWithMetadata.msg
    TriggerStamp.msg
)
generate_messages(
  DEPENDENCIES std_msgs sensor_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs cv_bridge image_transport camera_info_manager message_runtime
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}
  src  # For core/ and ros_utils/ headers
)

# Utils and core sources
set(MULTISPECTRAL_UTILS
  src/core/utils/image_metadata.cpp
  src/core/utils/logging_utils.h
)
set(CAMERA_CORE
  src/core/camera_drivers/camera_adapter.cpp
)

# Camera handler nodes: one executable per camera SDK (same node, different adapter)
set(CAMERA_HANDLERS dummy_camera_handler)
if(pylon_FOUND)
  add_executable(basler_camera_handler src/camera_handler_node.cpp src/core/camera_drivers/basler_adapter.cpp ${CAMERA_CORE} ${MULTISPECTRAL_UTILS})
  target_link_libraries(basler_camera_handler ${catkin_LIBRARIES} ${OpenCV_LIBS} pylon::pylon yaml-cpp)
  add_dependencies(basler_camera_handler ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  list(APPEND CAMERA_HANDLERS basler_camera_handler)
else()
  message(WARNING "pylon SDK not found: basler_camera_handler is not built")
endif()
if(Spinnaker_FOUND)
  add_executable(flir_camera_handler src/camera_handler_node.cpp src/core/camera_drivers/flir_adapter.cpp ${CAMERA_CORE} ${MULTISPECTRAL_UTILS})
  target_link_libraries(flir_camera_handler ${catkin_LIBRARIES} ${OpenCV_LIBS} pthread dl Spinnaker::Spinnaker yaml-cpp)
  add_dependencies(flir_camera_handler ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
  list(APPEND CAMERA_HANDLERS flir_camera_handler)
else()
  message(WARNING "Spinnaker SDK not found: flir_camera_handler is not built")
endif()
add_executable(dummy_camera_handler src/camera_handler_node.cpp src/core/camera_drivers/dummy_adapter.cpp ${CAMERA_CORE} ${MULTISPECTRAL_UTILS})
target_link_libraries(dummy_camera_handler ${catkin_LIBRARIES} ${OpenCV_LIBS} yaml-cpp)
add_dependencies(dummy_camera_handler ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# LiDAR crop nodes
add_executable(pointcloud_crop_node src/pointcloud_crop_node.cpp ${MULTISPECTRAL_UTILS})
add_executable(image_crop_node src/image_crop_node.cpp ${MULTISPECTRAL_UTILS})
target_link_libraries(pointcloud_crop_node ${catkin_LIBRARIES} ${OpenCV_LIBS} yaml-cpp)
add_dependencies(pointcloud_crop_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

target_link_libraries(image_crop_node ${catkin_LIBRARIES} ${OpenCV_LIBS} yaml-cpp)
add_dependencies(image_crop_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})

# Offline unit tests (catkin_make run_tests; the other tests: test/README.md)
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_trigger_aligner test/test_trigger_aligner.cpp)
  catkin_add_gtest(test_timestamp_calibration test/test_timestamp_calibration.cpp)
  catkin_add_nosetests(test/test_sync_core.py)
  catkin_add_nosetests(test/test_cleanup_stale_nodes.py)
  catkin_add_nosetests(test/test_check_capture.py)
endif()

# Install the nodes and tools in scripts/
catkin_install_python(PROGRAMS
  scripts/buffer_handler_node.py
  scripts/cleanup_stale_nodes.py
  scripts/npy_to_png.py
  scripts/recording_control_node.py
  scripts/session_metadata_node.py
  scripts/storage_monitor_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(PROGRAMS scripts/launch_with_timestamp.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS
  ${CAMERA_HANDLERS} pointcloud_crop_node image_crop_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
install(DIRECTORY conf/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/conf
)