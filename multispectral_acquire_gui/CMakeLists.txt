cmake_minimum_required(VERSION 3.0.2)
project(multispectral_acquire_gui)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  std_msgs
  cv_bridge
  actionlib
  actionlib_msgs
  message_generation
  multispectral_acquire
)

# Ensure the Python package is processed via setup.py during the catkin build
catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS rospy sensor_msgs std_msgs cv_bridge actionlib actionlib_msgs message_runtime multispectral_acquire
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  include
)

install(DIRECTORY multispectral_acquire_gui/
  DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}
)

# Ensure individual python module files are present in the installed package
# so submodules like multispectral_acquire_gui.multispectral_ros_ac can be
# imported directly from dist-packages (some catkin setups only deploy a
# package __init__.py that links to source; copying the .py files here makes
# imports reliable in all cases).
install(FILES
  multispectral_acquire_gui/FreqCounter.py
  multispectral_acquire_gui/health.py
  multispectral_acquire_gui/preview.py
  multispectral_acquire_gui/multispectral_ros_ac.py
  multispectral_acquire_gui/multispectral_dummy_ac.py
  multispectral_acquire_gui/multispectral_control.py
  DESTINATION ${CATKIN_PACKAGE_PYTHON_DESTINATION}/multispectral_acquire_gui
)

# Install only the entry-point script as an executable. Package modules
# are installed via the directory install above into
# ${CATKIN_PACKAGE_PYTHON_DESTINATION} so they are available as
# multispectral_acquire_gui.* submodules and won't be created as
# top-level modules under devel/lib which cause import shadowing.
catkin_install_python(PROGRAMS
  # multispectral_acquire_gui/FreqCounter.py  
  multispectral_acquire_gui/multispectral_control.py
  # multispectral_acquire_gui/multispectral_ros_ac.py
  # multispectral_acquire_gui/multispectral_dummy_ac.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY multispectral_acquire_gui/templates/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/templates
)
install(DIRECTORY multispectral_acquire_gui/static/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/static
)
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
