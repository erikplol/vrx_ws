cmake_minimum_required(VERSION 3.16)
project(vrx_rbb)

find_package(ament_cmake REQUIRED)

# Models go on GZ_SIM_RESOURCE_PATH (hooks), so model://rbb_6m5 resolves.
install(DIRECTORY models DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config launch urdf rviz worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/rbb_control_gui.py DESTINATION lib/${PROJECT_NAME}
        RENAME rbb_control_gui)

ament_environment_hooks("hooks/hook.dsv.in")
ament_environment_hooks("hooks/hook.sh.in")

ament_package()
