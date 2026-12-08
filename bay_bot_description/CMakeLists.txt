cmake_minimum_required(VERSION 3.8)
project(bay_bot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf rviz launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # This project does not use copyright headers
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
