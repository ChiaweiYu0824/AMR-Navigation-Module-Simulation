cmake_minimum_required(VERSION 3.8)
project(amr_sim)

find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/cmd_vel_to_wheel.py
  DESTINATION lib/${PROJECT_NAME}
)

foreach(dir config launch meshes urdf worlds media)
  install(DIRECTORY ${dir}/
    DESTINATION share/${PROJECT_NAME}/${dir}
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
    PATTERN ".pytest_cache" EXCLUDE)
endforeach(dir)
install(FILES model.config DESTINATION share/${PROJECT_NAME})
ament_package()
