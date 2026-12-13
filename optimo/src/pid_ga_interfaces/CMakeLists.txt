cmake_minimum_required(VERSION 3.8)
project(pid_ga_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Genera el código (Python y C++) de los mensajes a partir de los .msg
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GaConfig.msg"
  "msg/GaResult.msg"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
