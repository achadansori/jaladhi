cmake_minimum_required(VERSION 3.16)
project(jaladhi_gazebo)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)

foreach(name vessel traffic)
  add_library(jaladhi_${name} SHARED src/${name}_system.cpp)
  target_include_directories(jaladhi_${name} PRIVATE include)
  target_link_libraries(jaladhi_${name}
    Eigen3::Eigen gz-sim8::gz-sim8 gz-plugin2::register gz-transport13::gz-transport13)
  install(TARGETS jaladhi_${name} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY config data launch models DESTINATION share/${PROJECT_NAME})
file(GLOB scripts CONFIGURE_DEPENDS scripts/*.py)
install(PROGRAMS ${scripts} DESTINATION lib/${PROJECT_NAME})

ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")
ament_package()
