# Gazebo system plugins for the simulation; scripts/sim.sh builds them into
# sim/generated/plugins and puts that on GZ_SIM_SYSTEM_PLUGIN_PATH.
cmake_minimum_required(VERSION 3.16)
project(wukong_sim_plugins CXX)
set(CMAKE_CXX_STANDARD 17)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(gz-sim8 REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(WukongShadowTextureSize SHARED shadow_texture_size.cc)
target_link_libraries(WukongShadowTextureSize PRIVATE
  gz-sim8::gz-sim8 gz-plugin2::register ${CMAKE_DL_LIBS})
