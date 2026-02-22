cmake_minimum_required(VERSION 3.20)
project(dice_of_olympus VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(SFML 2.5 REQUIRED COMPONENTS graphics window system)
find_package(PkgConfig REQUIRED)
pkg_check_modules(BULLET REQUIRED bullet)

add_executable(dice_of_olympus src/main.cpp)

target_include_directories(dice_of_olympus PRIVATE
  ${BULLET_INCLUDE_DIRS}
)

target_link_libraries(dice_of_olympus PRIVATE
  sfml-graphics
  sfml-window
  sfml-system
  ${BULLET_LIBRARIES}
)

target_link_directories(dice_of_olympus PRIVATE ${BULLET_LIBRARY_DIRS})
target_compile_options(dice_of_olympus PRIVATE ${BULLET_CFLAGS_OTHER})

if(MSVC)
  target_compile_options(dice_of_olympus PRIVATE /W4 /permissive-)
else()
  target_compile_options(dice_of_olympus PRIVATE -Wall -Wextra -Wpedantic)
endif()
