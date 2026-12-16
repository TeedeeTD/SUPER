cmake_minimum_required(VERSION 3.5)

project(marsim_render)

if (NOT CMAKE_C_STANDARD)
    set(CMAKE_C_STANDARD 99)
endif ()
if (NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif ()

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Wnon-virtual-dtor -Woverloaded-virtual)
endif ()


set(CMAKE_BUILD_TYPE Release)  # Options: Release, RelWithDebInfo
set(CMAKE_CXX_FLAGS "-O3 -Wall")
# FIXME! This is a temporary fix to suppress warnings from glad
add_compile_options(-Wno-pedantic)
#set(CMAKE_BUILD_TYPE Debug)
#set(CMAKE_CXX_FLAGS  "-O -Wall -g")
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

# Add compiler flags to treat all warnings as errors
if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    # Enable all common warnings and treat them as errors
    message(STATUS "GCC or Clang detected, adding -Wall -Wextra -Werror")
    add_compile_options(-Wall -Wextra -Wunused)
elseif (CMAKE_CXX_COMPILER_ID STREQUAL "MSVC")
    # Enable warning level 4 and treat all warnings as errors for MSVC
    message(STATUS "MSVC detected, adding /W4 /WX")
    add_compile_options(/W4 /WX)
endif ()


# Add preprocessor definitions
add_definitions(-DROOT_DIR=\"${CMAKE_CURRENT_SOURCE_DIR}/\")

# Find required packages
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GLEW QUIET)
find_package(OpenGL QUIET)
find_package(glfw3 QUIET)
find_package(PCL REQUIRED)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)

file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/marsim_render")

if (glfw3_FOUND AND GLEW_FOUND AND OpenGL_FOUND)
    set(MARSIM_USE_OPENGL_VAL 1)
    set(includes
            include
            ${Eigen3_INCLUDE_DIRS}
            ${OpenCV_INCLUDE_DIRS}
            ${Pangolin_INCLUDE_DIRS}
            ${OPENGL_INCLUDE_DIR}
            ${GLEW_INCLUDE_DIRS}
            ${glfw3_INCLUDE_DIRS}
            ${PCL_INCLUDE_DIRS}
    )
    set(third_party_libs
            ${OpenCV_LIBRARIES}
            ${Pangolin_LIBRARIES}
            ${OPENGL_LIBRARIES}
            ${GLEW_LIBRARIES}
            ${glfw3_LIBRARIES}
            ${PCL_LIBRARIES}
            OpenMP::OpenMP_CXX
            glfw
            dl
            yaml-cpp
    )
    set(MARSIM_SOURCES
            include/glad/glad.c
            src/marsim_render.cpp
    )
else ()
    set(MARSIM_USE_OPENGL_VAL 0)
    message(STATUS "[marsim_render] glfw3/OpenGL not found; building CPU spherical Z-buffer backend")
    set(includes
            include
            ${Eigen3_INCLUDE_DIRS}
            ${OpenCV_INCLUDE_DIRS}
            ${PCL_INCLUDE_DIRS}
    )
    set(third_party_libs
            ${OpenCV_LIBRARIES}
            ${PCL_LIBRARIES}
            OpenMP::OpenMP_CXX
            yaml-cpp
    )
    set(MARSIM_SOURCES
            src/marsim_render_cpu.cpp
    )
endif ()

file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/marsim_render/backend_config.h"
     "#pragma once\n#define MARSIM_USE_OPENGL ${MARSIM_USE_OPENGL_VAL}\n")

set(ros_libs
        rclcpp
        std_msgs
)


include_directories(
        ${CMAKE_CURRENT_BINARY_DIR}
        ${includes}
)

add_library(${PROJECT_NAME} SHARED
        ${MARSIM_SOURCES}
)

target_include_directories(${PROJECT_NAME} PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
)


ament_target_dependencies(${PROJECT_NAME} PUBLIC
        ${ros_libs}
)
target_link_libraries(${PROJECT_NAME} PUBLIC
    ${third_party_libs}
)

install(TARGETS
        ${PROJECT_NAME}
        ARCHIVE DESTINATION lib
        LIBRARY DESTINATION lib
        RUNTIME DESTINATION bin
)

ament_export_libraries(${PROJECT_NAME}
        ${third_party_libs}
)
ament_export_include_directories(${includes})
install(DIRECTORY include/
        DESTINATION include/
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/marsim_render/backend_config.h"
        DESTINATION include/marsim_render
)

ament_package()