cmake_minimum_required(VERSION 3.20)
project(PhysicsEngine)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenMP)

add_executable(physics_demo WIN32
    main.cpp
    RigidBodySystem.cpp
    NBodySystem.cpp
)

target_include_directories(physics_demo PRIVATE
    include
    vendor
    vendor/glm
    .
)

target_link_directories(physics_demo PRIVATE
    lib
)

target_link_libraries(physics_demo PRIVATE
    raylib
    opengl32
    gdi32
    winmm
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(physics_demo PRIVATE OpenMP::OpenMP_CXX)
    target_compile_options(physics_demo PRIVATE -fopenmp)
    target_link_options(physics_demo PRIVATE -fopenmp)
endif()