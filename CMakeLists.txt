cmake_minimum_required(VERSION 3.20)
project(PhysicsEngineSmokeTest)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(OpenMP)

add_executable(rigidbody_tests
    tests/test_rigidbody.cpp
    RigidBodySystem.cpp
    NBodySystem.cpp
)
target_include_directories(rigidbody_tests PRIVATE
    vendor/glm
    .
)

if(OpenMP_CXX_FOUND)
    target_link_libraries(rigidbody_tests PRIVATE OpenMP::OpenMP_CXX)

    target_compile_options(rigidbody_tests PRIVATE -fopenmp)
    target_link_options(rigidbody_tests PRIVATE -fopenmp)
else()
    message(WARNING "OpenMP not found -- rigidbody_tests will build and run correctly, just single-threaded.")
endif()