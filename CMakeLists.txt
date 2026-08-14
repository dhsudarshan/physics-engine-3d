cmake_minimum_required(VERSION 3.20)
project(PhysicsEngineSmokeTest)

set(CMAKE_CXX_STANDARD 20)

add_executable(rigidbody_tests
    tests/test_rigidbody.cpp
    RigidBodySystem.cpp
    NBodySystem.cpp
)
target_include_directories(rigidbody_tests PRIVATE
    vendor/glm
    .
)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)