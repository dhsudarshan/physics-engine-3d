// tests/test_rigidbody.cpp
//
// Standalone sanity tests for RigidBodySystem::integrate_rotation() and
// RigidBodySystem::recompute_inertia_tensor(). No test framework required —
// plain assert(). If every assert passes, the program prints "ALL TESTS
// PASSED" and exits 0. If any assert fails, the program crashes at that
// line with a clear message telling you exactly which check failed.
//
// This file is separate from your demo's main.cpp on purpose — it has its
// own main() and is compiled/run independently (see chat for the CMake
// steps).

#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "RigidBody.h"
#include "RigidBodySystem.h"

// Small helper since we're comparing floats, not doing exact equality
bool nearly_equal(float a, float b, float epsilon = 0.0001f) {
    return std::abs(a - b) < epsilon;
}

void test_quaternion_stays_normalized() {
    printf("Test 1: quaternion stays normalized over many frames... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.angular_velocity = glm::vec3(1.0f, 0.5f, 0.2f); // arbitrary spin

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

    // 10,000 frames at 60fps ~= 2.7 minutes of simulated spin.
    // If normalize() were ever skipped, this is where drift would show up.
    for (int i = 0; i < 10000; ++i) {
        system.integrate_rotation(bodies, 0.016f);
    }

    float len = glm::length(bodies[0].orientation);
    assert(nearly_equal(len, 1.0f));

    printf("PASSED\n");
}

void test_solid_sphere_inertia_identity_orientation() {
    printf("Test 2: solid sphere inertia matches hand calculation... ");

    RigidBody b;
    b.inv_mass = 1.0f; // mass = 1
    b.radius = 1.0f;
    b.inertia_preset = InertiaPreset::SOLID_SPHERE;
    b.orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); // identity, no rotation

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);

    // Hand calc: I = 2/5 * m * r^2 = 2/5 * 1 * 1^2 = 0.4 -> inv_I = 2.5
    // With identity orientation, R * I * R^T collapses back to I itself,
    // so this isolates "is the preset formula right" from "is the R*I*R^T
    // rotation right" (that's covered separately in Test 3).
    assert(nearly_equal(b.inv_inertia_world[0][0], 2.5f));
    assert(nearly_equal(b.inv_inertia_world[1][1], 2.5f));
    assert(nearly_equal(b.inv_inertia_world[2][2], 2.5f));

    printf("PASSED\n");
}

void test_inertia_rotates_with_orientation() {
    printf("Test 3: inertia tensor rotates correctly with orientation... ");

    // Use a box with DIFFERENT extents on each axis, so rotating it actually
    // changes which world-space axis each inertia value lines up with.
    // A sphere or cube wouldn't catch a bug here since all axes match.
    RigidBody b;
    b.inv_mass = 1.0f; // mass = 1
    b.half_extents = glm::vec3(0.5f, 1.0f, 1.5f); // w=1, h=2, d=3
    b.inertia_preset = InertiaPreset::SOLID_BOX;
    b.orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); // identity first

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);
    float ix_before = b.inv_inertia_world[0][0];
    float iy_before = b.inv_inertia_world[1][1];

    // Now rotate 90 degrees around Z. This should swap the X and Y
    // inertia values (roughly) since the box's local X/Y axes swap places
    // in world space.
    b.orientation = glm::angleAxis(glm::radians(90.0f), glm::vec3(0.0f, 0.0f, 1.0f));
    system.recompute_inertia_tensor(b);
    float ix_after = b.inv_inertia_world[0][0];
    float iy_after = b.inv_inertia_world[1][1];

    assert(nearly_equal(ix_after, iy_before));
    assert(nearly_equal(iy_after, ix_before));

    printf("PASSED\n");
}

void test_no_torque_no_change() {
    printf("Test 4: no torque means no change in angular velocity... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.angular_velocity = glm::vec3(0.3f, 0.0f, 0.0f);
    b.torque_accum = glm::vec3(0.0f); // nothing applied

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };
    system.integrate_rotation(bodies, 0.016f);

    assert(nearly_equal(bodies[0].angular_velocity.x, 0.3f));
    assert(nearly_equal(bodies[0].angular_velocity.y, 0.0f));
    assert(nearly_equal(bodies[0].angular_velocity.z, 0.0f));

    printf("PASSED\n");
}

void test_static_bodies_untouched() {
    printf("Test 5: static bodies are skipped / zeroed correctly... ");

    RigidBody b;
    b.inv_mass = 0.0f; // static
    b.angular_velocity = glm::vec3(5.0f, 5.0f, 5.0f); // leftover/garbage value

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };
    system.integrate_rotation(bodies, 0.016f);
    system.recompute_inertia_tensor(bodies[0]);

    // integrate_rotation should skip statics entirely - angular_velocity
    // must be untouched, not zeroed, not modified at all.
    assert(nearly_equal(bodies[0].angular_velocity.x, 5.0f));
    assert(nearly_equal(bodies[0].angular_velocity.y, 5.0f));
    assert(nearly_equal(bodies[0].angular_velocity.z, 5.0f));

    // recompute_inertia_tensor should explicitly zero out inv_inertia_world
    // for statics (infinite mass -> zero inverse -> never rotated by torque)
    assert(nearly_equal(bodies[0].inv_inertia_world[0][0], 0.0f));
    assert(nearly_equal(bodies[0].inv_inertia_world[1][1], 0.0f));
    assert(nearly_equal(bodies[0].inv_inertia_world[2][2], 0.0f));

    printf("PASSED\n");
}

int main() {
    printf("Running RigidBodySystem tests...\n\n");

    test_quaternion_stays_normalized();
    test_solid_sphere_inertia_identity_orientation();
    test_inertia_rotates_with_orientation();
    test_no_torque_no_change();
    test_static_bodies_untouched();

    printf("\nALL TESTS PASSED\n");
    return 0;
}
