#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "RigidBody.h"
#include "RigidBodySystem.h"
#include "NBodySystem.h"

bool nearly_equal(float a, float b, float epsilon = 0.0001f) {
    return std::abs(a - b) < epsilon;
}

void test_quaternion_stays_normalized() {
    printf("Test 1: quaternion stays normalized over many frames... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.angular_velocity = glm::vec3(1.0f, 0.5f, 0.2f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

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
    b.inv_mass = 1.0f;
    b.radius = 1.0f;
    b.inertia_preset = InertiaPreset::SOLID_SPHERE;
    b.orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);

    assert(nearly_equal(b.inv_inertia_world[0][0], 2.5f));
    assert(nearly_equal(b.inv_inertia_world[1][1], 2.5f));
    assert(nearly_equal(b.inv_inertia_world[2][2], 2.5f));

    printf("PASSED\n");
}

void test_inertia_rotates_with_orientation() {
    printf("Test 3: inertia tensor rotates correctly with orientation... ");

    RigidBody b;
    b.inv_mass = 1.0f; // mass = 1
    b.half_extents = glm::vec3(0.5f, 1.0f, 1.5f);
    b.inertia_preset = InertiaPreset::SOLID_BOX;
    b.orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);
    float ix_before = b.inv_inertia_world[0][0];
    float iy_before = b.inv_inertia_world[1][1];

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
    b.torque_accum = glm::vec3(0.0f);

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
    b.inv_mass = 0.0f;
    b.angular_velocity = glm::vec3(5.0f, 5.0f, 5.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };
    system.integrate_rotation(bodies, 0.016f);
    system.recompute_inertia_tensor(bodies[0]);

    assert(nearly_equal(bodies[0].angular_velocity.x, 5.0f));
    assert(nearly_equal(bodies[0].angular_velocity.y, 5.0f));
    assert(nearly_equal(bodies[0].angular_velocity.z, 5.0f));

    assert(nearly_equal(bodies[0].inv_inertia_world[0][0], 0.0f));
    assert(nearly_equal(bodies[0].inv_inertia_world[1][1], 0.0f));
    assert(nearly_equal(bodies[0].inv_inertia_world[2][2], 0.0f));

    printf("PASSED\n");
}

void test_nbody_symmetric_attraction() {
    printf("Test 6: two equal-mass bodies attract each other symmetrically... ");

    RigidBody a, b;
    a.inv_mass = 1.0f;
    b.inv_mass = 1.0f;
    a.position = glm::vec3(-1.0f, 0.0f, 0.0f);
    b.position = glm::vec3(1.0f, 0.0f, 0.0f);

    NBodySystem system;
    std::vector<RigidBody> bodies = { a, b };
    system.accumulate_forces(bodies);

    assert(bodies[0].force_accum.x > 0.0f);
    assert(bodies[1].force_accum.x < 0.0f);

    assert(nearly_equal(bodies[0].force_accum.x, -bodies[1].force_accum.x));
    assert(nearly_equal(bodies[0].force_accum.y, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.z, 0.0f));

    printf("PASSED\n");
}

void test_nbody_gravity_override_bypasses_pairwise() {
    printf("Test 7: gravity_override is NOT touched by accumulate_forces()... ");

    RigidBody a, b;
    a.inv_mass = 1.0f;
    a.use_gravity_override = true;
    a.gravity_override = glm::vec3(0.0f, -5.0f, 0.0f);
    a.position = glm::vec3(0.0f, 0.0f, 0.0f);

    b.inv_mass = 1.0f;
    b.position = glm::vec3(1.0f, 0.0f, 0.0f);

    NBodySystem system;
    std::vector<RigidBody> bodies = { a, b };
    system.accumulate_forces(bodies);

    assert(nearly_equal(bodies[0].force_accum.x, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.y, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.z, 0.0f));

    printf("PASSED\n");
}

void test_nbody_static_body_not_attracted_or_attractor() {
    printf("Test 8: static body neither pulled nor pulls others... ");

    RigidBody a, b;
    a.inv_mass = 0.0f;
    a.position = glm::vec3(0.0f, 0.0f, 0.0f);

    b.inv_mass = 1.0f;
    b.position = glm::vec3(1.0f, 0.0f, 0.0f);

    NBodySystem system;
    std::vector<RigidBody> bodies = { a, b };
    system.accumulate_forces(bodies);

    assert(nearly_equal(bodies[0].force_accum.x, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.y, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.z, 0.0f));

    assert(nearly_equal(bodies[1].force_accum.x, 0.0f));
    assert(nearly_equal(bodies[1].force_accum.y, 0.0f));
    assert(nearly_equal(bodies[1].force_accum.z, 0.0f));

    printf("PASSED\n");
}

void test_nbody_sleeping_body_skipped() {
    printf("Test 9: sleeping body is skipped entirely... ");

    RigidBody a, b;
    a.inv_mass = 1.0f;
    a.sleeping = true;
    a.force_accum = glm::vec3(9.0f, 9.0f, 9.0f);
    a.position = glm::vec3(0.0f, 0.0f, 0.0f);

    b.inv_mass = 1.0f;
    b.position = glm::vec3(1.0f, 0.0f, 0.0f);

    NBodySystem system;
    std::vector<RigidBody> bodies = { a, b };
    system.accumulate_forces(bodies);

    assert(nearly_equal(bodies[0].force_accum.x, 9.0f));
    assert(nearly_equal(bodies[0].force_accum.y, 9.0f));
    assert(nearly_equal(bodies[0].force_accum.z, 9.0f));

    printf("PASSED\n");
}

void test_nbody_integrate_moves_bodies_toward_each_other() {
    printf("Test 10: full accumulate+integrate step moves bodies toward each other... ");

    RigidBody a, b;
    a.inv_mass = 1.0f;
    b.inv_mass = 1.0f;
    a.position = glm::vec3(-1.0f, 0.0f, 0.0f);
    b.position = glm::vec3(1.0f, 0.0f, 0.0f);

    NBodySystem system;
    std::vector<RigidBody> bodies = { a, b };
    system.accumulate_forces(bodies);
    system.integrate(bodies, 0.016f);

    assert(bodies[0].velocity.x > 0.0f);
    assert(bodies[1].velocity.x < 0.0f);

    assert(nearly_equal(bodies[0].force_accum.x, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.y, 0.0f));
    assert(nearly_equal(bodies[0].force_accum.z, 0.0f));

    printf("PASSED\n");
}

void test_apply_impulse_central_no_rotation() {
    printf("Test 11: central impulse changes velocity, not rotation... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.position = glm::vec3(0.0f, 0.0f, 0.0f);
    b.inertia_preset = InertiaPreset::SOLID_SPHERE;
    b.radius = 1.0f;

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);

    glm::vec3 impulse(2.0f, 0.0f, 0.0f);
    glm::vec3 contact_point = b.position;

    system.apply_impulse(b, impulse, contact_point);

    assert(nearly_equal(b.velocity.x, 2.0f));
    assert(nearly_equal(b.velocity.y, 0.0f));
    assert(nearly_equal(b.velocity.z, 0.0f));

    assert(nearly_equal(b.angular_velocity.x, 0.0f));
    assert(nearly_equal(b.angular_velocity.y, 0.0f));
    assert(nearly_equal(b.angular_velocity.z, 0.0f));

    printf("PASSED\n");
}

void test_apply_impulse_offcenter_causes_tumble() {
    printf("Test 12: off-center impulse causes rotation (the tumble check)... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.position = glm::vec3(0.0f, 0.0f, 0.0f);
    b.inertia_preset = InertiaPreset::SOLID_SPHERE;
    b.radius = 1.0f;

    RigidBodySystem system;
    system.recompute_inertia_tensor(b);

    glm::vec3 impulse(1.0f, 0.0f, 0.0f);
    glm::vec3 contact_point(0.0f, 1.0f, 0.0f);

    system.apply_impulse(b, impulse, contact_point);

    assert(nearly_equal(b.velocity.x, 1.0f));

    assert(!nearly_equal(b.angular_velocity.z, 0.0f));
    assert(nearly_equal(b.angular_velocity.x, 0.0f));
    assert(nearly_equal(b.angular_velocity.y, 0.0f));

    printf("PASSED\n");
}

void test_apply_impulse_static_body_unaffected() {
    printf("Test 13: impulse on a static body does nothing... ");

    RigidBody b;
    b.inv_mass = 0.0f;
    b.position = glm::vec3(0.0f, 0.0f, 0.0f);

    RigidBodySystem system;
    system.apply_impulse(b, glm::vec3(5.0f, 5.0f, 5.0f), glm::vec3(1.0f, 1.0f, 1.0f));

    assert(nearly_equal(b.velocity.x, 0.0f));
    assert(nearly_equal(b.velocity.y, 0.0f));
    assert(nearly_equal(b.velocity.z, 0.0f));

    printf("PASSED\n");
}

void test_apply_impulse_wakes_sleeping_body() {
    printf("Test 14: applying an impulse wakes a sleeping body... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.sleeping = true;
    b.sleep_timer = 0.5f;

    RigidBodySystem system;
    system.apply_impulse(b, glm::vec3(1.0f, 0.0f, 0.0f), b.position);

    assert(b.sleeping == false);
    assert(nearly_equal(b.sleep_timer, 0.0f));

    printf("PASSED\n");
}

void test_sleep_after_required_time_below_threshold() {
    printf("Test 15: body sleeps after staying below threshold long enough... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.velocity = glm::vec3(0.01f, 0.0f, 0.0f);
    b.angular_velocity = glm::vec3(0.01f, 0.0f, 0.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

    for (int i = 0; i < 4; ++i) {
        system.update_sleep_state(bodies, 0.1f);
        assert(bodies[0].sleeping == false);
    }
    system.update_sleep_state(bodies, 0.1f);

    assert(bodies[0].sleeping == true);

    assert(nearly_equal(bodies[0].velocity.x, 0.0f));
    assert(nearly_equal(bodies[0].angular_velocity.x, 0.0f));

    printf("PASSED\n");
}

void test_sleep_timer_resets_if_body_speeds_up() {
    printf("Test 16: sleep timer resets if the body moves fast again... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.velocity = glm::vec3(0.01f, 0.0f, 0.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

    system.update_sleep_state(bodies, 0.4f);
    assert(bodies[0].sleeping == false);

    // Body speeds back up before reaching 0.5s
    bodies[0].velocity = glm::vec3(1.0f, 0.0f, 0.0f);
    system.update_sleep_state(bodies, 0.1f);

    assert(bodies[0].sleeping == false);

    bodies[0].velocity = glm::vec3(0.01f, 0.0f, 0.0f);
    system.update_sleep_state(bodies, 0.4f);
    assert(bodies[0].sleeping == false);

    printf("PASSED\n");
}

void test_static_body_never_sleeps_or_wakes() {
    printf("Test 17: static bodies are untouched by sleep logic... ");

    RigidBody b;
    b.inv_mass = 0.0f;
    b.sleeping = false;
    b.velocity = glm::vec3(0.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

    for (int i = 0; i < 10; ++i) {
        system.update_sleep_state(bodies, 0.1f);
    }

    assert(bodies[0].sleeping == false);
    assert(nearly_equal(bodies[0].sleep_timer, 0.0f));

    printf("PASSED\n");
}

void test_gravity_override_not_double_applied_across_systems() {
    printf("Test 18: override gravity is applied exactly once when both systems run together... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.use_gravity_override = true;
    b.gravity_override = glm::vec3(0.0f, -5.0f, 0.0f);

    NBodySystem nbody;
    RigidBodySystem rigid;
    std::vector<RigidBody> bodies = { b };

    nbody.accumulate_forces(bodies);
    rigid.integrate_position(bodies, 1.0f, glm::vec3(0.0f, -9.81f, 0.0f));

    assert(nearly_equal(bodies[0].velocity.y, -5.0f * 0.99f));

    printf("PASSED\n");
}

void test_velocity_damping_reduces_speed_over_time() {
    printf("Test 19: velocity damping bleeds off speed each frame... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.velocity = glm::vec3(10.0f, 0.0f, 0.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };

    system.integrate_position(bodies, 1.0f, glm::vec3(0.0f));
    float speed_after_1 = bodies[0].velocity.x;

    assert(speed_after_1 < 10.0f);
    assert(speed_after_1 > 0.0f);

    system.integrate_position(bodies, 1.0f, glm::vec3(0.0f));
    float speed_after_2 = bodies[0].velocity.x;

    assert(speed_after_2 < speed_after_1);

    printf("PASSED\n");
}

void test_angular_velocity_clamped_to_max() {
    printf("Test 20: angular velocity is clamped to a sane maximum... ");

    RigidBody b;
    b.inv_mass = 1.0f;
    b.inertia_preset = InertiaPreset::SOLID_SPHERE;
    b.radius = 1.0f;

    b.angular_velocity = glm::vec3(1000.0f, 0.0f, 0.0f);

    RigidBodySystem system;
    std::vector<RigidBody> bodies = { b };
    system.integrate_rotation(bodies, 0.016f);

    float speed = glm::length(bodies[0].angular_velocity);
    assert(speed <= 50.0f + 0.01f);

    printf("PASSED\n");
}

int main() {
    printf("Running RigidBodySystem tests...\n\n");

    test_quaternion_stays_normalized();
    test_solid_sphere_inertia_identity_orientation();
    test_inertia_rotates_with_orientation();
    test_no_torque_no_change();
    test_static_bodies_untouched();

    printf("\nRunning NBodySystem tests...\n\n");

    test_nbody_symmetric_attraction();
    test_nbody_gravity_override_bypasses_pairwise();
    test_nbody_static_body_not_attracted_or_attractor();
    test_nbody_sleeping_body_skipped();
    test_nbody_integrate_moves_bodies_toward_each_other();

    printf("\nRunning Phase 3 tests (impulses + sleeping)...\n\n");

    test_apply_impulse_central_no_rotation();
    test_apply_impulse_offcenter_causes_tumble();
    test_apply_impulse_static_body_unaffected();
    test_apply_impulse_wakes_sleeping_body();
    test_sleep_after_required_time_below_threshold();
    test_sleep_timer_resets_if_body_speeds_up();
    test_static_body_never_sleeps_or_wakes();

    printf("\nRunning cross-system regression tests...\n\n");

    test_gravity_override_not_double_applied_across_systems();

    printf("\nRunning Phase 4 tests (stability tuning)...\n\n");

    test_velocity_damping_reduces_speed_over_time();
    test_angular_velocity_clamped_to_max();

    printf("\nALL TESTS PASSED\n");
    return 0;
}