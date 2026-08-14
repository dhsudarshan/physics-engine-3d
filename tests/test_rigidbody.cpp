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
    b.inv_mass = 1.0f; 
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
    printf("Test 7: gravity_override bypasses pairwise attraction... ");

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
    assert(nearly_equal(bodies[0].force_accum.y, -5.0f));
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

    printf("\nALL TESTS PASSED\n");
    return 0;
}