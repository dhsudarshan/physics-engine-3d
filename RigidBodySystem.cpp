#include "RigidBodySystem.h"

void RigidBodySystem::integrate(std::vector<RigidBody>& bodies, float dt, const glm::vec3& global_gravity) {
    integrate_position(bodies, dt, global_gravity);
    integrate_rotation(bodies, dt);
}

namespace {
    const float LINEAR_DAMPING = 0.99f;
    const float MAX_ANGULAR_SPEED = 50.0f;
}

void RigidBodySystem::integrate_position(std::vector<RigidBody>& bodies, float dt, const glm::vec3& global_gravity) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];
        //skips static or sleeping bodies
        if (body.inv_mass == 0.0f || body.sleeping) {
            continue;
        }

        glm::vec3 gravity = body.use_gravity_override ? body.gravity_override : global_gravity;

        glm::vec3 acceleration = (body.force_accum * body.inv_mass) + gravity;

        //update linear velocity and position
        body.velocity += acceleration * dt;

        body.velocity *= std::pow(LINEAR_DAMPING, dt * 60.0f);

        body.position += body.velocity * dt;

        //reset force accumulator for the next frame
        body.force_accum = glm::vec3(0.0f);
    }
}

void RigidBodySystem::integrate_rotation(std::vector<RigidBody>& bodies, float dt) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];
        if (body.inv_mass == 0.0f || body.sleeping) continue;

        //update inertia tensor in world space based on the current orientation
        recompute_inertia_tensor(body);

        glm::vec3 angular_accel = body.inv_inertia_world * body.torque_accum;
        body.angular_velocity += angular_accel * dt;

        float angular_speed = glm::length(body.angular_velocity);
        //limit the angular speed to prevent numerical instability
        if (angular_speed > MAX_ANGULAR_SPEED) {
            body.angular_velocity = (body.angular_velocity / angular_speed) * MAX_ANGULAR_SPEED;
        }

        glm::quat omega_quat(0.0f, body.angular_velocity.x, body.angular_velocity.y, body.angular_velocity.z);
        glm::quat delta = omega_quat * body.orientation;

        body.orientation += 0.5f * dt * delta;
        body.orientation = glm::normalize(body.orientation);

        body.torque_accum = glm::vec3(0.0f);
    }
}

namespace {
    const float SLEEP_VEL_THRESHOLD = 0.05f; 
    const float SLEEP_OMEGA_THRESHOLD = 0.05f; 
    const float SLEEP_TIME_REQUIRED = 0.5f;    
}

void RigidBodySystem::apply_impulse(RigidBody& body, const glm::vec3& impulse, const glm::vec3& contact_point) {
    if (body.inv_mass == 0.0f) return;

    body.sleeping = false;
    body.sleep_timer = 0.0f;

    body.velocity += impulse * body.inv_mass;

    glm::vec3 r = contact_point - body.position;
    body.angular_velocity += body.inv_inertia_world * glm::cross(r, impulse);
}

void RigidBodySystem::update_sleep_state(std::vector<RigidBody>& bodies, float dt) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];

        if (body.inv_mass == 0.0f) continue;

        float speed = glm::length(body.velocity);
        float omega = glm::length(body.angular_velocity);

        //body sleeping condition check
        if (speed < SLEEP_VEL_THRESHOLD && omega < SLEEP_OMEGA_THRESHOLD) {
            body.sleep_timer += dt;
            if (body.sleep_timer >= SLEEP_TIME_REQUIRED) {
                body.sleeping = true;
                body.velocity = glm::vec3(0.0f);
                body.angular_velocity = glm::vec3(0.0f);
            }
        } else {
            body.sleep_timer = 0.0f;
        }
    }
}

void RigidBodySystem::recompute_inertia_tensor(RigidBody& body) {
    if (body.inv_mass == 0.0f) {
        body.inv_inertia_world = glm::mat3(0.0f); 
        return;
    }

    float mass = 1.0f / body.inv_mass;
    glm::vec3 inv_I_local; 

    //computer the local inertia tensor of shape and current orientation
    switch (body.inertia_preset) {
        case InertiaPreset::SOLID_SPHERE: {
            float i = (2.0f / 5.0f) * mass * body.radius * body.radius;
            inv_I_local = glm::vec3(1.0f / i);
            break;
        }
        case InertiaPreset::HOLLOW_SPHERE: {
            float i = (2.0f / 3.0f) * mass * body.radius * body.radius;
            inv_I_local = glm::vec3(1.0f / i);
            break;
        }
        case InertiaPreset::SOLID_BOX: {
            float w = body.half_extents.x * 2.0f, h = body.half_extents.y * 2.0f, d = body.half_extents.z * 2.0f;
            float ix = (1.0f / 12.0f) * mass * (h * h + d * d);
            float iy = (1.0f / 12.0f) * mass * (w * w + d * d);
            float iz = (1.0f / 12.0f) * mass * (w * w + h * h);
            inv_I_local = glm::vec3(1.0f / ix, 1.0f / iy, 1.0f / iz);
            break;
        }
        case InertiaPreset::HOLLOW_BOX: {
            float w = body.half_extents.x * 2.0f, h = body.half_extents.y * 2.0f, d = body.half_extents.z * 2.0f;
            float ix = (1.0f / 6.0f) * mass * (h * h + d * d);
            float iy = (1.0f / 6.0f) * mass * (w * w + d * d);
            float iz = (1.0f / 6.0f) * mass * (w * w + h * h);
            inv_I_local = glm::vec3(1.0f / ix, 1.0f / iy, 1.0f / iz);
            break;
        }
    }

    glm::mat3 inv_I_local_mat = glm::mat3(
        inv_I_local.x, 0.0f, 0.0f,
        0.0f, inv_I_local.y, 0.0f,
        0.0f, 0.0f, inv_I_local.z
    );

    glm::mat3 R = glm::mat3_cast(body.orientation);
    body.inv_inertia_world = R * inv_I_local_mat * glm::transpose(R);
}