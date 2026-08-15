#include "RigidBodySystem.h"

void RigidBodySystem::integrate(std::vector<RigidBody>& bodies, float dt, const glm::vec3& global_gravity) {
    integrate_position(bodies, dt, global_gravity);
    integrate_rotation(bodies, dt);
}

void RigidBodySystem::integrate_position(std::vector<RigidBody>& bodies, float dt, const glm::vec3& global_gravity) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];

        // Skip static (infinite mass) or sleeping bodies
        if (body.inv_mass == 0.0f || body.sleeping) {
            continue;
        }

        // Apply global gravity or the body's specific override
        glm::vec3 gravity = body.use_gravity_override ? body.gravity_override : global_gravity;

        // 1. Accumulate linear acceleration (a = F/m + g)
        glm::vec3 acceleration = (body.force_accum * body.inv_mass) + gravity;

        // 2. Semi-Implicit Euler Integration
        body.velocity += acceleration * dt;
        body.position += body.velocity * dt;

        // 3. Clear force accumulator for the next frame
        body.force_accum = glm::vec3(0.0f);
    }
}

void RigidBodySystem::integrate_rotation(std::vector<RigidBody>& bodies, float dt) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];
        if (body.inv_mass == 0.0f || body.sleeping) continue;

        recompute_inertia_tensor(body);

        // Angular acceleration: alpha = I^-1 * torque
        glm::vec3 angular_accel = body.inv_inertia_world * body.torque_accum;
        body.angular_velocity += angular_accel * dt;

        // Integrate orientation using the angular_velocity-as-pure-quaternion trick
        glm::quat omega_quat(0.0f, body.angular_velocity.x, body.angular_velocity.y, body.angular_velocity.z);
        glm::quat delta = omega_quat * body.orientation;

        body.orientation += 0.5f * dt * delta;
        body.orientation = glm::normalize(body.orientation);

        body.torque_accum = glm::vec3(0.0f);
    }
}

// Sleep thresholds -- spec Section 5.2, exact constants.
namespace {
    const float SLEEP_VEL_THRESHOLD = 0.05f;   // m/s
    const float SLEEP_OMEGA_THRESHOLD = 0.05f; // rad/s
    const float SLEEP_TIME_REQUIRED = 0.5f;    // seconds
}

void RigidBodySystem::apply_impulse(RigidBody& body, const glm::vec3& impulse, const glm::vec3& contact_point) {
    // Static bodies have infinite mass -- an impulse can never move them.
    if (body.inv_mass == 0.0f) return;

    // A hit should wake a sleeping body -- spec Section 5.2: "Woken by
    // collision, impulse, or inspector."
    body.sleeping = false;
    body.sleep_timer = 0.0f;

    // Linear part: dv = impulse * inv_mass (impulse = change in momentum,
    // so dividing by mass gives change in velocity)
    body.velocity += impulse * body.inv_mass;

    // Angular part: an impulse applied away from the center of mass also
    // imparts torque. r is the vector FROM the body's center TO the contact
    // point; r x impulse gives the resulting angular impulse (torque applied
    // instantaneously), and multiplying by inv_inertia_world converts that
    // into a change in angular velocity -- same I^-1 * torque relationship
    // as integrate_rotation(), just applied as one instantaneous kick
    // instead of integrated over dt.
    glm::vec3 r = contact_point - body.position;
    body.angular_velocity += body.inv_inertia_world * glm::cross(r, impulse);
}

void RigidBodySystem::update_sleep_state(std::vector<RigidBody>& bodies, float dt) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        auto& body = bodies[i];

        // Static bodies don't sleep/wake -- the concept doesn't apply to them.
        if (body.inv_mass == 0.0f) continue;

        float speed = glm::length(body.velocity);
        float omega = glm::length(body.angular_velocity);

        if (speed < SLEEP_VEL_THRESHOLD && omega < SLEEP_OMEGA_THRESHOLD) {
            body.sleep_timer += dt;
            if (body.sleep_timer >= SLEEP_TIME_REQUIRED) {
                body.sleeping = true;
                // Zero out residual velocity so a sleeping body doesn't
                // slowly creep from tiny leftover values while "at rest."
                body.velocity = glm::vec3(0.0f);
                body.angular_velocity = glm::vec3(0.0f);
            }
        } else {
            // Moving too fast to qualify -- reset the timer. This must be
            // a CONSECUTIVE 0.5s below threshold, not a cumulative total.
            body.sleep_timer = 0.0f;
        }
    }
}

void RigidBodySystem::recompute_inertia_tensor(RigidBody& body) {
    if (body.inv_mass == 0.0f) {
        body.inv_inertia_world = glm::mat3(0.0f); // static bodies never rotate from torque
        return;
    }

    float mass = 1.0f / body.inv_mass;
    glm::vec3 inv_I_local; // diagonal of the inverse local inertia tensor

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