#include "RigidBodySystem.h"

void RigidBodySystem::integrate(std::vector<RigidBody>& bodies, float dt, const glm::vec3& global_gravity) {
    // #pragma omp parallel for
    for (size_t i = 0; i < bodies.size(); ++i) {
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

        // 3. Clear force accumulators for the next frame
        body.force_accum = glm::vec3(0.0f);
    }
}

// Stubs for future implementation
void RigidBodySystem::integrate_position(std::vector<RigidBody>& bodies, float dt) {}
void RigidBodySystem::integrate_rotation(std::vector<RigidBody>& bodies, float dt) {}
void RigidBodySystem::apply_impulse(RigidBody& body, const glm::vec3& impulse, const glm::vec3& contact_point) {}
void RigidBodySystem::update_sleep_state(std::vector<RigidBody>& bodies, float dt) {}
void RigidBodySystem::recompute_inertia_tensor(RigidBody& body) {}