#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "RigidBody.h"

//struct like class
class RigidBodySystem {
public:
    void integrate(std::vector<RigidBody>& bodies, float dt,
                   const glm::vec3& global_gravity = glm::vec3(0.0f, -9.81f, 0.0f));

    void integrate_position(std::vector<RigidBody>& bodies, float dt,
                             const glm::vec3& global_gravity = glm::vec3(0.0f, -9.81f, 0.0f));
    void integrate_rotation(std::vector<RigidBody>& bodies, float dt);

    void apply_impulse(RigidBody& body, const glm::vec3& impulse, const glm::vec3& contact_point);

    void update_sleep_state(std::vector<RigidBody>& bodies, float dt);
    void recompute_inertia_tensor(RigidBody& body);
};