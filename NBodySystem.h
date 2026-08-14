#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "RigidBody.h"

class NBodySystem {
public:
    void accumulate_forces(std::vector<RigidBody>& bodies);

    void integrate(std::vector<RigidBody>& bodies, float dt);

    glm::vec3 world_gravity = glm::vec3(0.0f, -9.81f, 0.0f);

    float gravitational_constant = 1.0f;
};