#pragma once
#include <vector>
#include <glm/glm.hpp>
#include "RigidBody.h"

class NBodySystem {
public:
    void accumulate_forces(std::vector<RigidBody>& bodies);

    void integrate(std::vector<RigidBody>& bodies, float dt);
    
    float gravitational_constant = 40.0f; //very large for demo purpose
};