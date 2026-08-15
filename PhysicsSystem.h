#pragma once
#include <vector>
#include <algorithm>
#include <glm/glm.hpp>
#include "RigidBody.h"
#include "RigidBodySystem.h"
#include "NBodySystem.h"
#include "SpatialHash.h"
#include "AABB.h"
#include "CollisionDetection.h"
#include "CollisionSolver.h"

class PhysicsSystem {
public:
    SpatialHash spatialHash;
    int solverIterations;
    RigidBodySystem rigidBodySystem;

    PhysicsSystem(float cellSize, int iterations)
        : spatialHash(cellSize), solverIterations(iterations) {}

    void step(std::vector<RigidBody>& bodies, float dt) {
        // Integrate forces & velocities (using standard gravity vector inside RigidBodySystem)
        rigidBodySystem.integrate(bodies, dt);

        spatialHash.clear();
        for (size_t i = 0; i < bodies.size(); ++i) {
            AABB bounds = AABB::fromRigidBody(bodies[i]);
            spatialHash.insert(static_cast<int>(i), bounds);
        }

        auto candidatePairs = spatialHash.getPotentialPairs();

        for (int iter = 0; iter < solverIterations; ++iter) {
            std::vector<Contact> contacts;
            for (const auto& [idA, idB] : candidatePairs) {
                Contact contact;
                if (CollisionDetection::generateContact(idA, bodies[idA], idB, bodies[idB], contact)) {
                    contacts.push_back(contact);
                }
            }

            if (contacts.empty()) break;

            CollisionSolver::resolveContacts(bodies, contacts);
        }

        rigidBodySystem.update_sleep_state(bodies, dt);
    }
};