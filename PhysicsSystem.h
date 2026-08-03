#pragma once
#include <vector>
#include "RigidBody.h"
#include "AABB.h"
#include "SpatialHash.h"
#include "CollisionDetection.h"
#include "CollisionSolver.h"

class PhysicsSystem {
private:
    SpatialHash spatialHash;
    float restitution;
    int solverIterations;

public:
    explicit PhysicsSystem(float cellSize = 2.0f, float defaultRestitution = 0.5f, int iterations = 8)
        : spatialHash(cellSize), restitution(defaultRestitution), solverIterations(iterations) {}

    void step(std::vector<RigidBody>& bodies, float dt) {
        const glm::vec3 gravity(0.0f, -9.81f, 0.0f);
        
        for (auto& body : bodies) {
            if (body.inv_mass > 0.0f) {
                body.velocity += gravity * dt;
                body.position += body.velocity * dt;
            }
        }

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

            CollisionSolver::resolveContacts(bodies, contacts, restitution);
        }
    }
};