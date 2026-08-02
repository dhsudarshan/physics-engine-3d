#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include "RigidBody.h"
#include "CollisionDetection.h"

class CollisionSolver {
public:
    static void resolveContacts(std::vector<RigidBody>& bodies, const std::vector<Contact>& contacts, float restitution = 0.5f) {
        for (const auto& contact : contacts) {
            if (contact.bodyA < 0 || contact.bodyB < 0) continue;

            RigidBody& a = bodies[contact.bodyA];
            RigidBody& b = bodies[contact.bodyB];

            resolveVelocity(a, b, contact, restitution);

            resolvePosition(a, b, contact);
        }
    }

private:
    static void resolveVelocity(RigidBody& a, RigidBody& b, const Contact& contact, float restitution) {
        glm::vec3 relVelocity = b.velocity - a.velocity;
        float velAlongNormal = glm::dot(relVelocity, contact.normal);

        if (velAlongNormal > 0.0f) {
            return;
        }

        float totalInvMass = a.inv_mass + b.inv_mass;
        if (totalInvMass <= 0.0f) {
            return; 
        }

        float j = -(1.0f + restitution) * velAlongNormal;
        j /= totalInvMass;

        glm::vec3 impulse = j * contact.normal;

        if (a.inv_mass > 0.0f) {
            a.velocity -= impulse * a.inv_mass;
        }
        if (b.inv_mass > 0.0f) {
            b.velocity += impulse * b.inv_mass;
        }
    }

    static void resolvePosition(RigidBody& a, RigidBody& b, const Contact& contact) {
        const float slop = 0.01f;     
        const float percent = 0.8f;   

        float totalInvMass = a.inv_mass + b.inv_mass;
        if (totalInvMass <= 0.0f) {
            return;
        }

        glm::vec3 correction = (std::max(contact.penetration - slop, 0.0f) / totalInvMass) * percent * contact.normal;

        if (a.inv_mass > 0.0f) {
            a.position -= correction * a.inv_mass;
        }
        if (b.inv_mass > 0.0f) {
            b.position += correction * b.inv_mass;
        }
    }
};