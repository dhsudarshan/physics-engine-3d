#pragma once
#include <vector>
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include "RigidBody.h"
#include "RigidBodySystem.h"
#include "NBodySystem.h"
#include "SpatialHash.h"
#include "AABB.h"
#include "CollisionDetection.h"

class PhysicsSystem {
public:
    SpatialHash spatialHash;
    int solverIterations;
    RigidBodySystem rigidBodySystem;
    NBodySystem nBodySystem;

    bool useNBodyGravity;

    PhysicsSystem(float cellSize, int iterations, bool nBodyGravity = false)
        : spatialHash(cellSize), solverIterations(iterations), useNBodyGravity(nBodyGravity) {}

    void step(std::vector<RigidBody>& bodies, float dt) {
        if (useNBodyGravity) {
            nBodySystem.accumulate_forces(bodies);
            nBodySystem.integrate(bodies, dt);
            rigidBodySystem.integrate_rotation(bodies, dt);
        } else {
            rigidBodySystem.integrate(bodies, dt);
        }

        spatialHash.clear();
        for (size_t i = 0; i < bodies.size(); ++i) {
            if (bodies[i].shape == ShapeType::PLANE) continue;
            AABB bounds = AABB::fromRigidBody(bodies[i]);
            spatialHash.insert(static_cast<int>(i), bounds);
        }

        auto candidatePairs = spatialHash.getPotentialPairs();

        std::vector<bool> hasContactThisFrame(bodies.size(), false);

        for (int iter = 0; iter < solverIterations; ++iter) {
            std::vector<Contact> contacts;
            
            for (const auto& [idA, idB] : candidatePairs) {
                Contact contact;
                if (CollisionDetection::generateContact(idA, bodies[idA], idB, bodies[idB], contact)) {
                    contacts.push_back(contact);
                }
            }

            for (size_t i = 0; i < bodies.size(); ++i) {
                if (bodies[i].shape == ShapeType::PLANE) continue;
                for (size_t j = 0; j < bodies.size(); ++j) {
                    if (i == j) continue;
                    if (bodies[j].shape == ShapeType::PLANE) {
                        Contact contact;
                        if (CollisionDetection::generateContact(static_cast<int>(i), bodies[i], static_cast<int>(j), bodies[j], contact)) {
                            bool exists = false;
                            for (const auto& c : contacts) {
                                if ((c.bodyA == (int)i && c.bodyB == (int)j) || (c.bodyA == (int)j && c.bodyB == (int)i)) {
                                    exists = true;
                                    break;
                                }
                            }
                            if (!exists) contacts.push_back(contact);
                        }
                    }
                }
            }

            for (const auto& contact : contacts) {
                hasContactThisFrame[contact.bodyA] = true;
                hasContactThisFrame[contact.bodyB] = true;
            }

            if (contacts.empty()) continue;

            for (const auto& contact : contacts) {
                RigidBody& a = bodies[contact.bodyA];
                RigidBody& b = bodies[contact.bodyB];

                glm::vec3 rA = contact.point - a.position;
                glm::vec3 rB = contact.point - b.position;

                glm::vec3 velAtA = a.velocity + glm::cross(a.angular_velocity, rA);
                glm::vec3 velAtB = b.velocity + glm::cross(b.angular_velocity, rB);
                glm::vec3 relVel = velAtB - velAtA;
                float velAlongNormal = glm::dot(relVel, contact.normal);

                if (velAlongNormal < 0.0f) {
                    float e = std::min(a.restitution, b.restitution);

                    glm::vec3 raCrossN = glm::cross(rA, contact.normal);
                    glm::vec3 rbCrossN = glm::cross(rB, contact.normal);
                    float angularTermA = glm::dot(contact.normal, glm::cross(a.inv_inertia_world * raCrossN, rA));
                    float angularTermB = glm::dot(contact.normal, glm::cross(b.inv_inertia_world * rbCrossN, rB));

                    float invMassSum = a.inv_mass + b.inv_mass + angularTermA + angularTermB;
                    if (invMassSum <= 0.0f) continue;

                    float impulseScalar = -(1.0f + e) * velAlongNormal / invMassSum;
                    glm::vec3 impulse = contact.normal * impulseScalar;

                    if (a.inv_mass > 0.0f) {
                        a.velocity -= impulse * a.inv_mass;
                        a.angular_velocity -= a.inv_inertia_world * glm::cross(rA, impulse);
                        a.sleeping = false;
                        a.sleep_timer = 0.0f;
                    }
                    if (b.inv_mass > 0.0f) {
                        b.velocity += impulse * b.inv_mass;
                        b.angular_velocity += b.inv_inertia_world * glm::cross(rB, impulse);
                        b.sleeping = false;
                        b.sleep_timer = 0.0f;
                    }

                    glm::vec3 velAtA2 = a.velocity + glm::cross(a.angular_velocity, rA);
                    glm::vec3 velAtB2 = b.velocity + glm::cross(b.angular_velocity, rB);
                    glm::vec3 relVel2 = velAtB2 - velAtA2;
                    glm::vec3 tangent = relVel2 - contact.normal * glm::dot(relVel2, contact.normal);
                    float tangentLenSq = glm::dot(tangent, tangent);

                    if (tangentLenSq > 1e-8f) {
                        tangent /= std::sqrt(tangentLenSq);

                        glm::vec3 raCrossT = glm::cross(rA, tangent);
                        glm::vec3 rbCrossT = glm::cross(rB, tangent);
                        float angularTermAT = glm::dot(tangent, glm::cross(a.inv_inertia_world * raCrossT, rA));
                        float angularTermBT = glm::dot(tangent, glm::cross(b.inv_inertia_world * rbCrossT, rB));
                        float invMassSumT = a.inv_mass + b.inv_mass + angularTermAT + angularTermBT;

                        if (invMassSumT > 0.0f) {
                            float jt = -glm::dot(relVel2, tangent) / invMassSumT;

                            float mu = std::sqrt(a.friction * b.friction);
                            float maxFriction = mu * impulseScalar;
                            jt = std::clamp(jt, -maxFriction, maxFriction);

                            glm::vec3 frictionImpulse = tangent * jt;
                            if (a.inv_mass > 0.0f) {
                                a.velocity -= frictionImpulse * a.inv_mass;
                                a.angular_velocity -= a.inv_inertia_world * glm::cross(rA, frictionImpulse);
                            }
                            if (b.inv_mass > 0.0f) {
                                b.velocity += frictionImpulse * b.inv_mass;
                                b.angular_velocity += b.inv_inertia_world * glm::cross(rB, frictionImpulse);
                            }
                        }
                    }

                    glm::vec3 relAngVel = b.angular_velocity - a.angular_velocity;
                    float spinRate = glm::dot(relAngVel, contact.normal);

                    if (std::abs(spinRate) > 1e-5f) {
                        float angInvA = glm::dot(contact.normal, a.inv_inertia_world * contact.normal);
                        float angInvB = glm::dot(contact.normal, b.inv_inertia_world * contact.normal);
                        float totalAngInv = angInvA + angInvB;

                        if (totalAngInv > 0.0f) {
                            float mu = std::sqrt(a.friction * b.friction);
                            float desiredImpulse = -spinRate / totalAngInv;
                            float maxSpinImpulse = mu * impulseScalar;
                            float spinImpulse = std::clamp(desiredImpulse, -maxSpinImpulse, maxSpinImpulse);
                            glm::vec3 angularImpulse = contact.normal * spinImpulse;

                            if (a.inv_mass > 0.0f) {
                                a.angular_velocity -= a.inv_inertia_world * angularImpulse;
                            }
                            if (b.inv_mass > 0.0f) {
                                b.angular_velocity += b.inv_inertia_world * angularImpulse;
                            }
                        }
                    }
                }
            }

            correctPenetration(bodies, contacts);
        }

        for (size_t i = 0; i < bodies.size(); ++i) {
            RigidBody& body = bodies[i];
            if (body.sleeping && body.inv_mass > 0.0f && !hasContactThisFrame[i]) {
                body.sleeping = false;
                body.sleep_timer = 0.0f;
            }
        }

        rigidBodySystem.update_sleep_state(bodies, dt);
    }

private:
    static void correctPenetration(std::vector<RigidBody>& bodies, const std::vector<Contact>& contacts) {
        const float slop = 0.01f;
        const float percent = 0.2f;

        for (const auto& contact : contacts) {
            RigidBody& a = bodies[contact.bodyA];
            RigidBody& b = bodies[contact.bodyB];

            float totalInvMass = a.inv_mass + b.inv_mass;
            if (totalInvMass <= 0.0f) continue;

            float correctionMag = std::max(contact.penetration - slop, 0.0f) / totalInvMass * percent;
            if (correctionMag <= 0.0f) continue;

            glm::vec3 correction = correctionMag * contact.normal;

            bool aPushedByActiveBody = (b.inv_mass > 0.0f && !b.sleeping);
            bool bPushedByActiveBody = (a.inv_mass > 0.0f && !a.sleeping);

            if (a.inv_mass > 0.0f) {
                if (a.sleeping && aPushedByActiveBody) {
                    a.sleeping = false;
                    a.sleep_timer = 0.0f;
                }
                a.position -= correction * a.inv_mass;
            }
            if (b.inv_mass > 0.0f) {
                if (b.sleeping && bPushedByActiveBody) {
                    b.sleeping = false;
                    b.sleep_timer = 0.0f;
                }
                b.position += correction * b.inv_mass;
            }
        }
    }
};