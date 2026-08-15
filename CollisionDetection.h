#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <vector>
#include <algorithm>
#include <cmath>
#include <limits>
#include "RigidBody.h"

class Contact {
public:
    int bodyA{ -1 };
    int bodyB{ -1 };
    glm::vec3 normal{ 0.0f, 1.0f, 0.0f };
    float penetration{ 0.0f };
    glm::vec3 point{ 0.0f };

    Contact() = default;
    Contact(int a, int b, const glm::vec3& norm, float pen, const glm::vec3& pt)
        : bodyA(a), bodyB(b), normal(norm), penetration(pen), point(pt) {}
};

class CollisionDetection {
public:
    static bool testSphereSphere(int indexA, const RigidBody& a, int indexB, const RigidBody& b, Contact& outContact) {
        glm::vec3 delta = b.position - a.position;
        float distSq = glm::dot(delta, delta);
        float radiusSum = a.radius + b.radius;

        if (distSq >= radiusSum * radiusSum || distSq < 1e-8f) {
            return false;
        }

        float dist = std::sqrt(distSq);
        outContact.bodyA = indexA;
        outContact.bodyB = indexB;
        outContact.normal = delta / dist;
        outContact.penetration = radiusSum - dist;
        outContact.point = a.position + outContact.normal * (a.radius - outContact.penetration * 0.5f);

        return true;
    }

    static bool testSphereBox(int sphereIdx, const RigidBody& sphere, int boxIdx, const RigidBody& box, Contact& outContact) {
        glm::mat3 boxRot = glm::mat3_cast(box.orientation);
        glm::vec3 localSpherePos = glm::transpose(boxRot) * (sphere.position - box.position);

        glm::vec3 closestLocal = glm::clamp(localSpherePos, -box.half_extents, box.half_extents);
        glm::vec3 deltaLocal = localSpherePos - closestLocal;
        float distSq = glm::dot(deltaLocal, deltaLocal);

        if (distSq >= sphere.radius * sphere.radius) {
            return false;
        }

        float dist = std::sqrt(distSq);
        outContact.bodyA = sphereIdx;
        outContact.bodyB = boxIdx;

        if (dist < 1e-6f) {
            glm::vec3 faceDist = box.half_extents - glm::abs(localSpherePos);
            if (faceDist.x < faceDist.y && faceDist.x < faceDist.z) {
                outContact.normal = boxRot * glm::vec3(localSpherePos.x > 0 ? -1.0f : 1.0f, 0.0f, 0.0f);
                outContact.penetration = sphere.radius + faceDist.x;
            } else if (faceDist.y < faceDist.z) {
                outContact.normal = boxRot * glm::vec3(0.0f, localSpherePos.y > 0 ? -1.0f : 1.0f, 0.0f);
                outContact.penetration = sphere.radius + faceDist.y;
            } else {
                outContact.normal = boxRot * glm::vec3(0.0f, 0.0f, localSpherePos.z > 0 ? -1.0f : 1.0f);
                outContact.penetration = sphere.radius + faceDist.z;
            }
        } else {
            outContact.normal = boxRot * (-deltaLocal / dist);
            outContact.penetration = sphere.radius - dist;
        }

        outContact.point = sphere.position + outContact.normal * sphere.radius;
        return true;
    }

    static bool testBoxBox(int indexA, const RigidBody& a, int indexB, const RigidBody& b, Contact& outContact) {
        glm::mat3 rotA = glm::mat3_cast(a.orientation);
        glm::mat3 rotB = glm::mat3_cast(b.orientation);

        glm::vec3 axesA[3] = { rotA[0], rotA[1], rotA[2] };
        glm::vec3 axesB[3] = { rotB[0], rotB[1], rotB[2] };

        glm::vec3 t = b.position - a.position;

        float minOverlap = std::numeric_limits<float>::max();
        glm::vec3 bestAxis(0.0f);

        auto testAxis = [&](const glm::vec3& axis) {
            if (glm::length(axis) < 1e-4f) return true;
            glm::vec3 normAxis = glm::normalize(axis);

            float rA = a.half_extents.x * std::abs(glm::dot(axesA[0], normAxis)) +
                       a.half_extents.y * std::abs(glm::dot(axesA[1], normAxis)) +
                       a.half_extents.z * std::abs(glm::dot(axesA[2], normAxis));

            float rB = b.half_extents.x * std::abs(glm::dot(axesB[0], normAxis)) +
                       b.half_extents.y * std::abs(glm::dot(axesB[1], normAxis)) +
                       b.half_extents.z * std::abs(glm::dot(axesB[2], normAxis));

            float distance = std::abs(glm::dot(t, normAxis));

            float overlap = (rA + rB) - distance;
            if (overlap < 0.0f) {
                return false;
            }

            if (overlap < minOverlap) {
                minOverlap = overlap;
                bestAxis = glm::dot(t, normAxis) < 0.0f ? -normAxis : normAxis;
            }
            return true;
        };

        for (int i = 0; i < 3; ++i) if (!testAxis(axesA[i])) return false;
        for (int i = 0; i < 3; ++i) if (!testAxis(axesB[i])) return false;

        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                if (!testAxis(glm::cross(axesA[i], axesB[j]))) return false;
            }
        }

        outContact.bodyA = indexA;
        outContact.bodyB = indexB;
        outContact.normal = bestAxis;
        outContact.penetration = minOverlap;
        outContact.point = a.position + outContact.normal * (a.half_extents.z);

        return true;
    }

    static bool generateContact(int indexA, const RigidBody& a, int indexB, const RigidBody& b, Contact& outContact) {
        if (a.shape == ShapeType::SPHERE && b.shape == ShapeType::SPHERE) {
            return testSphereSphere(indexA, a, indexB, b, outContact);
        }
        if (a.shape == ShapeType::SPHERE && b.shape == ShapeType::BOX) {
            return testSphereBox(indexA, a, indexB, b, outContact);
        }
        if (a.shape == ShapeType::BOX && b.shape == ShapeType::SPHERE) {
            bool hit = testSphereBox(indexB, b, indexA, a, outContact);
            if (hit) {
                outContact.bodyA = indexA;
                outContact.bodyB = indexB;
                outContact.normal = -outContact.normal;
            }
            return hit;
        }
        if (a.shape == ShapeType::BOX && b.shape == ShapeType::BOX) {
            return testBoxBox(indexA, a, indexB, b, outContact);
        }
        return false;
    }
};