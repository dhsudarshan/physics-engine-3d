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

        glm::vec3 localNormal;
        float penetration;

        if (distSq > 1e-8f) {
            if (distSq >= sphere.radius * sphere.radius) {
                return false;
            }
            float dist = std::sqrt(distSq);
            localNormal = -deltaLocal / dist;
            penetration = sphere.radius - dist;
        } else {
            float bestFacePen = std::numeric_limits<float>::max();
            int bestAxis = 0;
            float exitSign = 1.0f;
            for (int i = 0; i < 3; ++i) {
                float penPos = box.half_extents[i] - localSpherePos[i];
                float penNeg = box.half_extents[i] + localSpherePos[i];
                if (penPos < bestFacePen) { bestFacePen = penPos; bestAxis = i; exitSign = 1.0f; }
                if (penNeg < bestFacePen) { bestFacePen = penNeg; bestAxis = i; exitSign = -1.0f; }
            }
            localNormal = glm::vec3(0.0f);
            localNormal[bestAxis] = -exitSign; 
            penetration = bestFacePen + sphere.radius;
        }

        outContact.bodyA = sphereIdx;
        outContact.bodyB = boxIdx;
        outContact.normal = boxRot * localNormal;
        outContact.penetration = penetration;
        outContact.point = sphere.position + outContact.normal * sphere.radius;
        return true;
    }

    static bool testSpherePlane(int sphereIdx, const RigidBody& sphere, int planeIdx, const RigidBody& plane, Contact& outContact) {
        float distance = glm::dot(sphere.position, plane.plane_normal) - plane.plane_d;
        if (distance > sphere.radius) {
            return false;
        }

        outContact.bodyA = sphereIdx;
        outContact.bodyB = planeIdx;
        outContact.normal = -plane.plane_normal; 
        outContact.penetration = sphere.radius - distance;
        outContact.point = sphere.position - plane.plane_normal * distance;
        return true;
    }

    static bool testBoxPlane(int boxIdx, const RigidBody& box, int planeIdx, const RigidBody& plane, Contact& outContact) {
        glm::mat3 rot = glm::mat3_cast(box.orientation);
        glm::vec3 axes[3] = { rot[0], rot[1], rot[2] };

        float r = box.half_extents.x * std::abs(glm::dot(axes[0], plane.plane_normal)) +
                  box.half_extents.y * std::abs(glm::dot(axes[1], plane.plane_normal)) +
                  box.half_extents.z * std::abs(glm::dot(axes[2], plane.plane_normal));

        float centerDist = glm::dot(box.position, plane.plane_normal) - plane.plane_d;

        if (centerDist > r) {
            return false;
        }

        outContact.bodyA = boxIdx;
        outContact.bodyB = planeIdx;
        outContact.normal = -plane.plane_normal; 
        outContact.penetration = r - centerDist;
        outContact.point = box.position - plane.plane_normal * centerDist;
        return true;
    }

    static bool testBoxBox(int indexA, const RigidBody& a, int indexB, const RigidBody& b, Contact& outContact) {
        glm::mat3 Ra = glm::mat3_cast(a.orientation);
        glm::mat3 Rb = glm::mat3_cast(b.orientation);

        glm::vec3 aAxes[3] = { Ra[0], Ra[1], Ra[2] };
        glm::vec3 bAxes[3] = { Rb[0], Rb[1], Rb[2] };

        glm::vec3 centerDelta = b.position - a.position;

        float bestOverlap = std::numeric_limits<float>::max();
        glm::vec3 bestAxis(0.0f);
        bool foundAxis = false;

        auto testAxis = [&](glm::vec3 axis) -> bool {
            float lenSq = glm::dot(axis, axis);
            if (lenSq < 1e-8f) {
                return true;
            }
            axis /= std::sqrt(lenSq);

            float rA = a.half_extents.x * std::abs(glm::dot(aAxes[0], axis)) +
                       a.half_extents.y * std::abs(glm::dot(aAxes[1], axis)) +
                       a.half_extents.z * std::abs(glm::dot(aAxes[2], axis));
            float rB = b.half_extents.x * std::abs(glm::dot(bAxes[0], axis)) +
                       b.half_extents.y * std::abs(glm::dot(bAxes[1], axis)) +
                       b.half_extents.z * std::abs(glm::dot(bAxes[2], axis));

            float dist = std::abs(glm::dot(centerDelta, axis));
            float overlap = (rA + rB) - dist;

            if (overlap < 0.0f) {
                return false; 
            }

            if (overlap < bestOverlap) {
                bestOverlap = overlap;
                bestAxis = axis;
                foundAxis = true;
            }
            return true;
        };

        for (int i = 0; i < 3; ++i) {
            if (!testAxis(aAxes[i])) return false;
        }
        for (int i = 0; i < 3; ++i) {
            if (!testAxis(bAxes[i])) return false;
        }
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                if (!testAxis(glm::cross(aAxes[i], bAxes[j]))) return false;
            }
        }

        if (!foundAxis) {
            return false; 
        }

        if (glm::dot(bestAxis, centerDelta) < 0.0f) {
            bestAxis = -bestAxis;
        }

        float rAOnAxis = a.half_extents.x * std::abs(glm::dot(aAxes[0], bestAxis)) +
                         a.half_extents.y * std::abs(glm::dot(aAxes[1], bestAxis)) +
                         a.half_extents.z * std::abs(glm::dot(aAxes[2], bestAxis));

        outContact.bodyA = indexA;
        outContact.bodyB = indexB;
        outContact.normal = bestAxis;
        outContact.penetration = bestOverlap;
        outContact.point = a.position + bestAxis * (rAOnAxis - bestOverlap * 0.5f);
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
        if (a.shape == ShapeType::SPHERE && b.shape == ShapeType::PLANE) {
            return testSpherePlane(indexA, a, indexB, b, outContact);
        }
        if (a.shape == ShapeType::PLANE && b.shape == ShapeType::SPHERE) {
            bool hit = testSpherePlane(indexB, b, indexA, a, outContact);
            if (hit) {
                outContact.bodyA = indexA;
                outContact.bodyB = indexB;
                outContact.normal = -outContact.normal;
            }
            return hit;
        }
        if (a.shape == ShapeType::BOX && b.shape == ShapeType::PLANE) {
            return testBoxPlane(indexA, a, indexB, b, outContact);
        }
        if (a.shape == ShapeType::PLANE && b.shape == ShapeType::BOX) {
            bool hit = testBoxPlane(indexB, b, indexA, a, outContact);
            if (hit) {
                outContact.bodyA = indexA;
                outContact.bodyB = indexB;
                outContact.normal = -outContact.normal;
            }
            return hit;
        }
        return false;
    }
};