#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>
#include <algorithm>
#include "RigidBody.h"

class AABB {
    public:
        glm::vec3 minPt{ 0.0f };
        glm::vec3 maxPt{ 0.0f };

        AABB() = default;
        AABB(const glm::vec3& minVal, const glm::vec3& maxVal)
            : minPt(minVal), maxPt(maxVal) {}

        static AABB fromSphere(const glm::vec3& center, float radius) {
            glm::vec3 rVec(radius);
            return AABB(center - rVec, center + rVec);
        }

        static AABB fromOrientedBox(const glm::vec3& center, const glm::vec3& halfExtents, const glm::mat3& rotation) {
            glm::vec3 worldExtents(0.0f);

            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    worldExtents[i] += std::abs(rotation[j][i]) * halfExtents[j];
                }
            }

            return AABB(center - worldExtents, center + worldExtents);
        }

    
        static AABB fromPlane(const glm::vec3& normal, float d) {
            const float kLargeExtent = 1e5f;
            glm::vec3 pointOnPlane = normal * d;
            return AABB(pointOnPlane - glm::vec3(kLargeExtent), pointOnPlane + glm::vec3(kLargeExtent));
        }

        static AABB fromRigidBody(const RigidBody& body) {
            if (body.shape == ShapeType::SPHERE) {
                return fromSphere(body.position, body.radius);
            } else if (body.shape == ShapeType::BOX) {
                glm::mat3 rotation = glm::mat3_cast(body.orientation);
                return fromOrientedBox(body.position, body.half_extents, rotation);
            } else {
                return fromPlane(body.plane_normal, body.plane_d);
            }
        }

        bool intersects(const AABB& other) const {
            return (minPt.x <= other.maxPt.x && maxPt.x >= other.minPt.x) &&
                (minPt.y <= other.maxPt.y && maxPt.y >= other.minPt.y) &&
                (minPt.z <= other.maxPt.z && maxPt.z >= other.minPt.z);
        }
};

inline AABB getWorldAABB(const RigidBody& body) {
    return AABB::fromRigidBody(body);
}