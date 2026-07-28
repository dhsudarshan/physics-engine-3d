#pragma once //tells compiler to parse header file only once per compilation
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <cmath>
#include <algorithm>
#include "RigidBody.h"

struct AABB {
    glm::vec3 minPt{ 0.0f };
    glm::vec3 maxPt{ 0.0f };

    AABB() = default;
    AABB(const glm::vec3& minVal, const glm::vec3& maxVal)
        : minPt(minVal), maxPt(maxVal) {}

    //expanding bounds in all directions ensures fast broadphase coverage without exact mesh math
    static AABB fromSphere(const glm::vec3& center, float radius) {
        glm::vec3 rVec(radius);
        return AABB(center - rVec, center + rVec);
    }

    //projecting rotated extents via absolute transformation matrix gives the tightest axis-aligned enclosure in constant time
    static AABB fromOrientedBox(const glm::vec3& center, const glm::vec3& halfExtents, const glm::mat3& rotation) {
        glm::vec3 worldExtents(0.0f);

        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                worldExtents[i] += std::abs(rotation[i][j]) * halfExtents[j];
            }
        }

        return AABB(center - worldExtents, center + worldExtents);
    }

    //separating axis theorem on orthogonal axes lets us reject non-colliding pairs in 6 scalar checks
    bool intersects(const AABB& other) const {
        return (minPt.x <= other.maxPt.x && maxPt.x >= other.minPt.x) &&
               (minPt.y <= other.maxPt.y && maxPt.y >= other.minPt.y) &&
               (minPt.z <= other.maxPt.z && maxPt.z >= other.minPt.z);
    }
};

//extracts world-space bounding volumes directly from state variables to bridge physics state with broadphase detection
inline AABB getWorldAABB(const RigidBody& body) {
    if (body.shape == ShapeType::SPHERE) {
        return AABB::fromSphere(body.position, body.radius);
    } else {
        //rotation matrix converts local orientation so bounding extents scale correctly as the body spins
        glm::mat3 rotation = glm::mat3_cast(body.orientation);
        return AABB::fromOrientedBox(body.position, body.half_extents, rotation);
    }
}