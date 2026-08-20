#pragma once
#include <string>
#include <cstdint>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <cmath>

using GLuint = unsigned int;

enum class ShapeType { SPHERE, BOX, PLANE };
enum class InertiaPreset { SOLID_SPHERE, HOLLOW_SPHERE, SOLID_BOX, HOLLOW_BOX };

class RigidBody {
    public:
        //no default value for id and label, they should be set by the user
        uint32_t id;
        std::string label;
        
        //default values for the rest of the properties
        glm::vec3 position = glm::vec3(0.0f);
        glm::quat orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
        
        glm::vec3 velocity = glm::vec3(0.0f);
        glm::vec3 force_accum = glm::vec3(0.0f);
        float inv_mass = 1.0f; 
        
        glm::vec3 angular_velocity = glm::vec3(0.0f);
        glm::vec3 torque_accum = glm::vec3(0.0f);
        glm::mat3 inv_inertia_world = glm::mat3(1.0f);
        
        float restitution = 0.4f;
        float friction = 0.5f;
        
        ShapeType shape = ShapeType::SPHERE;
        float radius = 0.5f;
        glm::vec3 half_extents = glm::vec3(0.5f); //half-extents for box shape, later multiplied by 2 to get full extents
        
        glm::vec3 plane_normal = glm::vec3(0.0f, 1.0f, 0.0f); //normal for plane shape, should be normalized
        float plane_d = 0.0f; //distance from origin

        InertiaPreset inertia_preset = InertiaPreset::SOLID_SPHERE;
        
        bool sleeping = false;
        float sleep_timer = 0.0f;
        glm::vec3 gravity_override = glm::vec3(0.0f);
        bool use_gravity_override = false;
        
        // OpenGL VAO for rendering the rigid body
        GLuint vao = 0;

        bool rayIntersects(const glm::vec3& rayOrigin, const glm::vec3& rayDir, float& outDist) const {
            if (shape == ShapeType::PLANE) return false; 
            if (shape == ShapeType::SPHERE) {
                glm::vec3 m = rayOrigin - position;
                float b = glm::dot(m, rayDir);
                float c = glm::dot(m, m) - radius * radius;
                if (c > 0.0f && b > 0.0f) return false;
                float discriminant = b * b - c;
                if (discriminant < 0.0f) return false;
                float t = -b - std::sqrt(discriminant);
                if (t < 0.0f) t = 0.0f;
                outDist = t;
                return true;
            } else {
                glm::vec3 minB = position - half_extents;
                glm::vec3 maxB = position + half_extents;
                float tMin = 0.0f;
                float tMax = 1e30f;
                for (int i = 0; i < 3; ++i) {
                    float invD = 1.0f / (rayDir[i] != 0.0f ? rayDir[i] : 1e-6f);
                    float t1 = (minB[i] - rayOrigin[i]) * invD;
                    float t2 = (maxB[i] - rayOrigin[i]) * invD;
                    if (t1 > t2) std::swap(t1, t2);
                    tMin = std::max(tMin, t1);
                    tMax = std::min(tMax, t2);
                    if (tMin > tMax) return false;
                }
                outDist = tMin;
                return true;
            }
        }
};