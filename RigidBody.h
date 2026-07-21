#pragma once
#include <string>
#include <cstdint>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

using GLuint = unsigned int;

enum class ShapeType { SPHERE, BOX };
enum class InertiaPreset { SOLID_SPHERE, HOLLOW_SPHERE, SOLID_BOX, HOLLOW_BOX };

struct RigidBody {
    // Identity
    uint32_t id;
    std::string label;
    
    // Transform
    glm::vec3 position = glm::vec3(0.0f);
    glm::quat orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f); // identity
    
    // Linear dynamics
    glm::vec3 velocity = glm::vec3(0.0f);
    glm::vec3 force_accum = glm::vec3(0.0f);
    float inv_mass = 1.0f; // 0 = static/infinite mass
    
    // Angular dynamics
    glm::vec3 angular_velocity = glm::vec3(0.0f);
    glm::vec3 torque_accum = glm::vec3(0.0f);
    glm::mat3 inv_inertia_world = glm::mat3(1.0f); // recomputed each frame from orientation
    
    // Material
    float restitution = 0.4f; // 0-1
    float friction = 0.5f; // 0-1
    
    // Shape
    ShapeType shape = ShapeType::SPHERE; // SPHERE or BOX
    float radius = 0.5f; // sphere only
    glm::vec3 half_extents = glm::vec3(0.5f); // box only
    InertiaPreset inertia_preset = InertiaPreset::SOLID_SPHERE; // SOLID_SPHERE, HOLLOW_SPHERE, SOLID_BOX, HOLLOW_BOX
    
    // Simulation state
    bool sleeping = false;
    float sleep_timer = 0.0f;
    glm::vec3 gravity_override = glm::vec3(0.0f); // (0,0,0) = use world gravity
    bool use_gravity_override = false;
    
    // Renderer handle
    GLuint vao = 0;
};