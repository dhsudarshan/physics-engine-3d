#include <vector>
#include <cstdlib>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include "raylib.h"
#include "RigidBody.h"
#include "PhysicsSystem.h"

int main() {
    const int screenWidth = 1200;
    const int screenHeight = 800;
    InitWindow(screenWidth, screenHeight, "3d physics engine demo");

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 0.0f, 10.0f, 22.0f };
    camera.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    std::vector<RigidBody> bodies;

    // Create floor plane
    RigidBody floorPlane;
    floorPlane.id = 0;
    floorPlane.label = "ground";
    floorPlane.shape = ShapeType::BOX;
    floorPlane.position = glm::vec3(0.0f, 0.0f, 0.0f);
    floorPlane.orientation = glm::quat(1.0f, 0.0f, 0.0f, 0.0f);
    floorPlane.inv_mass = 0.0f; 
    floorPlane.restitution = 0.4f;
    floorPlane.half_extents = glm::vec3(15.0f, 0.5f, 15.0f);
    bodies.push_back(floorPlane);

    PhysicsSystem physicsSystem(2.0f, 8);
    SetTargetFPS(60);

    uint32_t nextId = 1;

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 0.033f) dt = 0.033f;

        // --- Custom Spawning and Velocity Controls ---
        
        // Spawn & throw sphere with custom velocity on SPACE
        if (IsKeyPressed(KEY_SPACE)) {
            RigidBody sphere;
            sphere.id = nextId++;
            sphere.label = "sphere_" + std::to_string(sphere.id);
            sphere.shape = ShapeType::SPHERE;
            sphere.position = glm::vec3(0.0f, 5.0f, 10.0f); // Custom start position
            sphere.radius = 0.8f;
            sphere.inv_mass = 1.0f;
            sphere.restitution = 0.7f;
            sphere.velocity = glm::vec3(0.0f, 5.0f, -12.0f); // Thrown forward/upward velocity
            bodies.push_back(sphere);
        }

        // Drop box from precise position on B
        if (IsKeyPressed(KEY_B)) {
            RigidBody box;
            box.id = nextId++;
            box.label = "box_" + std::to_string(box.id);
            box.shape = ShapeType::BOX;
            box.position = glm::vec3(-2.0f, 10.0f, 0.0f); // Custom start position
            box.half_extents = glm::vec3(0.8f, 0.8f, 0.8f);
            box.inv_mass = 1.0f;
            box.restitution = 0.3f;
            box.velocity = glm::vec3(0.0f, 0.0f, 0.0f); // Dropped from rest
            bodies.push_back(box);
        }

        // Fire fast projectile box on C
        if (IsKeyPressed(KEY_C)) {
            RigidBody fastBox;
            fastBox.id = nextId++;
            fastBox.label = "fast_box_" + std::to_string(fastBox.id);
            fastBox.shape = ShapeType::BOX;
            fastBox.position = glm::vec3(-10.0f, 2.0f, 0.0f); // Side position
            fastBox.half_extents = glm::vec3(0.6f, 0.6f, 0.6f);
            fastBox.inv_mass = 1.0f;
            fastBox.restitution = 0.5f;
            fastBox.velocity = glm::vec3(15.0f, 2.0f, 0.0f); // Shot across horizontally
            bodies.push_back(fastBox);
        }

        physicsSystem.step(bodies, dt);

        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);

        DrawGrid(20, 1.0f);

        for (const auto& body : bodies) {
            if (body.shape == ShapeType::SPHERE) {
                Vector3 pos = { body.position.x, body.position.y, body.position.z };
                DrawSphere(pos, body.radius, RED);
                DrawSphereWires(pos, body.radius, 16, 16, MAROON);
            } else if (body.shape == ShapeType::BOX) {
                Vector3 pos = { body.position.x, body.position.y, body.position.z };
                Vector3 size = { body.half_extents.x * 2.0f, body.half_extents.y * 2.0f, body.half_extents.z * 2.0f };
                // Render ground differently from active boxes
                Color col = (body.inv_mass == 0.0f) ? DARKGRAY : BLUE;
                DrawCube(pos, size.x, size.y, size.z, col);
                DrawCubeWires(pos, size.x, size.y, size.z, BLACK);
            }
        }

        EndMode3D();

        DrawText("Controls:", 10, 10, 18, DARKGRAY);
        DrawText("Press [SPACE] to Toss Sphere", 10, 35, 15, GRAY);
        DrawText("Press [B] to Drop Box from Top", 10, 55, 15, GRAY);
        DrawText("Press [C] to Shoot Projectile Box", 10, 75, 15, GRAY);
        DrawText(TextFormat("Total Bodies: %d", (int)bodies.size()), 10, 105, 15, DARKBLUE);

        EndDrawing();
    }

    CloseWindow();
    return 0;
}