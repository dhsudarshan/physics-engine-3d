#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include "raylib.h"
#include "RigidBody.h"
#include "PhysicsSystem.h"


Color ColorForBody(uint32_t id, bool isSphere) {
    float hueOffset = std::fmod(id * 137.508f, 60.0f) - 30.0f;
    float baseHue = isSphere ? 0.0f : 215.0f; 
    float hue = std::fmod(baseHue + hueOffset + 360.0f, 360.0f);
    return ColorFromHSV(hue, 0.75f, 0.90f);
}

int main() {
    const int screenWidth = 1200;
    const int screenHeight = 800;
    InitWindow(screenWidth, screenHeight, "3d physics engine - Plane Collision & Controls");

    Camera3D camera = { 0 };
    camera.position = (Vector3){ 0.0f, 12.0f, 24.0f };
    camera.target = (Vector3){ 0.0f, 0.0f, 0.0f };
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f };
    camera.fovy = 45.0f;
    camera.projection = CAMERA_PERSPECTIVE;

    Model cubeModel = LoadModelFromMesh(GenMeshCube(1.0f, 1.0f, 1.0f));

    std::vector<RigidBody> bodies;

    RigidBody floorPlane;
    floorPlane.id = 0;
    floorPlane.label = "ground";
    floorPlane.shape = ShapeType::PLANE;
    floorPlane.plane_normal = glm::vec3(0.0f, 1.0f, 0.0f);
    floorPlane.plane_d = 0.0f;
    floorPlane.inv_mass = 0.0f; 
    floorPlane.restitution = 0.4f;
    bodies.push_back(floorPlane);

    PhysicsSystem physicsSystem(2.0f, 8, false);
    SetTargetFPS(60);

    uint32_t nextId = 1;

    glm::vec3 spawnPos = glm::vec3(0.0f, 8.0f, 0.0f);
    glm::vec3 spawnVel = glm::vec3(0.0f, 0.0f, 0.0f);
    float spawnSize = 1.0f;

    while (!WindowShouldClose()) {
        float dt = GetFrameTime();
        if (dt > 0.033f) dt = 0.033f;

        if (IsKeyDown(KEY_UP))    spawnPos.z -= 5.0f * dt;
        if (IsKeyDown(KEY_DOWN))  spawnPos.z += 5.0f * dt;
        if (IsKeyDown(KEY_LEFT))  spawnPos.x -= 5.0f * dt;
        if (IsKeyDown(KEY_RIGHT)) spawnPos.x += 5.0f * dt;
        if (IsKeyDown(KEY_W))     spawnPos.y += 5.0f * dt;
        if (IsKeyDown(KEY_S))     spawnPos.y = std::max(1.0f, spawnPos.y - 5.0f * dt);

        if (IsKeyDown(KEY_I)) spawnVel.z -= 10.0f * dt; 
        if (IsKeyDown(KEY_K)) spawnVel.z += 10.0f * dt; 
        if (IsKeyDown(KEY_J)) spawnVel.x -= 10.0f * dt; 
        if (IsKeyDown(KEY_L)) spawnVel.x += 10.0f * dt; 
        if (IsKeyDown(KEY_U)) spawnVel.y += 10.0f * dt; 
        if (IsKeyDown(KEY_O)) spawnVel.y -= 10.0f * dt; 
        
        if (IsKeyPressed(KEY_R)) spawnVel = glm::vec3(0.0f);

        if (IsKeyDown(KEY_PAGE_UP))   physicsSystem.nBodySystem.gravitational_constant *= std::pow(1.5f, dt * 5.0f);
        if (IsKeyDown(KEY_PAGE_DOWN)) physicsSystem.nBodySystem.gravitational_constant = std::max(0.0f, physicsSystem.nBodySystem.gravitational_constant / std::pow(1.5f, dt * 5.0f));

        if (IsKeyPressed(KEY_ONE)) {
            RigidBody sphere;
            sphere.id = nextId++;
            sphere.label = "sphere_" + std::to_string(sphere.id);
            sphere.shape = ShapeType::SPHERE;
            sphere.position = spawnPos;
            sphere.radius = spawnSize;
            sphere.inv_mass = 1.0f;
            sphere.restitution = 0.5f;
            sphere.velocity = spawnVel;
            bodies.push_back(sphere);
        }

        if (IsKeyPressed(KEY_TWO)) {
            RigidBody box;
            box.id = nextId++;
            box.label = "box_" + std::to_string(box.id);
            box.shape = ShapeType::BOX;
            box.position = spawnPos;
            box.half_extents = glm::vec3(spawnSize * 0.8f);
            box.inertia_preset = InertiaPreset::SOLID_BOX;
            box.inv_mass = 1.0f;
            box.restitution = 0.3f;
            box.velocity = spawnVel;
            bodies.push_back(box);
        }

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Ray ray = GetMouseRay(GetMousePosition(), camera);
            glm::vec3 rOrigin(ray.position.x, ray.position.y, ray.position.z);
            glm::vec3 rDir(ray.direction.x, ray.direction.y, ray.direction.z);

            int hitIndex = -1;
            float closestDist = 1e30f;

            for (size_t i = 1; i < bodies.size(); ++i) {
                float dist = 0.0f;
                if (bodies[i].rayIntersects(rOrigin, rDir, dist)) {
                    if (dist < closestDist) {
                        closestDist = dist;
                        hitIndex = static_cast<int>(i);
                    }
                }
            }

            if (hitIndex != -1) {
                bodies.erase(bodies.begin() + hitIndex);

                for (auto& body : bodies) {
                    if (body.inv_mass > 0.0f) {
                        body.sleeping = false;
                        body.sleep_timer = 0.0f;
                    }
                }
            }
        }

        physicsSystem.step(bodies, dt);

        BeginDrawing();
        ClearBackground(RAYWHITE);

        BeginMode3D(camera);

        DrawPlane((Vector3){ 0.0f, 0.0f, 0.0f }, (Vector2){ 200.0f, 200.0f }, (Color){ 220, 225, 230, 255 });
        DrawGrid(40, 1.0f);

        DrawSphere((Vector3){spawnPos.x, spawnPos.y, spawnPos.z}, 0.3f, GREEN);

        for (const auto& body : bodies) {
            if (body.shape == ShapeType::SPHERE) {
                Vector3 pos = { body.position.x, body.position.y, body.position.z };
                Color sphereColor = ColorForBody(body.id, true);
                DrawSphere(pos, body.radius, sphereColor);
                DrawSphereWires(pos, body.radius, 16, 16, MAROON);
            } else if (body.shape == ShapeType::BOX) {
                Vector3 pos = { body.position.x, body.position.y, body.position.z };
                Vector3 size = { body.half_extents.x * 2.0f, body.half_extents.y * 2.0f, body.half_extents.z * 2.0f };
                Color boxColor = ColorForBody(body.id, false);
                float angleRad = glm::angle(body.orientation);
                glm::vec3 rotAxis = (glm::abs(angleRad) > 1e-5f)
                    ? glm::axis(body.orientation)
                    : glm::vec3(0.0f, 1.0f, 0.0f);
                float angleDeg = glm::degrees(angleRad);

                DrawModelEx(cubeModel, pos, { rotAxis.x, rotAxis.y, rotAxis.z }, angleDeg, size, boxColor);

                glm::mat3 rot = glm::mat3_cast(body.orientation);
                glm::vec3 he = body.half_extents;
                glm::vec3 localCorners[8] = {
                    { -he.x, -he.y, -he.z }, {  he.x, -he.y, -he.z },
                    {  he.x,  he.y, -he.z }, { -he.x,  he.y, -he.z },
                    { -he.x, -he.y,  he.z }, {  he.x, -he.y,  he.z },
                    {  he.x,  he.y,  he.z }, { -he.x,  he.y,  he.z },
                };
                Vector3 worldCorners[8];
                for (int c = 0; c < 8; ++c) {
                    glm::vec3 wc = body.position + rot * localCorners[c];
                    worldCorners[c] = { wc.x, wc.y, wc.z };
                }
                static const int edges[12][2] = {
                    {0,1},{1,2},{2,3},{3,0}, 
                    {4,5},{5,6},{6,7},{7,4}, 
                    {0,4},{1,5},{2,6},{3,7}, 
                };
                for (const auto& e : edges) {
                    DrawLine3D(worldCorners[e[0]], worldCorners[e[1]], BLACK);
                }
            }
        }

        EndMode3D();

        DrawText("Controls:", 10, 10, 18, DARKGRAY);
        DrawText("Position [Arrow Keys / W / S]: Move Spawn Marker", 10, 35, 14, GRAY);
        DrawText("Velocity [I/K (Z), J/L (X), U/O (Y), R (Reset)]: Adjust Push Velocity", 10, 55, 14, GRAY);
        DrawText("Spawn Sphere [1] | Spawn Box [2] | Delete Object [Left-Click]", 10, 75, 14, MAROON);
        DrawText("Gravity Strength [Page Up / Page Down]", 10, 95, 14, DARKGREEN);
        DrawText(TextFormat("Spawn Pos: (%.1f, %.1f, %.1f) | Vel: (%.1f, %.1f, %.1f) | Bodies: %d | G: %.1f", 
            spawnPos.x, spawnPos.y, spawnPos.z, spawnVel.x, spawnVel.y, spawnVel.z, (int)bodies.size(),
            physicsSystem.nBodySystem.gravitational_constant), 10, 125, 15, DARKBLUE);

        EndDrawing();
    }

    UnloadModel(cubeModel);
    CloseWindow();
    return 0;
}