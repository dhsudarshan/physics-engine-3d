#include <vector>
#include <string>
#include <algorithm>
#include <cmath>
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include "raylib.h"
#include "RigidBody.h"
#include "PhysicsSystem.h"


Color ColorForBody(uint32_t id, bool isSphere)//function that returns color for object based on its id, and if it is a sphere
 {
    float hueOffset = std::fmod(id * 137.508f, 60.0f) - 30.0f; //calculate the offset value of hue(r,g,b,y) and limit its range to -30 to 30
    float baseHue = isSphere ? 0.0f : 215.0f; //if sphere than set base hue 0(red) and if not then warm colours(betwen green and blue)
    float hue = std::fmod(baseHue + hueOffset + 360.0f, 360.0f); //ensure tha tthe value of hue remains positive
    return ColorFromHSV(hue, 0.75f, 0.90f); //calling inbuilt raylib function that determines hue, saturation and vallue of objects
}

int main() {
    const int screenWidth = 1200; //setting const var for window width and height 
    const int screenHeight = 800;
    InitWindow(screenWidth, screenHeight, "3d physics engine - Plane Collision & Controls"); //initializzing window

    Camera3D camera = { 0 }; //initializing inbuild 3d camera of raylib
    camera.position = (Vector3){ 0.0f, 12.0f, 24.0f }; //setting up camera postion up and behind 
    camera.target = (Vector3){ 0.0f, 0.0f, 0.0f }; //tells the camera to look at origin
    camera.up = (Vector3){ 0.0f, 1.0f, 0.0f }; //up verctor tells the camera which way the sky is
    camera.fovy = 45.0f; //sets the camera angle to 45 degrees
    camera.projection = CAMERA_PERSPECTIVE; //gives 3d depth effect as makes farther objects look smaller (ie: parallel lines seem to converge beyond sight)

    Model cubeModel = LoadModelFromMesh(GenMeshCube(1.0f, 1.0f, 1.0f)); //Create a 1 by 1 by 1 cube (GenMeshcube creates as raw Mesh structure, LMFM communicates with GPU)

    std::vector<RigidBody> bodies; //master array for storing all the objects 

    RigidBody floorPlane; //defining a plane for the engine 
    floorPlane.id = 0;
    floorPlane.label = "ground";
    floorPlane.shape = ShapeType::PLANE;
    floorPlane.plane_normal = glm::vec3(0.0f, 1.0f, 0.0f); //sets plane's normal oriented in y axis (plane faces upward)
    floorPlane.plane_d = 0.0f; //offset distance of plane from origin along the normal
    floorPlane.inv_mass = 0.0f; //making the plane immovable
    floorPlane.restitution = 0.4f; //defines the bounciness of the plane
    bodies.push_back(floorPlane); //initializing the ground plane by pushing it into the master array

    PhysicsSystem physicsSystem(2.0f, 8, false); //calling constructor of PhysicsSystem (2.0f) is cube size for spatial hash, checking the collision maths 8 times per frame and passing n body gravity to be false
    SetTargetFPS(60); //renders frame 60 times per second

    uint32_t nextId = 1; //setting up id for any other obects to be spawned

    glm::vec3 spawnPos = glm::vec3(0.0f, 8.0f, 0.0f); //default position for spawning objects
    glm::vec3 spawnVel = glm::vec3(0.0f, 0.0f, 0.0f); //default velocity for spawning objects
    float spawnSize = 1.0f; //master variable to manipulate the size of objects spawned

    while (!WindowShouldClose()) { //starting the main rendering loop
        float dt = GetFrameTime(); //calculates the time elapsed between two while loops
        if (dt > 0.033f) dt = 0.033f; //clamping to ensure fps doenst exceed 30 also to prevent explosion

        //begining of spawn position manipulation 
        if (IsKeyDown(KEY_UP))    spawnPos.z -= 5.0f * dt;
        if (IsKeyDown(KEY_DOWN))  spawnPos.z += 5.0f * dt;
        if (IsKeyDown(KEY_LEFT))  spawnPos.x -= 5.0f * dt;
        if (IsKeyDown(KEY_RIGHT)) spawnPos.x += 5.0f * dt;
        if (IsKeyDown(KEY_W))     spawnPos.y += 5.0f * dt;
        if (IsKeyDown(KEY_S))     spawnPos.y = std::max(1.0f, spawnPos.y - 5.0f * dt); //preventing spawning of objects below plain
        //End of spawn position manipulation

        //Begin velocity manipulation
        if (IsKeyDown(KEY_I)) spawnVel.z -= 10.0f * dt; 
        if (IsKeyDown(KEY_K)) spawnVel.z += 10.0f * dt; 
        if (IsKeyDown(KEY_J)) spawnVel.x -= 10.0f * dt; 
        if (IsKeyDown(KEY_L)) spawnVel.x += 10.0f * dt; 
        if (IsKeyDown(KEY_U)) spawnVel.y += 10.0f * dt; 
        if (IsKeyDown(KEY_O)) spawnVel.y -= 10.0f * dt; 
        //End of velocity manipulation

        if (IsKeyPressed(KEY_R)) spawnVel = glm::vec3(0.0f);

        if (IsKeyDown(KEY_PAGE_UP))   physicsSystem.nBodySystem.gravitational_constant *= std::pow(1.5f, dt * 5.0f);
        if (IsKeyDown(KEY_PAGE_DOWN)) physicsSystem.nBodySystem.gravitational_constant = std::max(0.0f, physicsSystem.nBodySystem.gravitational_constant / std::pow(1.5f, dt * 5.0f));

        //begin for sphere init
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
        //end for sphere 

        //begin for box init
        if (IsKeyPressed(KEY_TWO)) {
            RigidBody box;
            box.id = nextId++;
            box.label = "box_" + std::to_string(box.id);
            box.shape = ShapeType::BOX;
            box.position = spawnPos;
            box.half_extents = glm::vec3(spawnSize * 0.8f);
            box.inertia_preset = InertiaPreset::SOLID_BOX; //making the box solid via inertia
            box.inv_mass = 1.0f;
            box.restitution = 0.3f;
            box.velocity = spawnVel;
            bodies.push_back(box);
        }
        //end for box 

        //check to see if mouse is pressed to delete objects 
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            Ray ray = GetMouseRay(GetMousePosition(), camera); //shoowitng the ray in 3d space from the mouse cursor
            glm::vec3 rOrigin(ray.position.x, ray.position.y, ray.position.z);
            glm::vec3 rDir(ray.direction.x, ray.direction.y, ray.direction.z);

            int hitIndex = -1;
            float closestDist = 1e30f;

            for (size_t i = 1; i < bodies.size(); ++i) {
                float dist = 0.0f;
                if (bodies[i].rayIntersects(rOrigin, rDir, dist)) //checking the intersection and marking closest distance to delete the closest object
                {
                    if (dist < closestDist) {
                        closestDist = dist;
                        hitIndex = static_cast<int>(i);
                    }
                }
            }

            if (hitIndex != -1) { //check to see if the ray hit anything
                bodies.erase(bodies.begin() + hitIndex); //erase the body from bodies vector via pointer arithmetic

                for (auto& body : bodies) { //waking up other sleeping bodies after deletion
                    if (body.inv_mass > 0.0f) {
                        body.sleeping = false;
                        body.sleep_timer = 0.0f;
                    }
                }
            }
        }

        physicsSystem.step(bodies, dt); //setting up new values of positions and accelerations for new frame 

        //Start Drawing
        BeginDrawing(); 
        ClearBackground(RAYWHITE); //clearing the window 

        BeginMode3D(camera);    //setting up the 3d camera perspective (establishes the view matrix, perspective matrix silently and works)

        DrawPlane((Vector3){ 0.0f, 0.0f, 0.0f }, (Vector2){ 200.0f, 200.0f }, (Color){ 220, 225, 230, 255 }); //drawing the plane in origin
        DrawGrid(40, 1.0f); //dividing the plane in 2d grids

        DrawSphere((Vector3){spawnPos.x, spawnPos.y, spawnPos.z}, 0.3f, GREEN); //green coloured spawm sphere

        for (const auto& body : bodies) {
            if (body.shape == ShapeType::SPHERE) {
                Vector3 pos = { body.position.x, body.position.y, body.position.z }; //data conversion of glm vec3 to Vector3 Raylib
                Color sphereColor = ColorForBody(body.id, true); //determine unique color based on id
                DrawSphere(pos, body.radius, sphereColor); //draw a smoothsphere
                DrawSphereWires(pos, body.radius, 16, 16, MAROON); //draw a maroon wireframe for the sphere to observe rotation
            } 
            else if (body.shape == ShapeType::BOX) { 
                Vector3 pos = { body.position.x, body.position.y, body.position.z }; //glm::vec3 to Raylib::Vector3
                Vector3 size = { body.half_extents.x * 2.0f, body.half_extents.y * 2.0f, body.half_extents.z * 2.0f }; //determining size of box
                Color boxColor = ColorForBody(body.id, false); //color for non spherical body
                /*Quaternian Conversion*/
                float angleRad = glm::angle(body.orientation); //transforming quaternion orientation to angle in radian
                glm::vec3 rotAxis = (glm::abs(angleRad) > 1e-5f) //checking to see if the angle is close to 0 if yes then assign (0,1,0) as axis
                    ? glm::axis(body.orientation)
                    : glm::vec3(0.0f, 1.0f, 0.0f);
                float angleDeg = glm::degrees(angleRad); //radian to degrees

                DrawModelEx(cubeModel, pos, { rotAxis.x, rotAxis.y, rotAxis.z }, angleDeg, size, boxColor); //rendering the box on the basis of rotation axis and angle

                glm::mat3 rot = glm::mat3_cast(body.orientation); //quaternion to 3x3 matrix for rotation
                glm::vec3 he = body.half_extents;
                glm::vec3 localCorners[8] = { //8x8 he matrix for corners of the box
                    { -he.x, -he.y, -he.z }, {  he.x, -he.y, -he.z },
                    {  he.x,  he.y, -he.z }, { -he.x,  he.y, -he.z },
                    { -he.x, -he.y,  he.z }, {  he.x, -he.y,  he.z },
                    {  he.x,  he.y,  he.z }, { -he.x,  he.y,  he.z },
                };
                Vector3 worldCorners[8]; // transformation of local position to world position via; world position = standard postion + rotation * local poition;
                for (int c = 0; c < 8; ++c) {
                    glm::vec3 wc = body.position + rot * localCorners[c];
                    worldCorners[c] = { wc.x, wc.y, wc.z };
                }
                static const int edges[12][2] = { //index buffer
                    {0,1},{1,2},{2,3},{3,0}, 
                    {4,5},{5,6},{6,7},{7,4}, 
                    {0,4},{1,5},{2,6},{3,7}, 
                };
                for (const auto& e : edges) { //drawling lines based on the index buffer
                    DrawLine3D(worldCorners[e[0]], worldCorners[e[1]], BLACK);
                }
            }
        }

        EndMode3D(); //reverting back to 2d mode

        DrawText("Controls:", 10, 10, 18, DARKGRAY); //specifying the control texts
        DrawText("Position [Arrow Keys / W / S]: Move Spawn Marker", 10, 35, 14, GRAY);
        DrawText("Velocity [I/K (Z), J/L (X), U/O (Y), R (Reset)]: Adjust Push Velocity", 10, 55, 14, GRAY);
        DrawText("Spawn Sphere [1] | Spawn Box [2] | Delete Object [Left-Click]", 10, 75, 14, MAROON);
        DrawText("Gravity Strength [Page Up / Page Down]", 10, 95, 14, DARKGREEN);

        //live injecting engine data every single frame
        DrawText(TextFormat("Spawn Pos: (%.1f, %.1f, %.1f) | Vel: (%.1f, %.1f, %.1f) | Bodies: %d | G: %.1f", 
            spawnPos.x, spawnPos.y, spawnPos.z, spawnVel.x, spawnVel.y, spawnVel.z, (int)bodies.size(),
            physicsSystem.nBodySystem.gravitational_constant), 10, 125, 15, DARKBLUE);

        EndDrawing(); // triggers double buffering
    }

    UnloadModel(cubeModel); //explicitly frees the VRAM
    CloseWindow(); //destroy the window
    return 0;
}