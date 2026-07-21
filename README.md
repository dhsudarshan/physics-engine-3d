# feature/bodysystem

RigidBody struct lock + integrator skeleton — Person 1's Week 1 deliverable.

## What's in this branch

- **`RigidBody.h`** — the shared `RigidBody` struct per spec v2 §3.2. All fields have safe default initializers (identity orientation, zero velocity/force, `inv_mass = 1.0f`, etc.) so a default-constructed body is valid and won't produce NaNs before you've set it up.
- **`RigidBodySystem.h` / `.cpp`** — `integrate()` is implemented (semi-implicit Euler: gravity + force accumulation, skips static/sleeping bodies). Everything else (`integrate_position`, `integrate_rotation`, `apply_impulse`, `update_sleep_state`, `recompute_inertia_tensor`) is declared but stubbed — empty function bodies so the class compiles and links against, but no behavior yet.
- **`vendor/glm/`** — header-only math library (vec3, quat, mat3, mat4), vendored in full.
- **`.gitignore`** — standard C++/CMake ignores, plus a temporary block for files not yet added to this branch (see below).

## What's NOT in this branch yet

- **No build files.** `CMakeLists.txt` isn't included here — Person 3 owns the team's CMake setup for Week 1. Don't add your own top-level `CMakeLists.txt` on top of this branch without checking with them first, to avoid two conflicting build configs.
- **No GLAD.** `RigidBody.h` intentionally avoids depending on `glad.h` (see the `using GLuint = unsigned int;` line) so this header has no GL-loader dependency. GLAD generation is also part of Person 3's Week 1 scope.
- **`NBodySystem.h` / `.cpp`, `CollisionSystem.*`, `Renderer.*`, `InspectorUI.*`** — not part of this PR. Owned by Person 1 (later weeks) and Person 2 / Person 3 respectively.

## Status: struct lock

Per spec: *"All three persons build against this. No changes after Week 1 sign-off without team approval."* This PR is that sign-off request — please review before merging to `main`, especially if you (Person 2, Person 3) need any additional fields for collision response or the inspector panel.

## Known dependency

`CollisionSystem::resolve_impulse()` will need `angular_velocity` and `inv_inertia_world` from this struct — both are present and defaulted, ready to build against.