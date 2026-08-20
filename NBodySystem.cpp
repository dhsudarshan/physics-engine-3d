#include "NBodySystem.h"
#include <cmath>

#ifdef _OPENMP
#include <omp.h>
#endif

void NBodySystem::accumulate_forces(std::vector<RigidBody>& bodies) {
    const int n = (int)bodies.size();

    #pragma omp parallel for
    for (int i = 0; i < n; ++i) {
        RigidBody& b = bodies[i];
        if (b.sleeping || b.inv_mass == 0.0f) continue;

        float mass_i = 1.0f / b.inv_mass;

        //use gravity override if enabled
        if (b.use_gravity_override) {
            
            b.force_accum += b.gravity_override * mass_i;
            continue;
        }

        glm::vec3 total_force(0.0f);

        for (int j = 0; j < n; ++j) {
            if (j == i) continue;
            const RigidBody& other = bodies[j];
            if (other.inv_mass == 0.0f) continue;

            glm::vec3 r = other.position - b.position;
            float dist_sq = r.x * r.x + r.y * r.y + r.z * r.z;

            //softening factor to avoid singularity and extreme forces at very small distances
            const float softening = 0.05f;
            dist_sq += softening * softening;

            float dist = std::sqrt(dist_sq);
            float mass_j = 1.0f / other.inv_mass;

            float force_mag = gravitational_constant * mass_i * mass_j / dist_sq;
            total_force += (r / dist) * force_mag;
        }

        b.force_accum += total_force;
    }
}

//integrate velocity and position of bodies
void NBodySystem::integrate(std::vector<RigidBody>& bodies, float dt) {
    #pragma omp parallel for
    for (int i = 0; i < (int)bodies.size(); ++i) {
        RigidBody& b = bodies[i];
        if (b.sleeping || b.inv_mass == 0.0f) continue;
        b.velocity += (b.force_accum * b.inv_mass) * dt;
        b.position += b.velocity * dt;
        b.force_accum = glm::vec3(0.0f);
    }
}