#include "Simulation.hpp"
#include <cmath>
#include <stdexcept>
#include <algorithm> 

void Simulation::stepEuler(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Time step must be finite and positive.");
    }
    for (const auto& p : particles) {
        if (!std::isfinite(p.mass) || p.mass <= 0.0) {
            throw std::invalid_argument("Particle mass must be finite and positive.");
        }
    }

    computeForces();

    for (auto& p : particles) {
        if (p.fixed) {
            continue;
        }
        // Reset and compute external force: F = m * g.
        const Vec3 acceleration = p.force / p.mass;

        // Explicit Euler: both updates use the state at time t.
        p.position = p.position + p.velocity * dt;
        p.velocity = p.velocity + acceleration * dt;
    }
}


void Simulation::stepSemiEuler(double dt) {
    if (!std::isfinite(dt) || dt <= 0.0) {
        throw std::invalid_argument("Time step must be finite and positive.");
    }
    for (const auto& p : particles) {
        if (!std::isfinite(p.mass) || p.mass <= 0.0) {
            throw std::invalid_argument("Particle mass must be finite and positive.");
        }
    }
    
    computeForces(); 
    
    for (auto& p: particles) {
        if (p.fixed) {
            continue;
        }
        const Vec3 acceleration = p.force / p.mass;

        p.velocity = p.velocity + acceleration * dt;
        p.position = p.position + p.velocity * dt;
    }
}

void Simulation::step(double dt) {
    switch(integrator) {
        case Integrator::SemiImplicitEuler:
            stepSemiEuler(dt);
            break;
        case Integrator::ExplicitEuler:
        stepEuler(dt);
        break;
    }
    resolveCollisions();
    // for (auto& p: particles) {
    //     p.age += dt;
    // }

    // particles.erase(
    //     std::remove_if(
    //         particles.begin(), 
    //         particles.end(),
    //         [](const Particle& p) {
    //             return p.age >= p.lifetime;
    //         }
    //     ),
    //     particles.end()
    // );

    // for (auto& emitter : emitters) {
    //     emitter.emit(dt, particles);
    // }
    simulationTime += dt;
}

void Simulation::computeForces() {
    for (auto& p : particles) {
        p.force = gravity * p.mass;
        p.force = p.force + p.velocity * (-dragCoefficient);
        if (windEnabled) {
            double wind = windStrength * std::sin(
                windFrequency * simulationTime
                + 0.8 * p.position.x
                + 0.5 * p.position.y
            );

            p.force = p.force + Vec3{0.0, 0.0, wind};
        }
    }
    for (const auto& s : springs) {
        auto& a = particles[s.particleA];
        auto& b = particles[s.particleB];

        Vec3 displacement = b.position - a.position;
        double length = displacement.length();

        if (length < 1e-8) {
            continue;
        }

        Vec3 direction = displacement / length;
        double extension = length - s.restLength;

        Vec3 relativeVelocity = b.velocity - a.velocity;

        double springForce = s.stiffness * extension;
        double dampingForce = s.damping * relativeVelocity.dot(direction);

        Vec3 force = direction * (springForce + dampingForce);

        a.force = a.force + force;
        b.force = b.force - force;
    }
}

void Simulation::resolveCollisions() {
    if (!collisionsEnabled) {
        return;
    }

    for (auto& p : particles) {
        if (p.position.y < groundHeight) {
            p.position.y = groundHeight;

            if (p.velocity.y < 0.0) {
                p.velocity.y *= -restitution;

                // Friction
                p.velocity.x *= (1.0 - friction);
                p.velocity.z *= (1.0 - friction);
            }
        }
    }
}