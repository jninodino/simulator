#include "Simulation.hpp"
#include "Profiler.hpp"
#include "SpatialHash.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

void Simulation::stepEuler(double dt) {
  if (!std::isfinite(dt) || dt <= 0.0) {
    throw std::invalid_argument("Time step must be finite and positive.");
  }
  for (const auto &p : particles) {
    if (!std::isfinite(p.mass) || p.mass <= 0.0) {
      throw std::invalid_argument("Particle mass must be finite and positive.");
    }
  }
  computeForces();

  Profiler::Scope timer(Profiler::Section::Integration);

  for (auto &p : particles) {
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
  for (const auto &p : particles) {
    if (!std::isfinite(p.mass) || p.mass <= 0.0) {
      throw std::invalid_argument("Particle mass must be finite and positive.");
    }
  }

  computeForces();
  Profiler::Scope timer(Profiler::Section::Integration);
  for (auto &p : particles) {
    if (p.fixed) {
      continue;
    }
    const Vec3 acceleration = p.force / p.mass;

    p.velocity = p.velocity + acceleration * dt;
    p.position = p.position + p.velocity * dt;
  }
}
void Simulation::step(double dt) {
  Profiler::Scope timer(Profiler::Section::Physics);

  switch (integrator) {
  case Integrator::SemiImplicitEuler:
    stepSemiEuler(dt);
    break;

  case Integrator::ExplicitEuler:
    stepEuler(dt);
    break;
  }

  resolveSelfCollisions();

  // Measure external collision handling separately.
  {
    Profiler::Scope timer(Profiler::Section::GroundSphere);

    resolveCollisions();
    resolveSphereCollisions();
  }

  simulationTime += dt;
}

void Simulation::computeForces() {
  Profiler::Scope timer(Profiler::Section::Forces);
  for (auto &p : particles) {
    p.force = gravity * p.mass;
    p.force = p.force + p.velocity * (-dragCoefficient);
    if (windEnabled) {
      double wind =
          windStrength * std::sin(windFrequency * simulationTime +
                                  0.8 * p.position.x + 0.5 * p.position.y);

      p.force = p.force + Vec3{0.0, 0.0, wind};
    }
  }
  for (const auto &s : springs) {
    auto &a = particles[s.particleA];
    auto &b = particles[s.particleB];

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
  if (grabbedParticle >= 0 &&
      static_cast<std::size_t>(grabbedParticle) < particles.size()) {

    auto &p = particles[grabbedParticle];

    if (!p.fixed) {
      Vec3 force =
          (grabTarget - p.position) * grabStiffness - p.velocity * grabDamping;

      p.force = p.force + force;
    }
  }
}

void Simulation::resolveCollisions() {
  if (!collisionsEnabled) {
    return;
  }

  for (auto &p : particles) {
    if (p.fixed)
      continue;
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

// ---------------------------------------------------------
// Particle-sphere collision
// ---------------------------------------------------------

void Simulation::resolveSphereCollisions() {
  if (!sphereCollisionEnabled)
    return;
  double collisionRadius = sphereRadius + clothThickness;

  for (auto &p : particles) {

    // Fixed particles must not be displaced.
    if (p.fixed)
      continue;

    // Calculate the distance to the sphere center.
    Vec3 displacement = p.position - sphereCenter;
    double distance = displacement.length();

    // Check whether the particle penetrates the sphere.
    if (distance < collisionRadius) {

      // Calculate the outward surface normal.
      Vec3 normal =
          distance > 1e-8 ? displacement / distance : Vec3{0.0, 1.0, 0.0};

      // Project the particle onto the sphere surface.
      p.position = sphereCenter + normal * collisionRadius;

      // Calculate the velocity component along the normal.
      double vn = p.velocity.dot(normal);

      // Correct velocity only if the particle moves inwards.
      if (vn < 0.0) {
        p.velocity = p.velocity - normal * ((1.0 + sphereRestitution) * vn);
      }
    }
  }
}
// ---------------------------------------------------------
// Particle-particle self-collision
// ---------------------------------------------------------

void Simulation::resolveSelfCollisions() {
  if (!selfCollisionEnabled)
    return;

  const double minDistanceSquared =
      selfCollisionDistance * selfCollisionDistance;

  // Shared collision response for both search algorithms.
  auto resolvePair = [&](std::size_t i, std::size_t j) {
    auto &a = particles[i];
    auto &b = particles[j];

    if (a.fixed && b.fixed)
      return;

    Vec3 displacement = b.position - a.position;
    double distanceSquared = displacement.dot(displacement);

    // Avoid unnecessary square root calculations.
    if (distanceSquared >= minDistanceSquared)
      return;

    double distance = std::sqrt(distanceSquared);

    Vec3 normal =
        distance > 1e-8 ? displacement / distance : Vec3{1.0, 0.0, 0.0};

    double penetration = selfCollisionDistance - distance;

    // Calculate inverse masses.
    double wA = a.fixed ? 0.0 : 1.0 / a.mass;
    double wB = b.fixed ? 0.0 : 1.0 / b.mass;

    // Distribute the position correction.
    Vec3 correction = normal * (penetration / (wA + wB));

    a.position = a.position - correction * wA;
    b.position = b.position + correction * wB;
  };

  // -----------------------------------------------------
  // Brute-force neighbor search
  // -----------------------------------------------------

  if (!useSpatialHash) {
    Profiler::Scope timer(Profiler::Section::SelfCollision);

    for (std::size_t i = 0; i < particles.size(); ++i) {
      for (std::size_t j = i + 1; j < particles.size(); ++j) {
        resolvePair(i, j);
      }
    }

    return;
  }

  // -----------------------------------------------------
  // Spatial hash construction
  // -----------------------------------------------------

  SpatialHash grid(selfCollisionDistance);

  {
    Profiler::Scope timer(Profiler::Section::HashBuild);

    for (std::size_t i = 0; i < particles.size(); ++i) {
      grid.insert(particles[i].position, i);
    }
  }

  // -----------------------------------------------------
  // Spatial hash neighbor search
  // -----------------------------------------------------

  {
    Profiler::Scope timer(Profiler::Section::SelfCollision);

    for (std::size_t i = 0; i < particles.size(); ++i) {

      grid.forEachNeighbor(particles[i].position, [&](std::size_t j) {
        if (j > i)
          resolvePair(i, j);
      });
    }
  }
}