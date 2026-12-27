#pragma once

#include "Particle.hpp"
#include "ParticleEmitter.hpp"
#include "Spring.hpp"
#include "Triangle.hpp"
#include <vector>

enum Integrator { ExplicitEuler, SemiImplicitEuler };

class Simulation {
public:
  Vec3 gravity{0.0, -9.81, 0.0};
  std::vector<Particle> particles;
  Integrator integrator = Integrator::SemiImplicitEuler;
  std::vector<ParticleEmitter> emitters;
  double dragCoefficient = 0.0;
  double friction = 0.2;
  std::vector<Spring> springs;
  bool windEnabled = false;
  double windStrength = 0.5;
  double windFrequency = 2.0;
  std::vector<Triangle> triangles;

  int grabbedParticle = -1;
  Vec3 grabTarget;

  double grabStiffness = 60.0;
  double grabDamping = 4.0;

  bool collisionsEnabled = false;
  double groundHeight = -8.0;
  double restitution = 0.8;

  bool sphereCollisionEnabled = false;
  Vec3 sphereCenter{0.0, 1.5, 0.0};
  double sphereRadius = 2.0;
  double sphereRestitution = 0.0;
  double clothThickness = 0.05;

  // Self-collision configuration
  bool selfCollisionEnabled = false;
  double selfCollisionDistance = 0.15;
  bool useSpatialHash = true;

  void step(double at);

  void stepEuler(double dt);
  void stepSemiEuler(double dt);

private:
  void computeForces();
  void resolveCollisions();
  void resolveSphereCollisions();
  void resolveSelfCollisions();

  double simulationTime = 0.0;
};