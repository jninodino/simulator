#pragma once

#include "Particle.hpp"
#include "ParticleEmitter.hpp"
#include "Spring.hpp"
#include "Triangle.hpp"
#include <vector>


enum Integrator {
    ExplicitEuler,
    SemiImplicitEuler
};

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

    bool collisionsEnabled = false;
    double groundHeight = -8.0;
    double restitution = 0.8;

    void step(double at);

    void stepEuler(double dt);
    void stepSemiEuler(double dt);

private:
    void computeForces();
    void resolveCollisions();
    double simulationTime = 0.0;
};