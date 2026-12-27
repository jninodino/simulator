#pragma once

#include "Particle.hpp"
#include <vector>
#include <random>

class ParticleEmitter {
public:
    Vec3 position{0.0, 0.0, 0.0};
    Vec3 initialVelocity{0.0, 5.0, 0.0};

    double emissionRate = 20.0;
    double lifetime = 3.0;
    double mass = 1.0;
    double velocitySpread = 2.0;
    bool sphericalEmission = false;

    Vec3 color{0.4, 0.8, 1.0};
    double size = 5.0;
    

    void emit(double dt, std::vector<Particle>& particles);
    void burst(int count, std::vector<Particle>& particles);

private:
    double accumulator = 0.0;
    std::mt19937 rng{std::random_device{}()};
    Particle createParticle();
};