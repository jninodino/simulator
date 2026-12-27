#pragma once

#include "Vec3.hpp"


enum class ParticleType {
    Normal,
    Rocket,
    Spark
};


struct Particle {
    double mass = 1.0;
    Vec3 position;
    Vec3 velocity;
    Vec3 force;
    double age = 0.0;
    double lifetime = 5.0;

    Vec3 color{0.4, 0.8, 1.0};
    double size = 5.0;
    
    ParticleType type = ParticleType::Normal;

    bool fixed = false;
};