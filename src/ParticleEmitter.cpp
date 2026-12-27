#include "ParticleEmitter.hpp"

Particle ParticleEmitter::createParticle() {
    Particle p;

    p.mass = mass;
    p.position = position;
    p.lifetime = lifetime;
    p.color = color;
    p.size = size;

    if (sphericalEmission) {
        std::uniform_real_distribution<double> uniform(0.0, 1.0);

        const double pi = 3.141592653589793;
        double phi = 2.0 * pi * uniform(rng);
        double z = 2.0 * uniform(rng) - 1.0;
        double r = std::sqrt(1.0 - z * z);

        Vec3 direction{
            r * std::cos(phi),
            r * std::sin(phi),
            z
        };

        p.velocity = initialVelocity + direction * velocitySpread;
    } else {
        std::uniform_real_distribution<double> dist(
            -velocitySpread, velocitySpread
        );

        p.velocity = initialVelocity + Vec3{
            dist(rng),
            dist(rng),
            dist(rng)
        };
    }
    return p;
}

void ParticleEmitter::emit(double dt, std::vector<Particle>& particles) {
    accumulator += emissionRate * dt;

    while (accumulator >= 1.0) {
        particles.push_back(createParticle());
        accumulator -= 1.0;
    }
}


void ParticleEmitter::burst(int count,
                            std::vector<Particle>& particles) {
    for (int i = 0; i < count; ++i) {
        particles.push_back(createParticle());
    }
}