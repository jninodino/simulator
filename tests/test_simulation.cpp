#include "Simulation.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

void expectNear(double actual, double expected, const std::string& label) {
    if (!std::isfinite(actual) || std::abs(actual - expected) > 1e-10) {
        throw std::runtime_error(label + ": expected " +
            std::to_string(expected) + ", got " + std::to_string(actual));
    }
}

using Step = void (Simulation::*)(double);

void testIntegrator(Step step, double dt, int steps,
                    double expectedFirstY, double expectedFinalY) {
    Simulation sim;
    for (double mass : {1.0, 2.0}) {
        sim.particles.push_back({mass, {0.0, 10.0, 0.0}, {}, {}});
    }

    (sim.*step)(dt);
    for (const auto& p : sim.particles) {
        expectNear(p.position.y, expectedFirstY, "First position");
        expectNear(p.velocity.y, -9.81 * dt, "First velocity");
    }

    for (int i = 1; i < steps; ++i) {
        (sim.*step)(dt);
    }
    for (const auto& p : sim.particles) {
        expectNear(p.position.y, expectedFinalY, "Final position");
        expectNear(p.velocity.y, -9.81 * dt * steps, "Final velocity");
        expectNear(p.position.x, 0.0, "Position x");
        expectNear(p.position.z, 0.0, "Position z");
        expectNear(p.velocity.x, 0.0, "Velocity x");
        expectNear(p.velocity.z, 0.0, "Velocity z");
        expectNear(p.force.y, -9.81 * p.mass, "Gravity force");
    }
}

template<typename Function>
void expectInvalidArgument(Function action, const std::string& label) {
    try {
        action();
    } catch (const std::invalid_argument&) {
        return;
    }
    throw std::runtime_error(label + ": expected std::invalid_argument");
}

void testInvalidInputs(Step step) {
    for (double value : {0.0, -1.0,
            std::numeric_limits<double>::infinity(),
            std::numeric_limits<double>::quiet_NaN()}) {
        Simulation sim;
        sim.particles.push_back({1.0, {0.0, 10.0, 0.0}, {}, {}});
        expectInvalidArgument([&] { (sim.*step)(value); }, "Invalid dt");
        expectNear(sim.particles[0].position.y, 10.0, "Unchanged position");
        expectNear(sim.particles[0].velocity.y, 0.0, "Unchanged velocity");

        sim.particles.push_back({value, {0.0, 10.0, 0.0}, {}, {}});
        expectInvalidArgument([&] { (sim.*step)(0.1); }, "Invalid mass");
        expectNear(sim.particles[0].position.y, 10.0, "Unchanged position");
        expectNear(sim.particles[0].velocity.y, 0.0, "Unchanged velocity");
    }
}

int main() {
    try {
        testIntegrator(&Simulation::stepEuler, 0.1, 10, 10.0, 5.5855);
        testIntegrator(&Simulation::stepEuler, 0.01, 100, 10.0, 5.14405);
        std::cout << "PASS: Explicit Euler\n";

        testIntegrator(&Simulation::stepSemiEuler, 0.1, 10, 9.9019, 4.6045);
        testIntegrator(&Simulation::stepSemiEuler, 0.01, 100, 9.999019, 5.04595);
        std::cout << "PASS: Semi-Implicit Euler\n";
        std::cout << "PASS: Mass independence and gravity\n";

        testInvalidInputs(&Simulation::stepEuler);
        testInvalidInputs(&Simulation::stepSemiEuler);
        std::cout << "PASS: Invalid input handling\n";
        std::cout << "All tests passed.\n";
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
    return 0;
}
