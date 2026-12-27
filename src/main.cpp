#include "Simulation.hpp"
#include "Renderer.hpp"

#include <cmath>

int main() {

    // ---------------------------------------------------------
    // Simulation configuration
    // ---------------------------------------------------------

    Simulation sim;
    Renderer renderer(1000, 800);

    sim.collisionsEnabled = false;

    // Semi-Implicit Euler provides better stability for spring systems.
    sim.integrator = Integrator::SemiImplicitEuler;
    sim.dragCoefficient = 0.1;

    // Time-dependent wind force
    sim.windEnabled = true;
    sim.windStrength = 0.5;
    sim.windFrequency = 2.0;


    // ---------------------------------------------------------
    // Cloth particle grid
    // ---------------------------------------------------------

    const int rows = 20;
    const int cols = 25;
    const double spacing = 0.3;

    // Create a regular grid of 500 particles in the xy-plane.
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            Particle p;

            p.position = {
                (c - (cols - 1) * 0.5) * spacing, // Center horizontally
                7.0 - r * spacing,                // Extend downwards
                0.0                              // Initially flat
            };

            p.mass = 0.1;
            p.size = 4.0;

            // Fix only the two upper corners.
            p.fixed = (r == 0 && (c == 0 || c == cols - 1));

            sim.particles.push_back(p);
        }
    }
    
    // Convert 2D grid coordinates into a 1D vector index.
    auto index = [cols](int r, int c) {
        return static_cast<std::size_t>(r * cols + c);
    };

    // ---------------------------------------------------------
    // Cloth surface triangulation
    // ---------------------------------------------------------

    // Split each grid cell into two triangles.
    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {
            // First triangle
            sim.triangles.push_back({
                index(r, c),
                index(r + 1, c),
                index(r, c + 1)
            });

            // Second triangle
            sim.triangles.push_back({
                index(r, c + 1),
                index(r + 1, c),
                index(r + 1, c + 1)
            });
        }
    }



    // ---------------------------------------------------------
    // Structural springs – resist stretching and compression
    // ---------------------------------------------------------

    double stiffness = 300.0;
    double damping = 1.0;

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {

            // Connect to the right neighbor.
            if (c + 1 < cols) {
                sim.springs.push_back({
                    index(r, c),
                    index(r, c + 1),
                    spacing,
                    stiffness,
                    damping
                });
            }

            // Connect to the lower neighbor.
            if (r + 1 < rows) {
                sim.springs.push_back({
                    index(r, c),
                    index(r + 1, c),
                    spacing,
                    stiffness,
                    damping
                });
            }
        }
    }


    // ---------------------------------------------------------
    // Shear springs – resist diagonal deformation
    // ---------------------------------------------------------

    // Calculate diagonal rest length using the Pythagorean theorem.
    const double diagonalLength = spacing * std::sqrt(2.0);

    // Connect both diagonals of each grid cell.
    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {

            // Upper-left to lower-right
            sim.springs.push_back({
                index(r, c),
                index(r + 1, c + 1),
                diagonalLength,
                200.0,
                1.0
            });

            // Upper-right to lower-left
            sim.springs.push_back({
                index(r, c + 1),
                index(r + 1, c),
                diagonalLength,
                200.0,
                1.0
            });
        }
    }


    // ---------------------------------------------------------
    // Bending springs – approximate resistance to bending
    // ---------------------------------------------------------

    // Connect particles two grid positions apart.
    // Lower stiffness allows the cloth to remain flexible.
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {

            // Horizontal bending spring
            if (c + 2 < cols) {
                sim.springs.push_back({
                    index(r, c),
                    index(r, c + 2),
                    2.0 * spacing,
                    30.0,
                    1.0
                });
            }

            // Vertical bending spring
            if (r + 2 < rows) {
                sim.springs.push_back({
                    index(r, c),
                    index(r + 2, c),
                    2.0 * spacing,
                    30.0,
                    1.0
                });
            }
        }
    }


    // ---------------------------------------------------------
    // Fixed timestep initialization
    // ---------------------------------------------------------

    // 200 physics updates per simulated second.
    const double dt = 0.005;

    double previousTime = glfwGetTime();
    double accumulator = 0.0;


    // ---------------------------------------------------------
    // Main simulation loop
    // ---------------------------------------------------------

    while (!renderer.shouldClose()) {
        double currentTime = glfwGetTime();

        // Accumulate elapsed real time between frames.
        accumulator += currentTime - previousTime;
        previousTime = currentTime;

        // Advance physics independently of the rendering frame rate.
        while (accumulator >= dt) {
            sim.step(dt);
            accumulator -= dt;
        }

        // Render the current simulation state.
        renderer.render(sim);
    }

    return 0;
}