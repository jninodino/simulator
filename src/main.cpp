#include "Profiler.hpp"
#include "Renderer.hpp"
#include "Simulation.hpp"
#include <string>

#include <cmath>

int main(int argc, char **argv) {

  // ---------------------------------------------------------
  // Simulation configuration
  // ---------------------------------------------------------
  Simulation sim;
  Renderer renderer(1000, 800);

  sim.collisionsEnabled = true;
  sim.groundHeight = -2.0;
  sim.restitution = 0.0;

  // Semi-Implicit Euler provides better stability for spring systems.
  sim.integrator = Integrator::SemiImplicitEuler;
  sim.dragCoefficient = 0.1;

  // Time-dependent wind force
  sim.windEnabled = false;
  sim.windStrength = 0.0;
  sim.windFrequency = 2.0;

  // Sphere collision
  sim.sphereCollisionEnabled = true;
  sim.sphereCenter = {0.0, 2.0, 0.0};
  sim.sphereRadius = 2.0;
  sim.sphereRestitution = 0.0;

  // Cloth self-collision
  sim.selfCollisionEnabled = true;
  sim.selfCollisionDistance = 0.07;

  // Select the neighbor search algorithm.
  sim.useSpatialHash = !(argc > 1 && std::string(argv[1]) == "--brute-force");

  // ---------------------------------------------------------
  // Cloth particle grid
  // ---------------------------------------------------------

  const int rows = 40;
  const int cols = 50;
  const double spacing = 0.15;

  // Create a regular grid of 500 particles in the xy-plane.
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      Particle p;

      p.position = {(c - (cols - 1) * 0.5) * spacing, 5.0,
                    (r - (rows - 1) * 0.5) * spacing};

      p.fixed = false;

      p.mass = 0.1;
      p.size = 4.0;

      // Fix only the two upper corners.
      // p.fixed = (r == 0 && (c == 0 || c == cols - 1));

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
      sim.triangles.push_back({index(r, c), index(r + 1, c), index(r, c + 1)});

      // Second triangle
      sim.triangles.push_back(
          {index(r, c + 1), index(r + 1, c), index(r + 1, c + 1)});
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
        sim.springs.push_back(
            {index(r, c), index(r, c + 1), spacing, stiffness, damping});
      }

      // Connect to the lower neighbor.
      if (r + 1 < rows) {
        sim.springs.push_back(
            {index(r, c), index(r + 1, c), spacing, stiffness, damping});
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
      sim.springs.push_back(
          {index(r, c), index(r + 1, c + 1), diagonalLength, 200.0, 1.0});

      // Upper-right to lower-left
      sim.springs.push_back(
          {index(r, c + 1), index(r + 1, c), diagonalLength, 200.0, 1.0});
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
        sim.springs.push_back(
            {index(r, c), index(r, c + 2), 2.0 * spacing, 30.0, 1.0});
      }

      // Vertical bending spring
      if (r + 2 < rows) {
        sim.springs.push_back(
            {index(r, c), index(r + 2, c), 2.0 * spacing, 30.0, 1.0});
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

  const Simulation initialState = sim;
  auto lastReport = Profiler::Clock::now();

  while (!renderer.shouldClose()) {
    double currentTime = glfwGetTime();
    double frameTime = currentTime - previousTime;
    previousTime = currentTime;

    // Reset simulation.
    if (renderer.resetRequested) {
      sim = initialState;
      accumulator = 0.0;
      renderer.resetRequested = false;
    }

    // Continuous physics updates.
    else if (!renderer.paused) {
      accumulator += frameTime;

      // Limit physics updates per frame to avoid the spiral of death.
      const int maxSubsteps = 8;
      int substeps = 0;

      while (accumulator >= dt && substeps < maxSubsteps) {
        sim.step(dt);
        accumulator -= dt;
        ++substeps;
      }

      // Discard excessive backlog to keep the viewer responsive.
      if (accumulator >= dt) {
        accumulator = std::fmod(accumulator, dt);
      }
    }

    // Single physics step.
    else if (renderer.stepRequested) {
      sim.step(dt);
    }

    renderer.stepRequested = false;

    // Measure rendering time.
    {
      Profiler::Scope timer(Profiler::Section::Render);
      renderer.render(sim);
    }

    // Print performance statistics once per second.
    auto now = Profiler::Clock::now();

    double elapsed = std::chrono::duration<double>(now - lastReport).count();

    if (elapsed >= 1.0) {
      Profiler::report(elapsed, dt, sim.useSpatialHash);
      lastReport = now;
    }
  }

  return 0;
}