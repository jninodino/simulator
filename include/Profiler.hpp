#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <iomanip>
#include <iostream>

namespace Profiler {

using Clock = std::chrono::steady_clock;

// Available profiling sections.
enum class Section {
  Physics,
  Forces,
  Integration,
  HashBuild,
  SelfCollision,
  GroundSphere,
  Render,
  SwapBuffers,
  Count
};

// Accumulated execution time and number of calls.
struct Sample {
  double milliseconds = 0.0;
  std::size_t calls = 0;
};

inline std::array<Sample, static_cast<std::size_t>(Section::Count)> samples{};

inline Sample &sample(Section section) {
  return samples[static_cast<std::size_t>(section)];
}

// ---------------------------------------------------------
// Scoped timer
// ---------------------------------------------------------

// Automatically measure execution time using RAII.
class Scope {
public:
  explicit Scope(Section section) : section(section), start(Clock::now()) {}

  Scope(const Scope &) = delete;
  Scope &operator=(const Scope &) = delete;

  ~Scope() {
    auto &s = sample(section);

    s.milliseconds +=
        std::chrono::duration<double, std::milli>(Clock::now() - start).count();

    ++s.calls;
  }

private:
  Section section;
  Clock::time_point start;
};

// ---------------------------------------------------------
// Performance report
// ---------------------------------------------------------

inline void report(double wallSeconds, double dt, bool spatialHash) {
  const auto &physics = sample(Section::Physics);
  const auto &render = sample(Section::Render);

  const char *names[] = {"Physics total",
                         "  Forces",
                         "  Integration",
                         "  Hash construction",
                         "  Self-collision search/response",
                         "  Ground + sphere",
                         "Render total (incl. input and VSync)",
                         "  Swap buffers"};

  std::cout << "\n--- Performance: "
            << (spatialHash ? "Spatial hash" : "Brute force") << " ---\n"
            << std::fixed << std::setprecision(3)
            << "FPS: " << render.calls / wallSeconds
            << " | Steps/s: " << physics.calls / wallSeconds
            << " | Simulation speed: " << physics.calls * dt / wallSeconds
            << "x\n";

  for (std::size_t i = 0; i < samples.size(); ++i) {
    const auto &s = samples[i];

    std::cout << std::left << std::setw(38) << names[i] << std::right;

    if (s.calls == 0) {
      std::cout << "n/a\n";
    } else {
      std::cout << std::setw(9) << s.milliseconds / s.calls << " ms/call | "
                << std::setw(9) << s.milliseconds << " ms total | " << s.calls
                << " calls\n";
    }
  }

  // Reset measurements for the next reporting interval.
  samples = {};
}

} // namespace Profiler