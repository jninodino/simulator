#include "Renderer.hpp"
#include "Profiler.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

// ---------------------------------------------------------
// Renderer initialization
// ---------------------------------------------------------

Renderer::Renderer(int width, int height) {

  // Initialize the GLFW library.
  if (!glfwInit()) {
    throw std::runtime_error("GLFW initialization failed.");
  }

  // Create the application window and OpenGL context.
  window =
      glfwCreateWindow(width, height, "Physics Simulator", nullptr, nullptr);

  if (!window) {
    glfwTerminate();
    throw std::runtime_error("Window creation failed.");
  }

  glfwMakeContextCurrent(window);

  // Enable transparency and depth-based visibility.
  glEnable(GL_BLEND);
  glEnable(GL_DEPTH_TEST);

  // Configure alpha blending.
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

  // Enable VSync to synchronize rendering with the monitor.
  glfwSwapInterval(1);
}

// ---------------------------------------------------------
// Resource cleanup
// ---------------------------------------------------------

Renderer::~Renderer() {
  glfwDestroyWindow(window);
  glfwTerminate();
}

bool Renderer::shouldClose() const { return glfwWindowShouldClose(window); }

// ---------------------------------------------------------
// Cloth surface rendering – Smooth Shading
// ---------------------------------------------------------

void Renderer::renderSurface(const Simulation &sim) {

  // Calculate area-weighted vertex normals.
  std::vector<Vec3> normals(sim.particles.size(), Vec3{0.0, 0.0, 0.0});

  for (const auto &t : sim.triangles) {
    const auto &a = sim.particles[t.a].position;
    const auto &b = sim.particles[t.b].position;
    const auto &c = sim.particles[t.c].position;

    Vec3 normal = (b - a).cross(c - a);

    normals[t.a] = normals[t.a] + normal;
    normals[t.b] = normals[t.b] + normal;
    normals[t.c] = normals[t.c] + normal;
  }

  for (auto &normal : normals) {
    normal = normal.normalized();
  }

  // Configure the light direction.
  Vec3 lightDirection = Vec3{0.5, 1.0, 1.0}.normalized();

  glShadeModel(GL_SMOOTH);
  glBegin(GL_TRIANGLES);

  for (const auto &t : sim.triangles) {
    for (std::size_t i : {t.a, t.b, t.c}) {
      const auto &p = sim.particles[i].position;
      const auto &normal = normals[i];

      // Combine ambient and two-sided diffuse lighting.
      double diffuse = std::abs(normal.dot(lightDirection));
      double brightness = 0.25 + 0.75 * diffuse;

      glColor3d(0.85 * brightness, 0.55 * brightness, 0.75 * brightness);

      glVertex3d(p.x, p.y, p.z);
    }
  }

  glEnd();
}

// ---------------------------------------------------------
// Spring visualization
// ---------------------------------------------------------

void Renderer::renderSprings(const Simulation &sim) {

  glLineWidth(2.0f);
  glColor3f(0.7f, 0.7f, 0.7f);

  glBegin(GL_LINES);

  // Connect the current positions of spring endpoints.
  for (const auto &s : sim.springs) {
    const auto &a = sim.particles[s.particleA];
    const auto &b = sim.particles[s.particleB];

    glVertex3d(a.position.x, a.position.y, a.position.z);
    glVertex3d(b.position.x, b.position.y, b.position.z);
  }

  glEnd();
}

// ---------------------------------------------------------
// Particle visualization
// ---------------------------------------------------------

void Renderer::renderParticles(const Simulation &sim) {

  // Draw each particle with its individual size and color.
  for (const auto &p : sim.particles) {
    glPointSize(static_cast<float>(p.size));
    glColor4d(p.color.x, p.color.y, p.color.z, 1.0);

    glBegin(GL_POINTS);

    glVertex3d(p.position.x, p.position.y, p.position.z);

    glEnd();
  }
}

// ---------------------------------------------------------
// Scene rendering
// ---------------------------------------------------------
void Renderer::render(Simulation &sim) {

  handleInput();

  glClearColor(0.05f, 0.06f, 0.09f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  // -----------------------------------------------------
  // Viewport and projection
  // -----------------------------------------------------

  int width, height;
  glfwGetFramebufferSize(window, &width, &height);

  if (width == 0 || height == 0) {
    glfwPollEvents();
    return;
  }

  glViewport(0, 0, width, height);

  double aspect = static_cast<double>(width) / height;

  glMatrixMode(GL_PROJECTION);
  glLoadIdentity();

  glOrtho(-zoom * aspect, zoom * aspect, -zoom, zoom, -50.0, 50.0);

  // -----------------------------------------------------
  // Camera configuration
  // -----------------------------------------------------

  glMatrixMode(GL_MODELVIEW);
  glLoadIdentity();

  glRotated(cameraPitch, 1.0, 0.0, 0.0);
  glRotated(cameraYaw, 0.0, 1.0, 0.0);

  handleMouse(sim, aspect);
  // -----------------------------------------------------
  // Ground visualization
  // -----------------------------------------------------

  if (sim.collisionsEnabled) {

    double y = sim.groundHeight;
    double groundSize = 10.0;

    // Render the ground plane in the xz-plane.
    glColor3f(0.14f, 0.16f, 0.20f);

    glBegin(GL_QUADS);

    glVertex3d(-groundSize, y, -groundSize);
    glVertex3d(-groundSize, y, groundSize);
    glVertex3d(groundSize, y, groundSize);
    glVertex3d(groundSize, y, -groundSize);

    glEnd();

    // Draw a reference grid slightly above the ground
    // to avoid Z-fighting.
    glLineWidth(1.0f);
    glColor3f(0.25f, 0.28f, 0.32f);

    glBegin(GL_LINES);

    for (int i = -10; i <= 10; ++i) {

      // Grid lines parallel to the z-axis.
      glVertex3d(i, y + 0.002, -groundSize);
      glVertex3d(i, y + 0.002, groundSize);

      // Grid lines parallel to the x-axis.
      glVertex3d(-groundSize, y + 0.002, i);
      glVertex3d(groundSize, y + 0.002, i);
    }

    glEnd();
  }
  renderSphere(sim);
  // -----------------------------------------------------
  // Select visualization mode
  // -----------------------------------------------------

  switch (renderMode) {

  case RenderMode::Surface:
    renderSurface(sim);
    break;

  case RenderMode::Wireframe:
    renderSprings(sim);
    break;

  case RenderMode::Particles:
    renderParticles(sim);
    break;

  case RenderMode::Combined:

    // Offset the surface depth to reduce Z-fighting.
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);

    renderSurface(sim);

    glDisable(GL_POLYGON_OFFSET_FILL);

    renderSprings(sim);
    renderParticles(sim);
    break;
  }

  // -----------------------------------------------------
  // Frame presentation
  // -----------------------------------------------------

  {
    Profiler::Scope timer(Profiler::Section::SwapBuffers);

    glfwSwapBuffers(window);
  }

  glfwPollEvents();
}

// ---------------------------------------------------------
// Camera and keyboard controls
// ---------------------------------------------------------

void Renderer::handleInput() {

  // Horizontal camera rotation (yaw).
  if (glfwGetKey(window, GLFW_KEY_LEFT) == GLFW_PRESS)
    cameraYaw -= 1.0;

  if (glfwGetKey(window, GLFW_KEY_RIGHT) == GLFW_PRESS)
    cameraYaw += 1.0;

  // Vertical camera rotation (pitch).
  if (glfwGetKey(window, GLFW_KEY_UP) == GLFW_PRESS)
    cameraPitch += 1.0;

  if (glfwGetKey(window, GLFW_KEY_DOWN) == GLFW_PRESS)
    cameraPitch -= 1.0;

  // Zoom in by reducing the orthographic viewing area.
  if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
    zoom *= 0.98;

  // Zoom out by increasing the orthographic viewing area.
  if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
    zoom *= 1.02;

  // Close the application.
  if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
    glfwSetWindowShouldClose(window, GLFW_TRUE);

  if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS)
    renderMode = RenderMode::Surface;

  if (glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS)
    renderMode = RenderMode::Wireframe;

  if (glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS)
    renderMode = RenderMode::Particles;

  if (glfwGetKey(window, GLFW_KEY_4) == GLFW_PRESS)
    renderMode = RenderMode::Combined;
  bool spacePressed = glfwGetKey(window, GLFW_KEY_SPACE) == GLFW_PRESS;
  bool nPressed = glfwGetKey(window, GLFW_KEY_N) == GLFW_PRESS;
  bool rPressed = glfwGetKey(window, GLFW_KEY_R) == GLFW_PRESS;

  if (spacePressed && !spaceWasPressed)
    paused = !paused;

  if (nPressed && !nWasPressed)
    stepRequested = true;

  if (rPressed && !rWasPressed)
    resetRequested = true;

  spaceWasPressed = spacePressed;
  nWasPressed = nPressed;
  rWasPressed = rPressed;

  // Restrict zoom to a valid range.
  zoom = std::clamp(zoom, 1.0, 100.0);
}

void Renderer::handleMouse(Simulation &sim, double aspect) {
  bool pressed =
      glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

  double mouseX, mouseY;
  glfwGetCursorPos(window, &mouseX, &mouseY);

  int width, height;
  glfwGetWindowSize(window, &width, &height);

  if (width == 0 || height == 0)
    return;

  double x = (2.0 * mouseX / width - 1.0) * zoom * aspect;
  double y = (1.0 - 2.0 * mouseY / height) * zoom;

  GLdouble m[16];
  glGetDoublev(GL_MODELVIEW_MATRIX, m);

  if (pressed && !mouseWasPressed) {
    double bestDistance = 0.3;
    sim.grabbedParticle = -1;

    for (std::size_t i = 0; i < sim.particles.size(); ++i) {
      const auto &p = sim.particles[i];

      if (p.fixed)
        continue;

      double px =
          m[0] * p.position.x + m[4] * p.position.y + m[8] * p.position.z;

      double py =
          m[1] * p.position.x + m[5] * p.position.y + m[9] * p.position.z;

      double distance = std::hypot(px - x, py - y);

      if (distance < bestDistance) {
        bestDistance = distance;
        sim.grabbedParticle = static_cast<int>(i);

        grabDepth =
            m[2] * p.position.x + m[6] * p.position.y + m[10] * p.position.z;
      }
    }
  }

  if (pressed && sim.grabbedParticle >= 0) {
    sim.grabTarget = {m[0] * x + m[1] * y + m[2] * grabDepth,
                      m[4] * x + m[5] * y + m[6] * grabDepth,
                      m[8] * x + m[9] * y + m[10] * grabDepth};
  }

  if (!pressed) {
    sim.grabbedParticle = -1;
  }

  mouseWasPressed = pressed;
}

void Renderer::renderSphere(const Simulation &sim) {
  if (!sim.sphereCollisionEnabled)
    return;

  const int stacks = 32;
  const int slices = 48;
  const double pi = 3.141592653589793;

  Vec3 lightDirection = Vec3{0.5, 1.0, 1.0}.normalized();

  for (int i = 0; i < stacks; ++i) {
    double theta1 = pi * i / stacks;
    double theta2 = pi * (i + 1) / stacks;

    glBegin(GL_QUAD_STRIP);

    for (int j = 0; j <= slices; ++j) {
      double phi = 2.0 * pi * j / slices;

      for (double theta : {theta1, theta2}) {
        Vec3 normal{std::sin(theta) * std::cos(phi), std::cos(theta),
                    std::sin(theta) * std::sin(phi)};

        Vec3 position = sim.sphereCenter + normal * sim.sphereRadius;

        double diffuse = std::max(0.0, normal.dot(lightDirection));

        double brightness = 0.25 + 0.75 * diffuse;

        glColor3d(0.35 * brightness, 0.55 * brightness, 0.65 * brightness);

        glVertex3d(position.x, position.y, position.z);
      }
    }

    glEnd();
  }
}