#include "Renderer.hpp"
#include <stdexcept>
#include <algorithm>
#include <cmath>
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
    window = glfwCreateWindow(
        width, height, "Physics Simulator", nullptr, nullptr
    );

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

bool Renderer::shouldClose() const {
    return glfwWindowShouldClose(window);
}


// ---------------------------------------------------------
// Cloth surface rendering – Smooth Shading
// ---------------------------------------------------------

void Renderer::renderSurface(const Simulation& sim) {

    // Calculate area-weighted vertex normals.
    std::vector<Vec3> normals(
        sim.particles.size(), Vec3{0.0, 0.0, 0.0}
    );

    for (const auto& t : sim.triangles) {
        const auto& a = sim.particles[t.a].position;
        const auto& b = sim.particles[t.b].position;
        const auto& c = sim.particles[t.c].position;

        Vec3 normal = (b - a).cross(c - a);

        normals[t.a] = normals[t.a] + normal;
        normals[t.b] = normals[t.b] + normal;
        normals[t.c] = normals[t.c] + normal;
    }

    for (auto& normal : normals) {
        normal = normal.normalized();
    }

    // Configure the light direction.
    Vec3 lightDirection = Vec3{0.5, 1.0, 1.0}.normalized();

    glShadeModel(GL_SMOOTH);
    glBegin(GL_TRIANGLES);

    for (const auto& t : sim.triangles) {
        for (std::size_t i : {t.a, t.b, t.c}) {
            const auto& p = sim.particles[i].position;
            const auto& normal = normals[i];

            // Combine ambient and two-sided diffuse lighting.
            double diffuse = std::abs(normal.dot(lightDirection));
            double brightness = 0.25 + 0.75 * diffuse;

            glColor3d(
                0.85 * brightness,
                0.55 * brightness,
                0.75 * brightness
            );

            glVertex3d(p.x, p.y, p.z);
        }
    }

    glEnd();
}

// ---------------------------------------------------------
// Spring visualization
// ---------------------------------------------------------

void Renderer::renderSprings(const Simulation& sim) {

    glLineWidth(2.0f);
    glColor3f(0.7f, 0.7f, 0.7f);

    glBegin(GL_LINES);

    // Connect the current positions of spring endpoints.
    for (const auto& s : sim.springs) {
        const auto& a = sim.particles[s.particleA];
        const auto& b = sim.particles[s.particleB];

        glVertex3d(a.position.x, a.position.y, a.position.z);
        glVertex3d(b.position.x, b.position.y, b.position.z);
    }

    glEnd();
}

// ---------------------------------------------------------
// Particle visualization
// ---------------------------------------------------------

void Renderer::renderParticles(const Simulation& sim) {

    // Draw each particle with its individual size and color.
    for (const auto& p : sim.particles) {
        glPointSize(static_cast<float>(p.size));
        glColor4d(p.color.x, p.color.y, p.color.z, 1.0);

        glBegin(GL_POINTS);

        glVertex3d(
            p.position.x,
            p.position.y,
            p.position.z
        );

        glEnd();
    }
}

// ---------------------------------------------------------
// Scene rendering
// ---------------------------------------------------------
void Renderer::render(const Simulation& sim) {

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

    glOrtho(
        -zoom * aspect, zoom * aspect,
        -zoom, zoom,
        -50.0, 50.0
    );

    // -----------------------------------------------------
    // Camera configuration
    // -----------------------------------------------------

    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();

    glRotated(cameraPitch, 1.0, 0.0, 0.0);
    glRotated(cameraYaw, 0.0, 1.0, 0.0);

    // -----------------------------------------------------
    // Ground visualization
    // -----------------------------------------------------

    if (sim.collisionsEnabled) {
        glLineWidth(2.0f);
        glColor3f(0.5f, 0.5f, 0.5f);

        double y = sim.groundHeight;

        glBegin(GL_LINES);
        glVertex3d(-10.0, y, 0.0);
        glVertex3d(10.0, y, 0.0);
        glEnd();
    }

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

    glfwSwapBuffers(window);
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

    // Restrict zoom to a valid range.
    zoom = std::clamp(zoom, 1.0, 100.0);
}