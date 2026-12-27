#pragma once

#include <GLFW/glfw3.h>
#include "Simulation.hpp"

enum class RenderMode {
    Surface,
    Wireframe,
    Particles,
    Combined
};

class Renderer {
public:
    Renderer(int width, int height);
    ~Renderer();

    bool shouldClose() const;
    void render(const Simulation& sim);
    void renderSurface(const Simulation& sim);
    void renderSprings(const Simulation& sim);
    void renderParticles(const Simulation& sim);
private:
    GLFWwindow* window = nullptr;
    double cameraPitch = 15.0;
    double cameraYaw = -25.0;
    double zoom = 10.0;
    RenderMode renderMode = RenderMode::Surface;

    void handleInput();

};