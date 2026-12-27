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
    void render(Simulation& sim);
    void renderSurface(const Simulation& sim);
    void renderSprings(const Simulation& sim);
    void renderParticles(const Simulation& sim);
    bool paused = false;
    bool stepRequested = false;
    bool resetRequested = false;
private:
    GLFWwindow* window = nullptr;
    double cameraPitch = 15.0;
    double cameraYaw = -25.0;
    double zoom = 10.0;
    RenderMode renderMode = RenderMode::Surface;
    bool spaceWasPressed = false;
    bool nWasPressed = false;
    bool rWasPressed = false;

    void handleInput();
    bool mouseWasPressed = false;
    double grabDepth = 0.0;

    void handleMouse(Simulation& sim, double aspect);
    void renderSphere(const Simulation& sim);

};