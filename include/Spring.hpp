#pragma once
#include <cstddef>

struct Spring {
    std::size_t particleA;
    std::size_t particleB;

    double restLength = 1.0;
    double stiffness = 50.0;
    double damping = 10.0;
};