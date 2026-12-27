CXX = g++
CXXFLAGS = -O2 -std=c++17 -Wall -Wextra -pedantic -Iinclude
LDLIBS = -lglfw -lGL

SOURCES = src/Simulation.cpp src/ParticleEmitter.cpp

.PHONY: all run test clean

all: build/simulator

build/simulator: src/main.cpp src/Renderer.cpp $(SOURCES) $(wildcard include/*.hpp)
	mkdir -p build
	$(CXX) $(CXXFLAGS) src/main.cpp src/Renderer.cpp $(SOURCES) -o $@ $(LDLIBS)

build/test_simulation: tests/test_simulation.cpp $(SOURCES) $(wildcard include/*.hpp)
	mkdir -p build
	$(CXX) $(CXXFLAGS) tests/test_simulation.cpp $(SOURCES) -o $@

run: all
	./build/simulator

test: build/test_simulation
	./build/test_simulation

clean:
	rm -rf build