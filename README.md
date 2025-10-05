# Particle Physics Simulation

Extended implementation of concepts from Physics Experiment course (Fall 2024, SNU).

A C++ particle physics engine with real-time collision detection and multiple simulation modes. ~5,800 lines of code demonstrating spatial partitioning, numerical integration, and fluid dynamics.

## Features

- **6 Physics Modes**: Gravity, attraction, repulsion, vortex, fluid (SPH), electromagnetic
- **Optimized Collision Detection**: QuadTree spatial partitioning (O(n log n))
- **Multiple Integrators**: Euler, Verlet, RK4
- **ASCII Visualization**: Real-time display in terminal

## Quick Start
```bash
# Compile
g++ -std=c++17 -O2 -o particle_sim main.cpp Particle.cpp QuadTree.cpp PhysicsEngine.cpp Simulation.cpp

# Run
./particle_sim
./particle_sim --particles 100 --mode vortex