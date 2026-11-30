// Scenarios.h - preset scenes shared by the sandbox and the benchmark.
#pragma once

#include <cstdint>

#include "newton/World.h"

namespace newton {

enum class Scenario { Rain, Pyramid, Cradle, Billiards, MassRatio, Count };

const char* scenarioName(Scenario s);

// Clears the world's bodies and fills it with the scene. Gravity, walls and
// integrator settings in world.config are left alone.
void loadScenario(World& world, Scenario s, double restitution, std::uint32_t seed = 42);

// N random non-overlapping-ish circles, deterministic for a given seed.
void spawnRandomBodies(World& world, int count, double restitution, std::uint32_t seed);

} // namespace newton
