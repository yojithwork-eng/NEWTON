#include "newton/Scenarios.h"

#include <algorithm>
#include <cmath>
#include <random>

namespace newton {

const char* scenarioName(Scenario s) {
    switch (s) {
        case Scenario::Rain:      return "Random rain";
        case Scenario::Pyramid:   return "Pyramid (static base)";
        case Scenario::Cradle:    return "Newton's cradle";
        case Scenario::Billiards: return "Billiards break";
        case Scenario::MassRatio: return "Mass ratio (heavy vs light)";
        default:                  return "?";
    }
}

void spawnRandomBodies(World& world, int count, double restitution, std::uint32_t seed) {
    // std::mt19937 is a fixed, well-specified algorithm, so the same seed gives
    // the same sequence on every platform. (The *distributions* may differ
    // between standard libraries, so results are repeatable per toolchain.)
    std::mt19937 rng(seed);
    const WorldConfig& c = world.config;
    std::uniform_real_distribution<double> radius(0.08, 0.2);
    std::uniform_real_distribution<double> speed(-2.0, 2.0);

    // Place on a jittered grid so bodies start (nearly) non-overlapping.
    const double cell = 0.42;
    const int cols = std::max(1, static_cast<int>((c.maxX - c.minX) / cell));
    std::uniform_real_distribution<double> jitter(-0.02, 0.02);
    for (int i = 0; i < count; ++i) {
        const int col = i % cols;
        const int row = i / cols;
        const double r = radius(rng);
        Vec2 p{c.minX + cell * (col + 0.5) + jitter(rng), c.maxY - cell * (row + 0.5) + jitter(rng)};
        const double mass = 3.14159265358979 * r * r * 100.0;  // area * density
        world.addBody(makeBody(p, r, mass, restitution, {speed(rng), speed(rng)}));
    }
}

void loadScenario(World& world, Scenario s, double restitution, std::uint32_t seed) {
    world.clear();
    const WorldConfig& c = world.config;
    const double midX = 0.5 * (c.minX + c.maxX);

    switch (s) {
        case Scenario::Rain:
            spawnRandomBodies(world, 150, restitution, seed);
            break;

        case Scenario::Pyramid: {
            const double r = 0.25;
            const int base = 10;
            for (int row = 0; row < base; ++row) {
                const int n = base - row;
                const double y = c.minY + r + row * (2.0 * r * 0.866 + 0.001);  // sqrt(3)/2 packing
                const double x0 = midX - (n - 1) * r;
                for (int k = 0; k < n; ++k) {
                    // Frictionless circles on a flat floor would just slide apart,
                    // so the bottom row is static: the rest sit in its pockets.
                    const Vec2 p{x0 + 2.0 * r * k, y};
                    world.addBody(row == 0 ? makeStaticBody(p, r, restitution) : makeBody(p, r, 1.0, restitution));
                }
            }
            break;
        }

        case Scenario::Cradle: {
            // Equal masses in a touching row; the left one hits at speed.
            const double r = 0.3;
            const double y = c.minY + r;
            for (int k = 0; k < 5; ++k)
                world.addBody(makeBody({midX + 2.0 * r * k, y}, r, 1.0, 1.0));
            world.addBody(makeBody({midX - 3.0, y}, r, 1.0, 1.0, {6.0, 0.0}));
            break;
        }

        case Scenario::Billiards: {
            const double r = 0.2;
            const double apexX = midX + 1.5;
            const double y0 = 0.5 * (c.minY + c.maxY);
            for (int row = 0; row < 5; ++row)
                for (int k = 0; k <= row; ++k)
                    world.addBody(makeBody({apexX + row * 2.0 * r * 0.866, y0 + (k - row * 0.5) * 2.0 * r},
                                           r, 1.0, restitution));
            world.addBody(makeBody({c.minX + 1.0, y0}, r, 1.0, restitution, {12.0, 0.0}));
            break;
        }

        case Scenario::MassRatio: {
            // Light ball stacked on a heavy one (100x) and dropped: the classic
            // "stacked ball drop" shows momentum transfer to the light ball.
            const double y = c.minY + 3.0;
            world.addBody(makeBody({midX, y}, 0.5, 100.0, restitution));
            world.addBody(makeBody({midX, y + 0.5 + 0.15 + 0.01}, 0.15, 1.0, restitution));
            world.addBody(makeBody({midX - 3.0, c.minY + 0.5}, 0.5, 100.0, restitution));
            world.addBody(makeBody({midX - 1.0, c.minY + 0.15}, 0.15, 1.0, restitution, {-3.0, 0.0}));
            break;
        }

        default:
            break;
    }
}

} // namespace newton
