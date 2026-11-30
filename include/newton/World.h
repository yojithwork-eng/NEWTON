// World.h - owns all bodies and advances the simulation by fixed steps.
#pragma once

#include <cstdint>
#include <vector>

#include "newton/Body.h"
#include "newton/Integrator.h"

namespace newton {

enum class BroadPhase { BruteForce, SpatialHash };

inline const char* broadPhaseName(BroadPhase b) {
    return b == BroadPhase::BruteForce ? "Brute force O(n^2)" : "Spatial hash";
}

struct WorldConfig {
    Vec2 gravity{0.0, -9.81};          // m/s^2
    double minX = 0.0, minY = 0.0;     // axis-aligned container walls (m)
    double maxX = 11.0, maxY = 8.6;
    bool walls = true;
    Integrator integrator = Integrator::SemiImplicitEuler;
    BroadPhase broadPhase = BroadPhase::BruteForce;
    int solverIterations = 4;          // velocity passes over the contact list
    double correctionPercent = 0.8;    // fraction of penetration removed per step
    double penetrationSlop = 0.001;    // m, overlap allowed before correcting
    double restingSpeed = 0.05;        // m/s, below this bounces are killed (stops jitter)
};

// Per-step counters, reset at the start of every step().
struct StepStats {
    std::uint64_t collisionChecks = 0;  // narrow-phase circle-circle tests performed
    std::uint64_t contacts = 0;         // overlapping pairs found
    std::uint64_t wallHits = 0;         // boundary collisions
};

struct Contact {
    int a = 0, b = 0;      // body indices
    Vec2 normal;           // unit vector from a to b
    double penetration = 0.0;
};

class World {
public:
    WorldConfig config;
    std::vector<Body> bodies;

    World() = default;
    explicit World(const WorldConfig& cfg) : config(cfg) {}

    int addBody(const Body& b) {
        bodies.push_back(b);
        return static_cast<int>(bodies.size()) - 1;
    }
    void clear() { bodies.clear(); }

    // Advance the simulation by exactly dt seconds.
    void step(double dt);

    const StepStats& lastStats() const { return stats_; }
    const std::vector<Contact>& lastContacts() const { return contacts_; }

    // Diagnostics
    double totalKineticEnergy() const;
    double totalPotentialEnergy() const;   // relative to y = minY
    Vec2 totalMomentum() const;

private:
    void applyForces();
    void integrateAll(double dt);
    void detectBruteForce();
    void detectSpatialHash();
    void testPair(int i, int j);
    void resolveContacts();
    void correctPositions();
    void resolveWalls();

    StepStats stats_;
    std::vector<Contact> contacts_;

    // Spatial hash scratch buffers, reused between steps to avoid allocations.
    std::vector<int> cellStart_, cellBodies_, bodyCell_, scratchFill_;
};

} // namespace newton
