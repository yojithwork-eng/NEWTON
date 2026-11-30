#include "newton/World.h"

#include <algorithm>
#include <cmath>

namespace newton {

// One fixed step. Order matters:
//   1. accumulate forces (gravity + anything the user applied)
//   2. integrate velocities and positions
//   3. find overlapping circle pairs (broad phase + narrow phase)
//   4. resolve them with impulses (several passes so stacks settle)
//   5. push overlapping bodies apart (positional correction)
//   6. clamp against the container walls
void World::step(double dt) {
    stats_ = StepStats{};
    contacts_.clear();

    applyForces();
    integrateAll(dt);

    if (config.broadPhase == BroadPhase::SpatialHash) detectSpatialHash();
    else detectBruteForce();

    for (int it = 0; it < config.solverIterations; ++it) resolveContacts();
    correctPositions();
    if (config.walls) resolveWalls();

    for (Body& b : bodies) b.force = {};
}

void World::applyForces() {
    for (Body& b : bodies) {
        if (!b.isStatic()) b.applyForce(config.gravity * b.mass);  // W = m g
    }
}

void World::integrateAll(double dt) {
    for (Body& b : bodies) integrate(b, dt, config.integrator);
}

// Brute force: test every unordered pair once -> n(n-1)/2 checks, O(n^2).
void World::detectBruteForce() {
    const int n = static_cast<int>(bodies.size());
    for (int i = 0; i < n; ++i)
        for (int j = i + 1; j < n; ++j) testPair(i, j);
}

// Placeholder until the optional spatial hash is added; same results, same cost.
void World::detectSpatialHash() { detectBruteForce(); }

// Narrow phase: two circles overlap when the distance between centres is less
// than the sum of radii. Compare squared distances to skip the sqrt for the
// (common) non-overlapping case.
void World::testPair(int i, int j) {
    ++stats_.collisionChecks;
    const Body& a = bodies[i];
    const Body& b = bodies[j];
    if (a.isStatic() && b.isStatic()) return;

    const Vec2 d = b.position - a.position;
    const double rSum = a.radius + b.radius;
    const double dist2 = d.lengthSquared();
    if (dist2 >= rSum * rSum) return;

    const double dist = std::sqrt(dist2);
    Contact c;
    c.a = i;
    c.b = j;
    // If the centres coincide exactly the normal is undefined; pick +y.
    c.normal = dist > 1e-9 ? d / dist : Vec2{0.0, 1.0};
    c.penetration = rSum - dist;
    contacts_.push_back(c);
    ++stats_.contacts;
}

// Impulse-based response along the contact normal n.
//
// Relative velocity along the normal:  vn = (vB - vA) . n
// vn > 0 means the bodies are already separating, so do nothing.
// Newton's restitution law says the separating speed after the impact is
// e times the approach speed:  vn' = -e * vn.
// Applying equal and opposite impulses  J = j n  to the two bodies
// (conservation of momentum) and solving for the scalar j gives
//     j = -(1 + e) vn / (1/mA + 1/mB)
void World::resolveContacts() {
    for (const Contact& c : contacts_) {
        Body& a = bodies[c.a];
        Body& b = bodies[c.b];
        const double invMassSum = a.invMass + b.invMass;
        if (invMassSum == 0.0) continue;

        const double vn = (b.velocity - a.velocity).dot(c.normal);
        if (vn > 0.0) continue;

        // Kill tiny bounces so resting stacks don't buzz forever.
        double e = std::min(a.restitution, b.restitution);
        if (-vn < config.restingSpeed) e = 0.0;

        const double j = -(1.0 + e) * vn / invMassSum;
        const Vec2 impulse = c.normal * j;
        a.applyImpulse(-impulse);
        b.applyImpulse(impulse);
    }
}

// Impulses fix velocities but bodies may still overlap (they moved a whole
// step before we noticed). Move them apart along the normal, split by inverse
// mass so heavy bodies move less. Only correct a percentage of the overlap
// beyond a small slop to avoid jitter (the "Baumgarte-style" linear projection).
void World::correctPositions() {
    for (const Contact& c : contacts_) {
        Body& a = bodies[c.a];
        Body& b = bodies[c.b];
        const double invMassSum = a.invMass + b.invMass;
        if (invMassSum == 0.0) continue;

        // Recompute the overlap: earlier corrections this step may have moved them.
        const Vec2 d = b.position - a.position;
        const double dist = d.length();
        const double pen = (a.radius + b.radius) - dist;
        if (pen <= config.penetrationSlop) continue;
        const Vec2 n = dist > 1e-9 ? d / dist : c.normal;

        const Vec2 correction = n * ((pen - config.penetrationSlop) / invMassSum * config.correctionPercent);
        a.position -= correction * a.invMass;
        b.position += correction * b.invMass;
    }
}

// Container walls: clamp the circle back inside and reflect the velocity
// component normal to the wall, scaled by the restitution coefficient.
void World::resolveWalls() {
    for (Body& b : bodies) {
        if (b.isStatic()) continue;
        auto bounce = [&](double& v) {
            const double out = -v * b.restitution;
            v = std::abs(out) < config.restingSpeed ? 0.0 : out;
            ++stats_.wallHits;
        };
        if (b.position.x - b.radius < config.minX) {
            b.position.x = config.minX + b.radius;
            if (b.velocity.x < 0.0) bounce(b.velocity.x);
        } else if (b.position.x + b.radius > config.maxX) {
            b.position.x = config.maxX - b.radius;
            if (b.velocity.x > 0.0) bounce(b.velocity.x);
        }
        if (b.position.y - b.radius < config.minY) {
            b.position.y = config.minY + b.radius;
            if (b.velocity.y < 0.0) bounce(b.velocity.y);
        } else if (b.position.y + b.radius > config.maxY) {
            b.position.y = config.maxY - b.radius;
            if (b.velocity.y > 0.0) bounce(b.velocity.y);
        }
    }
}

double World::totalKineticEnergy() const {
    double e = 0.0;
    for (const Body& b : bodies) e += b.kineticEnergy();
    return e;
}

double World::totalPotentialEnergy() const {
    double e = 0.0;
    for (const Body& b : bodies)
        if (!b.isStatic()) e += b.mass * (-config.gravity.y) * (b.position.y - config.minY);
    return e;
}

Vec2 World::totalMomentum() const {
    Vec2 p;
    for (const Body& b : bodies) p += b.momentum();
    return p;
}

} // namespace newton
