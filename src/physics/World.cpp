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

// Spatial hash (uniform grid) broad phase.
//
// Idea: overlay a grid whose cell size is at least the largest diameter. Two
// circles can only touch if their centres are in the same or adjacent cells,
// so each body is tested only against the 3x3 block of cells around it
// instead of against every other body. For roughly uniform density this makes
// the number of narrow-phase checks O(n) instead of O(n^2).
//
// Implementation: a "counting sort" grid rather than std::unordered_map.
//   1. compute each body's cell index
//   2. count bodies per cell, prefix-sum the counts -> cellStart_
//   3. scatter body indices into one flat array, grouped by cell
// Everything lives in flat std::vectors reused between steps: no per-step
// allocations and cache-friendly iteration.
void World::detectSpatialHash() {
    const int n = static_cast<int>(bodies.size());
    if (n < 2) return;

    double maxR = 0.0;
    double loX = bodies[0].position.x, hiX = loX, loY = bodies[0].position.y, hiY = loY;
    for (const Body& b : bodies) {
        maxR = std::max(maxR, b.radius);
        loX = std::min(loX, b.position.x); hiX = std::max(hiX, b.position.x);
        loY = std::min(loY, b.position.y); hiY = std::max(hiY, b.position.y);
    }
    double cell = std::max(2.0 * maxR, 1e-6);
    // Keep the grid a sane size even if a body has flown far away.
    const double maxCells = 4096.0;
    cell = std::max({cell, (hiX - loX) / maxCells, (hiY - loY) / maxCells});
    const int cols = static_cast<int>((hiX - loX) / cell) + 1;
    const int rows = static_cast<int>((hiY - loY) / cell) + 1;
    const int cells = cols * rows;

    auto cellX = [&](double x) { return std::min(cols - 1, static_cast<int>((x - loX) / cell)); };
    auto cellY = [&](double y) { return std::min(rows - 1, static_cast<int>((y - loY) / cell)); };

    bodyCell_.resize(n);
    cellStart_.assign(cells + 1, 0);
    for (int i = 0; i < n; ++i) {
        bodyCell_[i] = cellY(bodies[i].position.y) * cols + cellX(bodies[i].position.x);
        ++cellStart_[bodyCell_[i] + 1];
    }
    for (int c = 0; c < cells; ++c) cellStart_[c + 1] += cellStart_[c];   // prefix sum
    cellBodies_.resize(n);
    std::vector<int>& fill = scratchFill_;
    fill.assign(cellStart_.begin(), cellStart_.end() - 1);
    for (int i = 0; i < n; ++i) cellBodies_[fill[bodyCell_[i]]++] = i;

    for (int i = 0; i < n; ++i) {
        const int cx = bodyCell_[i] % cols, cy = bodyCell_[i] / cols;
        for (int y = std::max(0, cy - 1); y <= std::min(rows - 1, cy + 1); ++y) {
            for (int x = std::max(0, cx - 1); x <= std::min(cols - 1, cx + 1); ++x) {
                const int c = y * cols + x;
                for (int k = cellStart_[c]; k < cellStart_[c + 1]; ++k) {
                    const int j = cellBodies_[k];
                    if (j > i) testPair(i, j);   // each unordered pair exactly once
                }
            }
        }
    }

    // Sort contacts into the same (a, b) order brute force produces. The
    // sequential impulse solver is order-dependent, so this makes both broad
    // phases give bit-identical simulations (verified by a unit test).
    std::sort(contacts_.begin(), contacts_.end(),
              [](const Contact& p, const Contact& q) { return p.a != q.a ? p.a < q.a : p.b < q.b; });
}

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
