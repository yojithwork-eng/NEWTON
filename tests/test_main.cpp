// Lightweight test runner: no framework, just CHECK macros and a registry.
// Registered with CTest in CMakeLists.txt; returns non-zero on any failure.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <vector>

#include "newton/Integrator.h"
#include "newton/Scenarios.h"
#include "newton/Vec2.h"
#include "newton/World.h"

using namespace newton;

namespace {

int g_failures = 0;
int g_checks = 0;

// A macro (not a function) so we can print the failing expression text (#cond)
// and the file/line where it happened.
#define CHECK(cond)                                                                 \
    do {                                                                            \
        ++g_checks;                                                                 \
        if (!(cond)) {                                                              \
            ++g_failures;                                                           \
            std::printf("    FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond);         \
        }                                                                           \
    } while (0)

#define CHECK_NEAR(a, b, tol)                                                       \
    do {                                                                            \
        ++g_checks;                                                                 \
        const double va_ = (a), vb_ = (b);                                          \
        if (!(std::abs(va_ - vb_) <= (tol))) {                                      \
            ++g_failures;                                                           \
            std::printf("    FAIL %s:%d  %s = %.9g, expected %.9g (tol %.3g)\n",    \
                        __FILE__, __LINE__, #a, va_, vb_, (double)(tol));           \
        }                                                                           \
    } while (0)

struct TestCase {
    std::string name;
    std::function<void()> fn;
};
std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}
struct Registrar {
    Registrar(const char* n, std::function<void()> f) { registry().push_back({n, std::move(f)}); }
};
#define TEST(name)                                     \
    static void name();                                \
    static Registrar reg_##name(#name, name);          \
    static void name()

// A world with no gravity and no walls, for isolated collision tests.
World isolatedWorld() {
    WorldConfig cfg;
    cfg.gravity = {0.0, 0.0};
    cfg.walls = false;
    return World(cfg);
}

// ---------------------------------------------------------------- Vec2
TEST(vec2_arithmetic) {
    Vec2 a{1, 2}, b{3, -4};
    Vec2 s = a + b, d = a - b, m = a * 2.0, m2 = 2.0 * a, q = b / 2.0;
    CHECK(s.x == 4 && s.y == -2);
    CHECK(d.x == -2 && d.y == 6);
    CHECK(m.x == 2 && m.y == 4 && m2.x == 2 && m2.y == 4);
    CHECK(q.x == 1.5 && q.y == -2);
    Vec2 c = a;
    c += b;
    c -= a;
    CHECK(c.x == 3 && c.y == -4);
}

TEST(vec2_length_dot_normalize_distance) {
    Vec2 v{3, 4};
    CHECK_NEAR(v.length(), 5.0, 1e-12);
    CHECK_NEAR(v.lengthSquared(), 25.0, 1e-12);
    Vec2 n = v.normalized();
    CHECK_NEAR(n.length(), 1.0, 1e-12);
    CHECK_NEAR(n.x, 0.6, 1e-12);
    CHECK_NEAR(Vec2(1, 0).dot(Vec2(0, 1)), 0.0, 1e-12);   // perpendicular
    CHECK_NEAR(Vec2(2, 3).dot(Vec2(4, 5)), 23.0, 1e-12);
    CHECK_NEAR(distance(Vec2{1, 1}, Vec2{4, 5}), 5.0, 1e-12);
    Vec2 z = Vec2{}.normalized();                          // no NaN for zero vector
    CHECK(z.x == 0.0 && z.y == 0.0);
}

// ---------------------------------------------------------------- Collisions
TEST(equal_mass_elastic_head_on_swaps_velocities) {
    World w = isolatedWorld();
    // Just touching (tiny overlap) so the collision happens on the first step.
    w.addBody(makeBody({0.0, 0.0}, 0.5, 1.0, 1.0, {2.0, 0.0}));
    w.addBody(makeBody({0.999, 0.0}, 0.5, 1.0, 1.0, {0.0, 0.0}));
    w.step(1.0 / 120.0);
    CHECK_NEAR(w.bodies[0].velocity.x, 0.0, 1e-9);
    CHECK_NEAR(w.bodies[1].velocity.x, 2.0, 1e-9);
    CHECK_NEAR(w.totalKineticEnergy(), 2.0, 1e-9);   // 0.5 * 1 * 2^2, conserved for e = 1
}

TEST(momentum_conserved_in_oblique_unequal_mass_collision) {
    World w = isolatedWorld();
    w.addBody(makeBody({0.0, 0.0}, 0.3, 2.0, 0.5, {3.0, 1.0}));
    w.addBody(makeBody({0.55, 0.2}, 0.3, 5.0, 0.5, {-1.0, 0.0}));
    const Vec2 p0 = w.totalMomentum();
    const double ke0 = w.totalKineticEnergy();
    for (int i = 0; i < 60; ++i) w.step(1.0 / 120.0);
    CHECK(w.lastStats().collisionChecks == 1);
    const Vec2 p1 = w.totalMomentum();
    CHECK_NEAR(p1.x, p0.x, 1e-9);
    CHECK_NEAR(p1.y, p0.y, 1e-9);
    CHECK(w.totalKineticEnergy() < ke0);          // e < 1 must lose energy
}

TEST(boundary_collision_reflects_with_restitution) {
    WorldConfig cfg;
    cfg.gravity = {0.0, 0.0};
    World w(cfg);
    // Moving left into the x = 0 wall at 4 m/s with e = 0.5.
    w.addBody(makeBody({0.26, 4.0}, 0.25, 1.0, 0.5, {-4.0, 0.0}));
    w.step(1.0 / 120.0);
    CHECK_NEAR(w.bodies[0].velocity.x, 2.0, 1e-12);
    CHECK(w.bodies[0].position.x >= cfg.minX + 0.25 - 1e-12);
    CHECK(w.lastStats().wallHits == 1);
}

TEST(bodies_stay_inside_container) {
    WorldConfig cfg;
    World w(cfg);
    spawnRandomBodies(w, 200, 0.7, 7);
    for (int i = 0; i < 1200; ++i) w.step(1.0 / 120.0);
    for (const Body& b : w.bodies) {
        CHECK(b.position.x - b.radius >= cfg.minX - 1e-9);
        CHECK(b.position.x + b.radius <= cfg.maxX + 1e-9);
        CHECK(b.position.y - b.radius >= cfg.minY - 1e-9);
        CHECK(b.position.y + b.radius <= cfg.maxY + 1e-9);
        CHECK(std::isfinite(b.velocity.x) && std::isfinite(b.velocity.y));
    }
}

TEST(stationary_bodies_remain_stationary) {
    World w = isolatedWorld();
    w.addBody(makeBody({0.0, 0.0}, 0.3, 1.0));
    w.addBody(makeBody({2.0, 0.0}, 0.3, 1.0));
    for (int i = 0; i < 1000; ++i) w.step(1.0 / 120.0);
    CHECK(w.bodies[0].position.x == 0.0 && w.bodies[0].position.y == 0.0);
    CHECK(w.bodies[1].velocity.x == 0.0 && w.bodies[1].velocity.y == 0.0);
}

TEST(static_body_is_immovable_and_bounces_others) {
    World w = isolatedWorld();
    w.addBody(makeStaticBody({0.0, 0.0}, 0.5, 1.0));
    w.addBody(makeBody({0.999, 0.0}, 0.5, 1.0, 1.0, {-3.0, 0.0}));
    w.step(1.0 / 120.0);
    CHECK(w.bodies[0].position.x == 0.0 && w.bodies[0].velocity.x == 0.0);
    CHECK_NEAR(w.bodies[1].velocity.x, 3.0, 1e-9);
}

TEST(resting_body_on_floor_settles) {
    WorldConfig cfg;
    World w(cfg);
    w.addBody(makeBody({5.0, 3.0}, 0.25, 1.0, 0.6));
    for (int i = 0; i < 120 * 10; ++i) w.step(1.0 / 120.0);
    CHECK_NEAR(w.bodies[0].position.y, 0.25, 2e-3);
    CHECK(std::abs(w.bodies[0].velocity.y) < 0.1);
}

TEST(overlap_correction_separates_bodies) {
    World w = isolatedWorld();
    // Heavily overlapping, both at rest: impulses do nothing (vn = 0), so only
    // positional correction can separate them.
    w.addBody(makeBody({0.0, 0.0}, 0.5, 1.0, 0.5));
    w.addBody(makeBody({0.4, 0.0}, 0.5, 3.0, 0.5));
    const double comBefore = (w.bodies[0].position.x * 1.0 + w.bodies[1].position.x * 3.0) / 4.0;
    for (int i = 0; i < 30; ++i) w.step(1.0 / 120.0);
    const double gap = distance(w.bodies[0].position, w.bodies[1].position) - 1.0;
    CHECK(gap > -0.002);  // within slop
    // Correction is split by inverse mass, so the centre of mass doesn't move.
    const double comAfter = (w.bodies[0].position.x * 1.0 + w.bodies[1].position.x * 3.0) / 4.0;
    CHECK_NEAR(comAfter, comBefore, 1e-9);
}

TEST(spatial_hash_matches_brute_force) {
    WorldConfig cfg;
    World a(cfg), b(cfg);
    b.config.broadPhase = BroadPhase::SpatialHash;
    spawnRandomBodies(a, 300, 0.6, 99);
    spawnRandomBodies(b, 300, 0.6, 99);
    std::uint64_t contactsA = 0, contactsB = 0;
    for (int i = 0; i < 240; ++i) {
        a.step(1.0 / 120.0);
        b.step(1.0 / 120.0);
        contactsA += a.lastStats().contacts;
        contactsB += b.lastStats().contacts;
    }
    CHECK(contactsA == contactsB);
    CHECK(contactsA > 0);
    double maxDiff = 0.0;
    for (std::size_t i = 0; i < a.bodies.size(); ++i)
        maxDiff = std::max(maxDiff, distance(a.bodies[i].position, b.bodies[i].position));
    // Contacts are sorted into brute-force order, so the runs are bit-identical.
    CHECK(maxDiff == 0.0);
    // ...while the hash performs far fewer narrow-phase checks.
    CHECK(b.lastStats().collisionChecks < a.lastStats().collisionChecks / 5);
}

// ---------------------------------------------------------------- Integration
TEST(free_fall_matches_analytic_solution) {
    // y(t) = y0 - g t^2 / 2. Both Euler variants are first order, so their
    // error should shrink roughly in proportion to dt.
    const double g = 9.81, T = 1.0;
    auto fall = [&](Integrator m, double dt) {
        Body b = makeBody({0.0, 0.0}, 0.1, 1.0);
        const int steps = static_cast<int>(std::lround(T / dt));
        for (int i = 0; i < steps; ++i) {
            b.force = {0.0, -g * b.mass};
            integrate(b, dt, m);
        }
        return b.position.y;
    };
    const double exact = -0.5 * g * T * T;
    for (Integrator m : {Integrator::ExplicitEuler, Integrator::SemiImplicitEuler}) {
        const double e1 = std::abs(fall(m, 0.01) - exact);
        const double e2 = std::abs(fall(m, 0.005) - exact);
        CHECK(e1 < 0.06);
        CHECK_NEAR(e1 / e2, 2.0, 0.05);   // halving dt halves the error -> first order
    }
    // For constant acceleration the exact errors are known in closed form:
    // explicit Euler undershoots by g*T*dt/2, semi-implicit overshoots by the same.
    CHECK_NEAR(fall(Integrator::ExplicitEuler, 0.01) - exact, 0.5 * g * T * 0.01, 1e-9);
    CHECK_NEAR(fall(Integrator::SemiImplicitEuler, 0.01) - exact, -0.5 * g * T * 0.01, 1e-9);
}

TEST(oscillator_energy_explicit_grows_semi_implicit_bounded) {
    // x'' = -(k/m) x. Exact energy is constant: E = k x0^2 / 2.
    const double k = 4.0, m = 1.0, dt = 0.01, x0 = 1.0;
    const double E0 = 0.5 * k * x0 * x0;
    auto run = [&](Integrator method, double& maxRelDev) {
        Body b = makeBody({x0, 0.0}, 0.1, m);
        maxRelDev = 0.0;
        for (int i = 0; i < 10000; ++i) {
            b.force = {-k * b.position.x, 0.0};
            integrate(b, dt, method);
            const double E = 0.5 * m * b.velocity.x * b.velocity.x + 0.5 * k * b.position.x * b.position.x;
            maxRelDev = std::max(maxRelDev, std::abs(E - E0) / E0);
        }
        return 0.5 * m * b.velocity.x * b.velocity.x + 0.5 * k * b.position.x * b.position.x;
    };
    double devExplicit = 0.0, devSemi = 0.0;
    const double eExplicit = run(Integrator::ExplicitEuler, devExplicit);
    run(Integrator::SemiImplicitEuler, devSemi);
    // Theory: explicit Euler multiplies E by (1 + w^2 dt^2) each step.
    const double w2dt2 = (k / m) * dt * dt;
    CHECK_NEAR(eExplicit / E0, std::pow(1.0 + w2dt2, 10000), 1e-6 * std::pow(1.0 + w2dt2, 10000));
    // Semi-implicit Euler's energy error stays bounded, on the order of w dt.
    CHECK(devSemi < std::sqrt(k / m) * dt * 1.5);
    CHECK(devExplicit > 1.0);
}

} // namespace

int main() {
    std::printf("NEWTON test suite\n");
    for (const TestCase& t : registry()) {
        const int before = g_failures;
        t.fn();
        std::printf("  [%s] %s\n", g_failures == before ? "PASS" : "FAIL", t.name.c_str());
    }
    std::printf("%d checks, %d failures\n", g_checks, g_failures);
    return g_failures == 0 ? 0 : 1;
}
