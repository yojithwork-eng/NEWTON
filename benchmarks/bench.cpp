// Headless physics benchmark. No window, no rendering: only World::step() is timed.
//
// For each object count and broad-phase method:
//   - build the same scene from a fixed random seed
//   - run warm-up steps (let bodies fall and pile up, so we measure a
//     realistic mix of free flight and resting contacts)
//   - time each measured step with std::chrono::steady_clock
//   - report mean, median, 95th percentile, checks and contacts per step
//
// Usage: newton_bench [output.csv] [measured_steps]
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <numeric>
#include <string>
#include <vector>

#include "newton/Scenarios.h"
#include "newton/World.h"

using namespace newton;

namespace {

struct Result {
    int bodies = 0;
    BroadPhase method{};
    double meanMs = 0, medianMs = 0, p95Ms = 0, maxMs = 0;
    double checksPerStep = 0, contactsPerStep = 0;
    double stepsPerSec = 0, bodyStepsPerSec = 0;
};

double percentile(std::vector<double> v, double p) {
    std::sort(v.begin(), v.end());
    const std::size_t idx = static_cast<std::size_t>(p * (v.size() - 1) + 0.5);
    return v[std::min(idx, v.size() - 1)];
}

Result runOne(int count, BroadPhase method, int warmup, int measured, std::uint32_t seed) {
    WorldConfig cfg;
    cfg.broadPhase = method;
    // Larger box for large counts so bodies fit and the density stays sane.
    const double scale = std::max(1.0, std::sqrt(count / 250.0));
    cfg.maxX = 11.0 * scale;
    cfg.maxY = 8.6 * scale;
    World world(cfg);
    spawnRandomBodies(world, count, 0.6, seed);

    const double dt = 1.0 / 120.0;
    for (int i = 0; i < warmup; ++i) world.step(dt);

    std::vector<double> times;
    times.reserve(measured);
    std::uint64_t checks = 0, contacts = 0;
    for (int i = 0; i < measured; ++i) {
        const auto t0 = std::chrono::steady_clock::now();
        world.step(dt);
        const auto t1 = std::chrono::steady_clock::now();
        times.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        checks += world.lastStats().collisionChecks;
        contacts += world.lastStats().contacts;
    }

    Result r;
    r.bodies = count;
    r.method = method;
    const double total = std::accumulate(times.begin(), times.end(), 0.0);
    r.meanMs = total / measured;
    r.medianMs = percentile(times, 0.5);
    r.p95Ms = percentile(times, 0.95);
    r.maxMs = *std::max_element(times.begin(), times.end());
    r.checksPerStep = static_cast<double>(checks) / measured;
    r.contactsPerStep = static_cast<double>(contacts) / measured;
    r.stepsPerSec = 1000.0 / r.meanMs;
    r.bodyStepsPerSec = r.stepsPerSec * count;
    return r;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outPath = argc > 1 ? argv[1] : "results/benchmark_results.csv";
    const int measured = argc > 2 ? std::atoi(argv[2]) : 1000;
    const int warmup = 240;
    const std::uint32_t seed = 42;
    const std::vector<int> counts = {50, 100, 250, 500, 1000, 2000};

#if defined(__clang__)
    const char* compiler = "clang " __clang_version__;
#elif defined(__GNUC__)
    const char* compiler = "GCC " __VERSION__;
#elif defined(_MSC_VER)
    const char* compiler = "MSVC";
#else
    const char* compiler = "unknown";
#endif
#ifdef NDEBUG
    const char* build = "Release (optimised, NDEBUG)";
#else
    const char* build = "Debug / unoptimised";
#endif

    std::printf("NEWTON physics benchmark\n");
    std::printf("compiler: %s | build: %s | dt = 1/120 s | seed = %u | warm-up = %d | measured = %d steps\n",
                compiler, build, seed, warmup, measured);
    std::printf("solver iterations = %d, single-threaded, timing World::step() only\n\n", WorldConfig{}.solverIterations);

    FILE* csv = std::fopen(outPath.c_str(), "w");
    if (!csv) {
        std::fprintf(stderr, "Could not open %s\n", outPath.c_str());
        return 1;
    }
    std::fprintf(csv, "bodies,broad_phase,mean_step_ms,median_step_ms,p95_step_ms,max_step_ms,"
                      "collision_checks_per_step,contacts_per_step,steps_per_sec,body_steps_per_sec,"
                      "seed,warmup_steps,measured_steps,dt_s,compiler,build\n");

    std::printf("%7s  %-20s %10s %10s %10s %14s %10s %12s\n", "bodies", "broad phase", "mean ms", "p95 ms", "max ms",
                "checks/step", "contacts", "steps/s");
    for (int n : counts) {
        for (BroadPhase m : {BroadPhase::BruteForce, BroadPhase::SpatialHash}) {
            const Result r = runOne(n, m, warmup, measured, seed);
            std::printf("%7d  %-20s %10.4f %10.4f %10.4f %14.0f %10.1f %12.0f\n", r.bodies, broadPhaseName(m), r.meanMs,
                        r.p95Ms, r.maxMs, r.checksPerStep, r.contactsPerStep, r.stepsPerSec);
            std::fprintf(csv, "%d,%s,%.6f,%.6f,%.6f,%.6f,%.1f,%.1f,%.1f,%.0f,%u,%d,%d,%.6f,\"%s\",%s\n", r.bodies,
                         m == BroadPhase::BruteForce ? "brute_force" : "spatial_hash", r.meanMs, r.medianMs, r.p95Ms,
                         r.maxMs, r.checksPerStep, r.contactsPerStep, r.stepsPerSec, r.bodyStepsPerSec, seed, warmup,
                         measured, 1.0 / 120.0, compiler, build);
        }
    }
    std::fclose(csv);
    std::printf("\nWrote %s\n", outPath.c_str());
    return 0;
}
