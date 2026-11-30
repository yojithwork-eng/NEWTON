// Undamped harmonic oscillator experiment: explicit vs semi-implicit Euler.
//
// System: mass m on a spring k, no damping.  m x'' = -k x
// Exact solution (x(0) = A, v(0) = 0):  x(t) = A cos(w t),  w = sqrt(k / m)
// Exact energy: E = (1/2) m v^2 + (1/2) k x^2 = (1/2) k A^2, constant forever.
//
// We integrate with the same integrate() function the World uses and record
// position error and energy drift for several time steps.
//
// Output:
//   results/oscillator_summary.csv     one row per (method, dt)
//   results/oscillator_timeseries.csv  energy + position over time for dt = 0.05
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "newton/Integrator.h"

using namespace newton;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct RunResult {
    double maxAbsPosError = 0.0;
    double rmsPosError = 0.0;
    double finalEnergyRatio = 0.0;  // E(T) / E0
    double maxEnergyDev = 0.0;      // max |E - E0| / E0
};

RunResult run(Integrator method, double k, double m, double A, double dt, double T, FILE* series) {
    const double w = std::sqrt(k / m);
    const double E0 = 0.5 * k * A * A;
    Body b = makeBody({A, 0.0}, 0.1, m);
    RunResult r;
    const long steps = std::lround(T / dt);
    double sumSq = 0.0;
    for (long i = 1; i <= steps; ++i) {
        b.force = {-k * b.position.x, 0.0};   // Hooke's law
        integrate(b, dt, method);
        const double t = i * dt;
        const double x = b.position.x, v = b.velocity.x;
        const double err = x - A * std::cos(w * t);
        const double E = 0.5 * m * v * v + 0.5 * k * x * x;
        r.maxAbsPosError = std::max(r.maxAbsPosError, std::abs(err));
        r.maxEnergyDev = std::max(r.maxEnergyDev, std::abs(E - E0) / E0);
        sumSq += err * err;
        r.finalEnergyRatio = E / E0;
        if (series) std::fprintf(series, "%s,%.6f,%.9f,%.9f,%.9f\n", integratorName(method), t, x, A * std::cos(w * t), E / E0);
    }
    r.rmsPosError = std::sqrt(sumSq / steps);
    return r;
}

} // namespace

int main(int argc, char** argv) {
    const std::string outDir = argc > 1 ? argv[1] : "results";
    const double k = 10.0, m = 1.0, A = 1.0;
    const double w = std::sqrt(k / m);
    const double period = 2.0 * kPi / w;
    const double T = 20.0 * period;   // 20 full oscillations

    std::printf("Harmonic oscillator: k = %.1f N/m, m = %.1f kg, A = %.1f m, w = %.4f rad/s, period = %.4f s\n",
                k, m, A, w, period);
    std::printf("Simulated time: %.2f s (20 periods)\n\n", T);

    FILE* summary = std::fopen((outDir + "/oscillator_summary.csv").c_str(), "w");
    FILE* series = std::fopen((outDir + "/oscillator_timeseries.csv").c_str(), "w");
    if (!summary || !series) {
        std::fprintf(stderr, "Could not open output files in '%s' (does the folder exist?)\n", outDir.c_str());
        return 1;
    }
    std::fprintf(summary, "method,dt,w_dt,steps,max_abs_position_error_m,rms_position_error_m,final_energy_ratio,max_energy_deviation\n");
    std::fprintf(series, "method,t,x,x_exact,energy_ratio\n");

    std::printf("%-20s %7s %7s %14s %14s %14s %14s\n", "method", "dt", "w*dt", "max|x err|", "rms x err", "E(T)/E0", "max|dE|/E0");
    // 0.6 and 0.7 straddle semi-implicit Euler's stability limit w*dt = 2.
    for (double dt : {0.001, 0.005, 0.01, 0.02, 0.05, 0.1, 0.6, 0.7}) {
        for (Integrator method : {Integrator::ExplicitEuler, Integrator::SemiImplicitEuler}) {
            RunResult r = run(method, k, m, A, dt, T, dt == 0.05 ? series : nullptr);
            std::fprintf(summary, "%s,%.4f,%.4f,%ld,%.9g,%.9g,%.9g,%.9g\n", integratorName(method), dt, w * dt,
                         std::lround(T / dt), r.maxAbsPosError, r.rmsPosError, r.finalEnergyRatio, r.maxEnergyDev);
            std::printf("%-20s %7.3f %7.4f %14.6g %14.6g %14.6g %14.6g\n", integratorName(method), dt, w * dt,
                        r.maxAbsPosError, r.rmsPosError, r.finalEnergyRatio, r.maxEnergyDev);
        }
    }
    std::fclose(summary);
    std::fclose(series);
    std::printf("\nWrote %s/oscillator_summary.csv and %s/oscillator_timeseries.csv\n", outDir.c_str(), outDir.c_str());
    return 0;
}
