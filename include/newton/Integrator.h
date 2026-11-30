// Integrator.h - numerical integration of Newton's equations of motion.
//
// We solve the ODE system   dx/dt = v,   dv/dt = a(x, v) = F / m
// by stepping forward in small time increments dt.
//
// Explicit (forward) Euler: both updates use the values at the START of the step.
//     x(n+1) = x(n) + v(n) * dt
//     v(n+1) = v(n) + a(n) * dt
//
// Semi-implicit (symplectic) Euler: update velocity first, then use the NEW
// velocity to update position.
//     v(n+1) = v(n) + a(n) * dt
//     x(n+1) = x(n) + v(n+1) * dt
//
// Both are first-order accurate (local error O(dt^2), global O(dt)), and cost
// the same. The difference is stability: for an undamped oscillator explicit
// Euler multiplies the energy by (1 + w^2 dt^2) every step, so it spirals out,
// while semi-implicit Euler is symplectic and keeps energy bounded (it
// oscillates around the true value instead of drifting).
// See benchmarks/oscillator.cpp for the measured comparison.
#pragma once

#include "newton/Body.h"

namespace newton {

enum class Integrator { ExplicitEuler, SemiImplicitEuler };

inline const char* integratorName(Integrator m) {
    return m == Integrator::ExplicitEuler ? "Explicit Euler" : "Semi-implicit Euler";
}

// Advances one body by dt using the force currently accumulated on it.
// Does NOT clear the force; the caller decides when to do that.
inline void integrate(Body& b, double dt, Integrator method) {
    if (b.isStatic()) return;
    const Vec2 accel = b.force * b.invMass;
    if (method == Integrator::ExplicitEuler) {
        b.position += b.velocity * dt;   // old velocity
        b.velocity += accel * dt;
    } else {
        b.velocity += accel * dt;
        b.position += b.velocity * dt;   // new velocity
    }
}

} // namespace newton
