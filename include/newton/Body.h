// Body.h - a circular rigid body (translation only, no rotation in v1.0).
#pragma once

#include "newton/Vec2.h"

namespace newton {

struct Body {
    Vec2 position;      // metres, world space (y points up)
    Vec2 velocity;      // m/s
    Vec2 force;         // N, accumulated this step, cleared after integration
    double mass = 1.0;          // kg
    double invMass = 1.0;       // 1/kg; 0 means "infinite mass" (static body)
    double radius = 0.25;       // m
    double restitution = 0.8;   // 0 = perfectly inelastic, 1 = perfectly elastic

    bool isStatic() const { return invMass == 0.0; }

    // Newton's second law, F = m a  ->  a = F / m = F * invMass.
    // Storing invMass means static bodies "just work": a = F * 0 = 0.
    void applyForce(const Vec2& f) { force += f; }

    // Instantaneous change of momentum: delta v = J / m.
    void applyImpulse(const Vec2& j) { velocity += j * invMass; }

    double kineticEnergy() const { return isStatic() ? 0.0 : 0.5 * mass * velocity.lengthSquared(); }
    Vec2 momentum() const { return isStatic() ? Vec2{} : velocity * mass; }
};

// Factory helpers keep mass and invMass consistent.
inline Body makeBody(Vec2 pos, double radius, double mass, double restitution = 0.8, Vec2 vel = {}) {
    Body b;
    b.position = pos;
    b.velocity = vel;
    b.radius = radius;
    b.mass = mass;
    b.invMass = mass > 0.0 ? 1.0 / mass : 0.0;
    b.restitution = restitution;
    return b;
}

inline Body makeStaticBody(Vec2 pos, double radius, double restitution = 0.8) {
    Body b = makeBody(pos, radius, 0.0, restitution);
    b.mass = 0.0;
    b.invMass = 0.0;
    return b;
}

} // namespace newton
