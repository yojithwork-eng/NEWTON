# The math and engineering behind NEWTON

This is the "explain it in an interview" companion to the code. Each section names the file where the idea lives.

## 1. Vectors (`include/newton/Vec2.h`)

A `Vec2` is an element of ℝ². Addition, subtraction and scalar multiplication are the vector-space operations from linear algebra; in mechanics they are how forces, velocities and displacements combine (superposition).

- **Magnitude** |v| = √(x² + y²). `lengthSquared()` skips the square root, which is enough for comparisons such as "are these circles overlapping?" (compare d² with (r₁ + r₂)²).
- **Normalization** v̂ = v / |v| gives a direction with no magnitude. A zero vector has no direction, so `normalized()` returns zero instead of dividing by zero and producing NaN.
- **Dot product** a·b = aₓbₓ + a_yb_y = |a||b|cos θ. It projects one vector onto another. The collision solver uses it to get the relative velocity *along the contact normal*, which is the only component an impulse between two frictionless circles can change.
- **Distance** |a − b| between two points.

C++ notes: operators are overloaded so code reads like the equations (`b.velocity += accel * dt`). Methods are `constexpr` and inline, so the compiler can fold them and there is no function-call overhead in hot loops. `Vec2` is a plain struct of two `double`s; it is passed by `const&` or by value and costs nothing to copy.

## 2. Bodies (`include/newton/Body.h`)

Each body stores position, velocity, an accumulated force, mass, **inverse mass**, radius and restitution.

Newton's second law F = m·a is evaluated as a = F · (1/m). Storing 1/m has two benefits: multiplication is cheaper than division in the inner loop, and setting invMass = 0 gives an *infinitely heavy* (static) body for free: forces and impulses multiplied by 0 do nothing, with no special-case `if`.

Forces are **accumulated** during a step (gravity is m·g; the user could add more) and cleared afterwards, the same pattern used in larger engines.

## 3. Fixed timestep (`src/app/main.cpp`, `updatePhysics`)

Rendering runs at the monitor's rate, which varies. Physics always advances by exactly dt = 1/120 s:

```
accumulator += frameTime            (clamped to 0.25 s)
while accumulator >= dt and substeps < 8:
    world.step(dt); accumulator -= dt
```

Why: integration error and collision behaviour depend on dt, so a variable dt would make the simulation behave differently on different machines and frame rates, and could explode on a long frame. A fixed dt makes it deterministic and reproducible (the benchmark relies on this). The substep cap avoids the "spiral of death", where a slow frame causes more physics steps, which make the next frame slower still.

## 4. Numerical integration (`include/newton/Integrator.h`, `benchmarks/oscillator.cpp`)

The equations of motion are an ODE system: dx/dt = v, dv/dt = a(x, v).

**Explicit (forward) Euler** uses values from the start of the step:
x_{n+1} = x_n + v_n·dt,  v_{n+1} = v_n + a_n·dt

**Semi-implicit (symplectic) Euler** updates velocity first and uses the *new* velocity for position:
v_{n+1} = v_n + a_n·dt,  x_{n+1} = x_n + v_{n+1}·dt

Both are first-order: the error per step is O(dt²) and the accumulated error over a fixed time is O(dt). The `free_fall_matches_analytic_solution` test checks this: halving dt halves the error. For constant gravity the errors are known exactly: explicit Euler lands ½·g·T·dt short and semi-implicit Euler ½·g·T·dt past, so neither is more accurate there.

**Stability on an oscillator.** For x'' = −ω²x, write the state as (x, v). Explicit Euler is the linear map

```
[x]     [ 1     dt ] [x]
[v]  -> [-ω²dt  1  ] [v]
```

Its determinant is 1 + ω²dt² > 1, so the area in phase space, and the energy, grows by that factor every step. It is unconditionally unstable for this problem, and the measured E(T)/E₀ matches (1 + ω²dt²)^steps (unit test `oscillator_energy_explicit_grows_semi_implicit_bounded`).

Semi-implicit Euler's map is

```
[x]     [ 1 − ω²dt²   dt ] [x]
[v]  -> [ −ω²dt        1 ] [v]
```

with determinant exactly 1: it preserves phase-space area (that is what *symplectic* means). Its eigenvalues stay on the unit circle while |trace| = |2 − ω²dt²| ≤ 2, i.e. **ω·dt ≤ 2**. Inside that limit the energy oscillates around the true value with an error that scales with ω·dt instead of drifting; beyond it, the eigenvalues leave the unit circle and the method diverges. The experiment shows both regimes (dt = 0.6 bounded but badly wrong, dt = 0.7 divergent).

Why it matters for a game engine: an integrator that slowly adds energy makes resting objects jitter and springs explode. Semi-implicit Euler costs the same as explicit Euler but is far better behaved for the oscillatory, contact-heavy systems games simulate, so it is the default here.

## 5. Collision detection (`src/physics/World.cpp`)

**Narrow phase.** Circles A and B overlap when |p_B − p_A| < r_A + r_B. The contact normal is n = (p_B − p_A)/|p_B − p_A| and the penetration depth is (r_A + r_B) − |p_B − p_A|. If the centres coincide, the normal is undefined, so the code picks +y instead of dividing by zero.

**Brute-force broad phase.** Test every unordered pair once: n(n−1)/2 tests, O(n²).

**Spatial hash broad phase.** Lay a uniform grid over the bodies with cell size ≥ the largest diameter. Two circles that touch have centres at most one diameter apart, so they must be in the same or neighbouring cells. Each body only tests the 3×3 block around its cell, which is O(n) for roughly uniform density. The grid is built with a counting sort into flat arrays (count per cell, prefix sum, scatter), not a hash map: no allocations per step and cache-friendly iteration. Contacts are then sorted into the same (a, b) order brute force produces, because the sequential solver below is order-dependent; that makes both broad phases give bit-identical results, which a test verifies.

## 6. Impulse-based collision response (`World::resolveContacts`)

Let v_rel = v_B − v_A and v_n = v_rel·n (the approach speed along the normal; negative means approaching). If v_n > 0 the bodies are already separating, so nothing is done.

Newton's law of restitution: the separating speed after impact is e times the approach speed, v_n' = −e·v_n, with e ∈ [0, 1].

Apply an impulse J = j·n to B and −J to A (equal and opposite, so total momentum is conserved). Velocities change by Δv = J/m:

v_A' = v_A − (j/m_A)·n,  v_B' = v_B + (j/m_B)·n

Substitute into v_n' = −e·v_n and solve for j:

**j = −(1 + e)·v_n / (1/m_A + 1/m_B)**

Checks: for e = 1 and equal masses the velocities swap (test `equal_mass_elastic_head_on_swaps_velocities`); a static body has 1/m = 0 so it does not move and the other body reflects (test `static_body_is_immovable_and_bounces_others`).

The solver loops over all contacts 4 times (sequential impulses). One pass is not enough for piles: fixing contact 1 can push a body back into contact 2. Repeating lets the impulses propagate through the stack. To stop resting bodies from "buzzing", restitution is set to 0 when the approach speed is below 0.05 m/s.

## 7. Positional correction (`World::correctPositions`)

Bodies move a whole step before the overlap is noticed, and impulses only fix velocities, so circles can sink into each other. After the impulses, each overlapping pair is pushed apart along n by

correction = max(depth − slop, 0) / (1/m_A + 1/m_B) · 0.8

with A moving by −correction/m_A and B by +correction/m_B. Splitting by inverse mass means the centre of mass does not move (test `overlap_correction_separates_bodies`). The 1 mm slop and 80% factor prevent jitter from over-correcting tiny overlaps every step.

## 8. Walls (`World::resolveWalls`)

If a circle crosses a wall it is placed back on the wall and the velocity component into the wall is reflected and scaled by e. Bounces slower than the resting threshold are set to zero so bodies settle on the floor.

## 9. Measuring performance (`benchmarks/bench.cpp`)

- Only `World::step()` is timed, with `std::chrono::steady_clock` (monotonic, not affected by clock changes). No rendering.
- Fixed seed so every run simulates the same scene; warm-up steps so the measured steps include realistic resting contacts rather than only free fall.
- Mean, median, 95th percentile and max are reported. The mean tells you throughput; p95 tells you about frame-time spikes, which matter more for a real-time game than the average does.
- Throughput is reported as steps per second and body-steps per second.
