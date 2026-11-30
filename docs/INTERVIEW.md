# Interview prep: questions NEWTON should prepare you for

Short answers in plain language, with pointers to the code. Practise saying them out loud; the goal is that you can answer without reading.

## Project overview

**"Walk me through the project in 60 seconds."**
A 2D physics sandbox in C++17. Circular bodies, gravity, impulse-based collisions with restitution, positional correction, a fixed 120 Hz timestep, two integrators I compared experimentally, and an optional spatial hash that I benchmarked against brute force. The physics is a library with no graphics dependency, so a test suite and a benchmark run headless; raylib only draws and reads input. I measured everything on my laptop and documented the limitations.

**"Why did you build it?"**
My robotics work (APEX, Smol Arm Dynamics) is mostly perception and Python. I wanted evidence I can turn physics and numerical methods into fast, tested C++, which is what engine work is.

## Physics and math

**"How do you resolve a collision?"** (`World::resolveContacts`)
Find the normal between centres and the relative velocity along it. If they are approaching, apply equal and opposite impulses j·n with j = −(1 + e)·v_n / (1/m_A + 1/m_B). That comes from momentum conservation plus Newton's restitution law. Then push them apart to remove overlap, split by inverse mass.

**"Why store inverse mass?"**
Static objects become invMass = 0, so the same formulas handle them with no special cases, and multiplying is cheaper than dividing in hot loops.

**"Explicit vs semi-implicit Euler?"**
Same cost, both first order. Semi-implicit updates velocity first and uses the new velocity for position. On an oscillator explicit Euler multiplies energy by (1 + ω²dt²) every step, so it always blows up; semi-implicit is symplectic (its update matrix has determinant 1) and keeps energy bounded while ω·dt < 2. I measured both, including a case past the limit where semi-implicit is actually worse. For free fall both have the same size error.

**"Why a fixed timestep?"**
Determinism and stability. Behaviour should not depend on frame rate. I use an accumulator and cap substeps per frame to avoid a spiral of death.

**"Why do you need positional correction if you already have impulses?"**
Discrete steps let bodies sink into each other before the collision is detected; impulses fix velocity, not position. Without correction stacks slowly sink. I correct 80% of the overlap beyond a 1 mm slop to avoid jitter.

**"Why iterate the solver 4 times?"**
In a pile, fixing one contact can break another. Repeating the pass lets impulses propagate through the stack (sequential impulses / Gauss-Seidel style). More iterations: more stable stacks, more cost.

**"What is restitution, and why min(eA, eB)?"**
Ratio of separation speed to approach speed. Taking the minimum is a common simple choice; engines also use the product or the average. It is a modelling choice, not physics.

**"Why does your pyramid need a static bottom row?"**
No friction. A frictionless triangle of circles on a flat floor really does slide apart, so the engine was right. Anchoring the base gives the upper rows pockets to sit in.

## Performance

**"How does the spatial hash work, and what speed-up did you get?"**
Grid with cell size at least the largest diameter, so touching circles are in neighbouring cells; each body checks a 3×3 block. Built with a counting sort into flat arrays. On my Core Ultra 7 255H it cut checks per step from about 2.0 million to 26 thousand at 2000 bodies, and step time from 1.97 ms to 0.62 ms (3.2×). At 50 bodies the times were about the same.

**"Why isn't the time speed-up as big as the reduction in checks?"**
A circle check is a handful of multiplies and a compare, so once checks are cheap the contact solver and positional correction, which scale with the number of contacts, dominate. That is the next thing to optimise.

**"Why report p95 and not just the mean?"**
Games care about the worst frames. A good average with spikes still stutters.

**"How did you make the benchmark trustworthy?"**
Fixed seed, warm-up, only `World::step()` timed with `steady_clock`, Release build, 3 runs (agree within about 5–10%), hardware and power plan recorded, raw CSVs committed.

**"How would you make it faster?"**
Profile first. Then: structure-of-arrays layout for SIMD, sleeping bodies, warm starting the solver, incremental grid updates, and multithreading the broad phase (it is read-only), while keeping the solver deterministic.

## C++ and design

**"Why separate the physics from rendering?"**
Testability and benchmarking without a GPU, and it mirrors real engines where simulation and rendering are separate systems that can run at different rates.

**"How do your tests work without a framework?"**
A `CHECK` macro (a macro so it can print the failing expression with `#cond` and `__FILE__`/`__LINE__`), and a static registry that each `TEST` adds itself to before `main` runs. CTest runs the executable and uses its exit code.

**"Where does memory get allocated during a step?"**
Almost nowhere: the contact vector and grid buffers are members reused between steps, so they only grow when the scene grows.

**"What C++17 features did you use?"**
`constexpr` vector operations, `enum class` for type-safe options, lambdas (sort comparators, helper functions), `std::clamp`, `<chrono>`, `<random>` with `mt19937` for reproducible scenes.

**"How do you know the spatial hash is correct?"**
A test runs the same 300-body scene with both broad phases for 240 steps and requires identical contact counts and bit-identical positions. That works because I sort contacts into the same order brute force produces.

## Limitations and next steps

**"What's missing?"**
Rotation, friction, polygons, continuous collision detection (fast small bodies can tunnel), warm starting, sleeping, multithreading. Be direct about this: it is a v1.0 learning engine, not a production engine.

**"How would you add rotation?"**
Add orientation, angular velocity, moment of inertia (I = ½mr² for a disc) and torque. The impulse formula gains terms (r × n)²/I for each body, and friction becomes a tangential impulse clamped by μ times the normal impulse (Coulomb's law).

**"How would this extend to 3D?"**
Vec3, spheres instead of circles, a 3D grid (27 neighbouring cells), and quaternions or rotation matrices for orientation once rotation exists. The structure of the step stays the same.
