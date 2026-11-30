# Résumé bullets for NEWTON

Every number below comes from `results/` (measured on an Intel Core Ultra 7 255H laptop, single thread, GCC 16.2 Release). Keep them in sync with the README if you rerun the benchmarks.

**NEWTON: Real-Time 2D Physics Engine** | C++17, CMake, raylib | github.com/yojithwork-eng/NEWTON

- Built a 2D rigid-body physics engine from scratch in C++17: impulse-based collision response with restitution, positional correction, and a fixed 120 Hz timestep. Kept it separate from a raylib sandbox that shows live performance and energy/momentum stats.
- Implemented a uniform-grid spatial hash broad phase that cut collision checks per step by 77× and step time by 3.2× (1.97 → 0.62 ms at 2,000 bodies). A test confirms it is bit-identical to brute force, and the CSV benchmark uses a fixed seed and reports mean and 95th-percentile times.
- Compared explicit and semi-implicit Euler on an undamped oscillator. Showed that explicit Euler's energy grows by (1 + ω²Δt²) per step, as predicted, and that semi-implicit Euler stays bounded only while ωΔt < 2. Backed the engine with 13 automated CTest cases covering momentum conservation, elastic collisions and integrator convergence.

Shorter one-line version (if space is tight):

- Built a C++17 2D physics engine from scratch (impulse collisions, fixed timestep, spatial hashing 3.2× faster than brute force at 2,000 bodies), with 13 automated tests and a measured integrator stability study.
