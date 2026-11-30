# NEWTON — a real-time 2D circular rigid-body physics sandbox

NEWTON is a small physics engine written from scratch in C++17. It simulates circular rigid bodies under gravity with impulse-based collision response, a fixed timestep, two selectable integrators and an optional spatial-hash broad phase. [raylib](https://www.raylib.com/) is used **only** for the window, drawing and input; all vector math, integration, collision detection and response are implemented in this repository. No Box2D, Bullet, PhysX or other physics library is used.

It is a learning and portfolio project, not an industrial-grade engine. The scope (translation-only circles, no friction or rotation) is deliberately small so that every line can be explained and tested.

![Random rain scenario with velocity vectors](assets/screenshots/rain.png)

| Pyramid on a static base | Billiards break (momentum stays exactly 12.00 kg·m/s) |
|---|---|
| ![Pyramid](assets/screenshots/pyramid.png) | ![Billiards](assets/screenshots/billiards.png) |
| **Newton's cradle (striker returns after the impulse travels through the row and back)** | **Light ball on a heavy one, dropped together: the light ball shoots up** |
| ![Cradle](assets/screenshots/cradle.png) | ![Mass ratio](assets/screenshots/mass_ratio.png) |

Screenshots are captured by the sandbox itself (`newton_sandbox --scenario N --frames F --screenshot file.png [--vectors]`).

## Status

| Feature | Implemented | Automated test | Notes |
|---|---|---|---|
| `Vec2` (add, sub, scale, divide, length, normalize, dot, distance) | Yes | Yes | `include/newton/Vec2.h` |
| Bodies: position, velocity, force accumulator, mass, inverse mass, radius, restitution | Yes | Yes | `invMass = 0` means a static body |
| Gravity, external forces, translational motion | Yes | Yes | |
| Fixed 1/120 s timestep with accumulator, independent of frame rate | Yes | Manual | Max 8 substeps per frame |
| Explicit Euler and semi-implicit Euler (switchable at run time) | Yes | Yes | Shared by the world and the oscillator experiment |
| Boundary (wall) collisions with restitution | Yes | Yes | |
| Brute-force circle-circle detection | Yes | Yes | |
| Impulse-based collision response | Yes | Yes | Elastic swap, momentum conservation, static bodies |
| Positional correction (overlap removal) | Yes | Yes | Linear projection with slop |
| Harmonic oscillator integrator experiment | Yes | Yes | Results in `results/oscillator_*.csv` |
| Spatial-hash broad phase (optional optimisation) | Yes | Yes | Bit-identical to brute force, verified by test |
| Benchmark mode with fixed seed, CSV export | Yes | n/a | Measured on the laptop below, 3 runs |
| Interactive sandbox UI (stats, sliders, presets, spawning, pause, reset, vectors) | Yes | Manual + screenshots | |
| Friction, rotation, polygons, continuous collision detection, multithreading | **No** | | Planned / out of scope for v1.0 |

## Build and run (Windows 11)

Toolchain used: **WinLibs GCC 16.2 (MinGW-w64 UCRT)**, which bundles CMake 4.4 and Ninja. Install it with:

```powershell
winget install --id BrechtSanders.WinLibs.POSIX.UCRT -e
```

Open a **new** terminal afterwards so the updated PATH is picked up. Then, from the repository root:

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

The first configure downloads raylib 5.5 with CMake `FetchContent` (internet needed once). Targets:

| Executable | What it does | Needs a window |
|---|---|---|
| `build/newton_sandbox.exe` | Interactive sandbox | Yes |
| `build/newton_tests.exe` (or `ctest --test-dir build`) | Automated tests | No |
| `build/newton_bench.exe [out.csv] [steps]` | Benchmark, writes `results/benchmark_results.csv` | No |
| `build/newton_oscillator.exe [outdir]` | Integrator experiment, writes `results/oscillator_*.csv` | No |

To build only the headless parts (no raylib download): add `-DNEWTON_BUILD_APP=OFF`. Plots are regenerated from the CSVs with `python tools/plot_results.py` (needs matplotlib).

## Controls

| Input | Action |
|---|---|
| Left click / drag | Spawn a ball / throw it (drag like a slingshot) |
| Shift + left click | Spawn a heavy ball |
| Right click | Place a static obstacle |
| Space / N | Pause-resume / single step while paused |
| R / C | Reset scenario / clear all bodies |
| V | Toggle velocity vectors |
| I / H | Toggle integrator / broad phase |
| Up, Down / Left, Right | Gravity / restitution |
| 1–5 | Presets: random rain, pyramid, Newton's cradle, billiards break, mass ratio |

The side panel also has sliders and buttons for all of these, and shows FPS, body count, physics time per step and per frame, collision checks, contacts, wall hits, kinetic energy and total momentum.

**Demo script (about 2 minutes):** start on preset 1 with vectors on, then show 3 (cradle: momentum passes through the row), 4 (billiards: the momentum readout does not change during the break), 5 (light ball on a heavy one shoots up), switch to Explicit Euler and back, crank restitution to 1.0 and down to 0, then throw a few balls with the mouse and switch between brute force and spatial hash while watching the "Collision checks" counter.

## Architecture

```
include/newton/   Vec2.h  Body.h  Integrator.h  World.h  Scenarios.h   (public physics API)
src/physics/      World.cpp  Scenarios.cpp                            -> newton_physics static library
src/app/          main.cpp  (raylib: window, input, drawing, UI)      -> newton_sandbox
tests/            test_main.cpp  (tiny CHECK framework, run by CTest) -> newton_tests
benchmarks/       bench.cpp  oscillator.cpp                           -> newton_bench, newton_oscillator
results/          CSV output and hardware.txt
docs/             MATH.md (derivations), INTERVIEW.md (Q&A), images/
tools/            plot_results.py
```

The physics library has no dependency on raylib, so tests and benchmarks run without a window or GPU. `World::step(dt)` does, in order: accumulate forces (gravity), integrate, broad phase + narrow phase, 4 passes of sequential impulses over the contact list, positional correction, wall clamping, clear forces. See [docs/MATH.md](docs/MATH.md) for the equations behind each step.

## Results (measured, not estimated)

**Machine:** ASUS Vivobook S16 (S5606CA), Intel Core Ultra 7 255H, 31.4 GB RAM, Windows 11 Home 10.0.26200, Balanced power plan, on AC power. GCC 16.2.0, CMake Release (`-O3 -DNDEBUG`), single-threaded. Full details in [results/hardware.txt](results/hardware.txt).

### Benchmark: `World::step()` time

Fixed seed 42, dt = 1/120 s, 240 warm-up steps (bodies fall and pile up), then 1000 timed steps. Rendering is not included. Box size grows with √n above 250 bodies to keep density reasonable.

| Bodies | Brute force mean / p95 (µs) | Spatial hash mean / p95 (µs) | Checks per step (brute → hash) | Steps/s (brute → hash) |
|---:|---:|---:|---:|---:|
| 50 | 2.8 / 3.3 | 2.6 / 3.2 | 1,225 → 112 | 356,100 → 385,505 |
| 100 | 10.5 / 11.1 | 8.6 / 9.9 | 4,950 → 481 | 95,063 → 116,926 |
| 250 | 53.6 / 56.0 | 39.9 / 46.3 | 31,125 → 1,983 | 18,645 → 25,072 |
| 500 | 167.1 / 170.2 | 117.1 / 134.6 | 124,750 → 4,634 | 5,985 → 8,538 |
| 1000 | 530.7 / 543.5 | 274.2 / 310.5 | 499,500 → 10,764 | 1,884 → 3,647 |
| 2000 | 1966.7 / 2360.6 | 622.7 / 732.2 | 1,999,000 → 25,855 | 508 → 1,606 |

Source: [results/benchmark_results.csv](results/benchmark_results.csv). Two repeat runs (`benchmark_run2.csv`, `benchmark_run3.csv`) agree within roughly 5–10% on mean times; checks and contacts are identical across runs because the simulation is deterministic.

![Benchmark](docs/images/benchmark.png)

What the numbers say: brute force needs n(n−1)/2 checks per step, and its time grows roughly 4× per doubling at large n. The spatial hash cuts checks by 10–77×, but the speed-up in *time* is smaller (about 1.4× at 500 bodies, 3.2× at 2000) because a single circle check is very cheap and the contact solver, whose cost grows with the number of contacts rather than checks, becomes the main cost. At 50 bodies the two are about the same.

### Integrator experiment: undamped harmonic oscillator

k = 10 N/m, m = 1 kg, A = 1 m (ω = 3.162 rad/s), 20 periods (39.7 s). Exact energy is constant.

| dt (s) | ω·dt | Explicit Euler E(T)/E₀ | Semi-implicit Euler E(T)/E₀ | Semi-implicit max \|ΔE\|/E₀ |
|---:|---:|---:|---:|---:|
| 0.001 | 0.003 | 1.488 | 1.000 | 0.0016 |
| 0.01 | 0.032 | 53.09 | 0.9997 | 0.016 |
| 0.05 | 0.158 | 3.35 × 10⁸ | 0.974 | 0.086 |
| 0.1 | 0.316 | 2.71 × 10¹⁶ | 0.891 | 0.188 |
| 0.6 | 1.897 | 5.5 × 10⁴³ | 18.6 | 18.5 |
| 0.7 | 2.214 | 8.7 × 10⁴³ | **9.0 × 10⁴⁵** | 9.0 × 10⁴⁵ |

Full table (including position errors and dt = 0.005, 0.02): [results/oscillator_summary.csv](results/oscillator_summary.csv).

![Oscillator energy](docs/images/oscillator_energy.png)

What the numbers say: explicit Euler gains energy every step by exactly the factor (1 + ω²dt²) predicted by theory (a unit test checks this), so it is unstable for any dt on this problem. Semi-implicit Euler keeps energy bounded with an error proportional to ω·dt, **but only while ω·dt < 2**. Past that limit it diverges too, and at dt = 0.7 it actually blows up faster than explicit Euler. For constant acceleration (free fall) the two methods have equal-size errors with opposite sign, also checked by a test. So neither method is better in every case: semi-implicit Euler wins for oscillatory systems at reasonable step sizes, which is why the sandbox uses it by default.

### Tests

`ctest --test-dir build` runs 13 test cases (1044 checks), all passing on this machine: vector math, equal-mass elastic head-on swap, momentum conservation in an oblique unequal-mass collision, wall reflection, bodies staying inside the box, stationary and static bodies, a resting body settling, overlap correction preserving the centre of mass, spatial hash equals brute force, free-fall accuracy and first-order convergence, and the oscillator energy behaviour of both integrators.

## Limitations (honest list)

- Circles only, translation only: no rotation, angular momentum or friction, so stacks of loose circles slide apart (the pyramid preset uses a static base row for this reason).
- Sequential impulses with a fixed 4 iterations and linear position correction: tall piles of many bodies show small jitter and some residual overlap.
- Discrete collision detection: very fast small bodies can tunnel through each other (no continuous collision detection).
- Restitution uses `min(eA, eB)`; there is no rolling or resting friction model.
- Single-threaded; no SIMD; spatial hash is rebuilt every step.
- Benchmark timings are for this one laptop and will vary with power plan, thermals and background load. The random distributions in `<random>` are implementation-defined, so a different standard library may generate a different (but still repeatable) scene.

## Possible next steps

Rotation and friction (angular impulse), polygon collisions with SAT, continuous collision detection, warm-started sequential impulses, sleeping bodies, multithreaded broad phase, and a 3D version.

## License

MIT, see [LICENSE](LICENSE).
