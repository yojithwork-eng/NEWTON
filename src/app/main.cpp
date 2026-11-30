// NEWTON interactive sandbox.
//
// raylib is used ONLY for the window, drawing and input. All physics lives in
// the newton_physics library (World::step). This file converts between world
// units (metres, y up) and screen pixels (y down), runs the fixed-timestep
// loop and draws a small immediate-mode UI.
//
// Command line (used for automated screenshots / smoke tests):
//   newton_sandbox --scenario N --frames F --screenshot out.png
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "raylib.h"
#include "rlgl.h"

#include "newton/Scenarios.h"
#include "newton/World.h"

using namespace newton;

namespace {

// ---------------------------------------------------------------- theme
const Color kBg        = {13, 15, 19, 255};
const Color kGridMinor = {24, 28, 35, 255};
const Color kGridMajor = {34, 39, 49, 255};
const Color kPanel     = {19, 22, 28, 255};
const Color kBorder    = {42, 47, 58, 255};
const Color kText      = {201, 209, 217, 255};
const Color kDim       = {125, 133, 144, 255};
const Color kAccent    = {79, 163, 255, 255};
const Color kWarn      = {230, 170, 70, 255};
const Color kStatic    = {90, 96, 108, 255};

constexpr float kPanelWidth = 340.0f;
constexpr double kDt = 1.0 / 120.0;   // fixed physics step: 120 Hz
constexpr int kMaxSubsteps = 8;       // cap per frame to avoid the "spiral of death"

Font g_font;
bool g_customFont = false;

void text(const std::string& s, float x, float y, float size, Color c) {
    DrawTextEx(g_font, s.c_str(), {x, y}, size, 0.0f, c);
}
float textWidth(const std::string& s, float size) { return MeasureTextEx(g_font, s.c_str(), size, 0.0f).x; }

std::string fmt(const char* f, double v) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), f, v);
    return buf;
}

// ---------------------------------------------------------------- camera
// Maps world metres <-> screen pixels. Recomputed every frame so the window
// can be resized; the world box is fitted and centred in the viewport.
struct View {
    Rectangle viewport{};
    double ppm = 100.0;         // pixels per metre
    float ox = 0, oy = 0;       // screen position of world (minX, minY)

    void fit(const WorldConfig& c, float screenW, float screenH) {
        viewport = {0, 0, screenW - kPanelWidth, screenH};
        const double w = c.maxX - c.minX, h = c.maxY - c.minY;
        const float margin = 24.0f;
        ppm = std::min((viewport.width - 2 * margin) / w, (viewport.height - 2 * margin) / h);
        ox = static_cast<float>(viewport.x + 0.5 * (viewport.width - w * ppm));
        oy = static_cast<float>(viewport.y + 0.5 * (viewport.height + h * ppm));
    }
    Vector2 toScreen(const WorldConfig& c, Vec2 p) const {
        return {ox + static_cast<float>((p.x - c.minX) * ppm), oy - static_cast<float>((p.y - c.minY) * ppm)};
    }
    Vec2 toWorld(const WorldConfig& c, Vector2 s) const {
        return {c.minX + (s.x - ox) / ppm, c.minY + (oy - s.y) / ppm};
    }
};

// ---------------------------------------------------------------- tiny UI
// Immediate-mode UI: each frame we "declare" widgets and they report input.
// No retained widget objects, which keeps the code short.
int g_activeSlider = -1;

bool button(Rectangle r, const std::string& label, bool highlighted = false) {
    const bool hover = CheckCollisionPointRec(GetMousePosition(), r);
    DrawRectangleRec(r, highlighted ? Color{30, 52, 80, 255} : (hover ? Color{32, 37, 46, 255} : Color{25, 29, 36, 255}));
    DrawRectangleLinesEx(r, 1.0f, highlighted ? kAccent : kBorder);
    const float size = 16.0f;
    text(label, r.x + 0.5f * (r.width - textWidth(label, size)), r.y + 0.5f * (r.height - size), size,
         highlighted ? kText : (hover ? kText : kDim));
    return hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

bool slider(int id, Rectangle r, const std::string& label, double& value, double lo, double hi, const char* f) {
    const bool hover = CheckCollisionPointRec(GetMousePosition(), {r.x, r.y - 4, r.width, r.height + 8});
    if (hover && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) g_activeSlider = id;
    bool changed = false;
    if (g_activeSlider == id) {
        if (IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
            const double t = std::clamp((GetMousePosition().x - r.x) / r.width, 0.0f, 1.0f);
            const double nv = lo + t * (hi - lo);
            changed = nv != value;
            value = nv;
        } else {
            g_activeSlider = -1;
        }
    }
    const float t = static_cast<float>((value - lo) / (hi - lo));
    text(label, r.x, r.y - 22, 16, kDim);
    const std::string v = fmt(f, value);
    text(v, r.x + r.width - textWidth(v, 16), r.y - 22, 16, kText);
    DrawRectangleRec({r.x, r.y + r.height * 0.5f - 2, r.width, 4}, kBorder);
    DrawRectangleRec({r.x, r.y + r.height * 0.5f - 2, r.width * t, 4}, kAccent);
    DrawCircleV({r.x + r.width * t, r.y + r.height * 0.5f}, (hover || g_activeSlider == id) ? 8.0f : 6.5f, kText);
    return changed;
}

// Speed -> colour ramp (slate -> teal -> amber). A heat-map makes energy
// transfer between bodies visible at a glance.
Color speedColor(double speed) {
    const double t = std::clamp(speed / 8.0, 0.0, 1.0);
    const Color a = {70, 110, 160, 255}, b = {60, 190, 170, 255}, c = {240, 170, 70, 255};
    auto lerp = [](Color p, Color q, double s) {
        return Color{static_cast<unsigned char>(p.r + (q.r - p.r) * s), static_cast<unsigned char>(p.g + (q.g - p.g) * s),
                     static_cast<unsigned char>(p.b + (q.b - p.b) * s), 255};
    };
    return t < 0.5 ? lerp(a, b, t * 2.0) : lerp(b, c, (t - 0.5) * 2.0);
}

void drawArrow(Vector2 from, Vector2 to, Color c) {
    DrawLineEx(from, to, 1.5f, c);
    const float dx = to.x - from.x, dy = to.y - from.y;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (len < 6.0f) return;
    const float ux = dx / len, uy = dy / len, s = 6.0f;
    DrawTriangle(to, {to.x - ux * s * 1.6f + uy * s * 0.7f, to.y - uy * s * 1.6f - ux * s * 0.7f},
                 {to.x - ux * s * 1.6f - uy * s * 0.7f, to.y - uy * s * 1.6f + ux * s * 0.7f}, c);
}

struct App {
    World world;
    Scenario scenario = Scenario::Rain;
    double gravity = 9.81;       // magnitude, m/s^2 (points down)
    double restitution = 0.75;
    bool paused = false;
    bool showVectors = false;
    bool stepOnce = false;
    double accumulator = 0.0;

    // Statistics (exponential moving averages so the numbers are readable)
    double stepMsAvg = 0.0, frameMsAvg = 0.0;
    int stepsLastFrame = 0;
    StepStats lastStats;
    bool droppingTime = false;

    // Mouse slingshot
    bool dragging = false;
    Vec2 dragStart;

    void reset() {
        loadScenario(world, scenario, restitution);
        gravity = defaultGravity(scenario);
        accumulator = 0.0;
    }
    void setRestitution(double e) {
        restitution = e;
        for (Body& b : world.bodies)
            if (scenario != Scenario::Cradle) b.restitution = e;
    }
};

void updatePhysics(App& app) {
    app.world.config.gravity = {0.0, -app.gravity};

    // Fixed timestep with an accumulator: rendering runs at whatever rate the
    // monitor allows, physics always advances in exact kDt chunks. This makes
    // the simulation deterministic and independent of frame rate.
    const double frameTime = std::min(static_cast<double>(GetFrameTime()), 0.25);
    int steps = 0;
    double stepMsTotal = 0.0;
    if (!app.paused) app.accumulator += frameTime;
    if (app.paused && app.stepOnce) app.accumulator = kDt;
    app.stepOnce = false;

    while (app.accumulator >= kDt && steps < kMaxSubsteps) {
        const auto t0 = std::chrono::steady_clock::now();
        app.world.step(kDt);
        const auto t1 = std::chrono::steady_clock::now();
        stepMsTotal += std::chrono::duration<double, std::milli>(t1 - t0).count();
        app.lastStats = app.world.lastStats();
        app.accumulator -= kDt;
        ++steps;
    }
    // If we hit the cap the machine can't keep up; drop the backlog instead of
    // letting it grow forever (simulation then runs slower than real time).
    app.droppingTime = app.accumulator >= kDt;
    if (app.droppingTime) app.accumulator = 0.0;

    app.stepsLastFrame = steps;
    if (steps > 0) {
        const double a = 0.1;
        app.stepMsAvg = app.stepMsAvg == 0.0 ? stepMsTotal / steps : (1 - a) * app.stepMsAvg + a * stepMsTotal / steps;
        app.frameMsAvg = app.frameMsAvg == 0.0 ? stepMsTotal : (1 - a) * app.frameMsAvg + a * stepMsTotal;
    }
}

void handleInput(App& app, const View& view) {
    WorldConfig& c = app.world.config;
    if (IsKeyPressed(KEY_SPACE)) app.paused = !app.paused;
    if (IsKeyPressed(KEY_R)) app.reset();
    if (IsKeyPressed(KEY_C)) app.world.clear();
    if (IsKeyPressed(KEY_V)) app.showVectors = !app.showVectors;
    if (IsKeyPressed(KEY_N)) app.stepOnce = true;
    if (IsKeyPressed(KEY_I))
        c.integrator = c.integrator == Integrator::ExplicitEuler ? Integrator::SemiImplicitEuler : Integrator::ExplicitEuler;
    if (IsKeyPressed(KEY_H))
        c.broadPhase = c.broadPhase == BroadPhase::BruteForce ? BroadPhase::SpatialHash : BroadPhase::BruteForce;
    for (int k = 0; k < static_cast<int>(Scenario::Count); ++k)
        if (IsKeyPressed(KEY_ONE + k)) { app.scenario = static_cast<Scenario>(k); app.reset(); }
    if (IsKeyDown(KEY_UP)) app.gravity = std::min(30.0, app.gravity + 0.1);
    if (IsKeyDown(KEY_DOWN)) app.gravity = std::max(0.0, app.gravity - 0.1);
    if (IsKeyPressed(KEY_RIGHT)) app.setRestitution(std::min(1.0, app.restitution + 0.05));
    if (IsKeyPressed(KEY_LEFT)) app.setRestitution(std::max(0.0, app.restitution - 0.05));

    // Spawning: click to drop a ball, drag to throw it (slingshot: velocity is
    // proportional to the drag vector). Shift = heavy ball, right click = static.
    const Vector2 mouse = GetMousePosition();
    const bool inView = CheckCollisionPointRec(mouse, view.viewport) && g_activeSlider < 0;
    const Vec2 wm = view.toWorld(c, mouse);
    if (inView && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        app.dragging = true;
        app.dragStart = wm;
    }
    if (app.dragging && IsMouseButtonReleased(MOUSE_BUTTON_LEFT)) {
        app.dragging = false;
        const bool heavy = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        const double r = heavy ? 0.45 : 0.18 + 0.06 * (GetRandomValue(0, 100) / 100.0);
        const double mass = 3.14159265358979 * r * r * 100.0 * (heavy ? 5.0 : 1.0);
        const Vec2 vel = (app.dragStart - wm) * 4.0;
        app.world.addBody(makeBody(app.dragStart, r, mass, app.restitution, vel));
    }
    if (inView && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))
        app.world.addBody(makeStaticBody(wm, 0.35, app.restitution));
}

void drawWorld(const App& app, const View& view) {
    const WorldConfig& c = app.world.config;
    DrawRectangleRec(view.viewport, kBg);

    // Grid: 0.25 m minor lines, 1 m major lines.
    const Vector2 lo = view.toScreen(c, {c.minX, c.minY});
    const Vector2 hi = view.toScreen(c, {c.maxX, c.maxY});
    for (int pass = 0; pass < 2; ++pass) {
        const double step = pass == 0 ? 0.25 : 1.0;
        const Color col = pass == 0 ? kGridMinor : kGridMajor;
        for (double x = c.minX; x <= c.maxX + 1e-9; x += step) {
            const float sx = view.toScreen(c, {x, 0}).x;
            DrawLineV({sx, hi.y}, {sx, lo.y}, col);
        }
        for (double y = c.minY; y <= c.maxY + 1e-9; y += step) {
            const float sy = view.toScreen(c, {0, y}).y;
            DrawLineV({lo.x, sy}, {hi.x, sy}, col);
        }
    }
    for (int m = 0; m <= static_cast<int>(c.maxX - c.minX); m += 1)
        text(std::to_string(m), view.toScreen(c, {c.minX + m, 0}).x + 3, lo.y + 4, 12, kDim);
    DrawRectangleLinesEx({lo.x, hi.y, hi.x - lo.x, lo.y - hi.y}, 1.5f, kBorder);
    text("1 m", hi.x - 30, hi.y - 18, 12, kDim);

    for (const Body& b : app.world.bodies) {
        const Vector2 p = view.toScreen(c, b.position);
        const float r = static_cast<float>(b.radius * view.ppm);
        const Color fill = b.isStatic() ? kStatic : speedColor(b.velocity.length());
        DrawCircleV(p, r, fill);
        DrawCircleLinesV(p, r, Color{static_cast<unsigned char>(fill.r / 2), static_cast<unsigned char>(fill.g / 2),
                                     static_cast<unsigned char>(fill.b / 2), 255});
        if (app.showVectors && !b.isStatic() && b.velocity.lengthSquared() > 0.09) {
            const Vec2 tip = b.position + b.velocity * 0.15;  // 0.15 s look-ahead
            drawArrow(p, view.toScreen(c, tip), Color{235, 238, 242, 200});
        }
    }

    if (app.dragging) {
        const Vector2 a = view.toScreen(c, app.dragStart);
        const Vector2 m = GetMousePosition();
        DrawLineEx(a, m, 1.0f, kDim);
        drawArrow(a, {2 * a.x - m.x, 2 * a.y - m.y}, kAccent);
        DrawCircleLinesV(a, 0.2f * static_cast<float>(view.ppm), kAccent);
    }

    if (app.paused) {
        const std::string s = "PAUSED  (Space to resume, N to step)";
        text(s, view.viewport.x + 20, view.viewport.y + 16, 18, kWarn);
    }
}

void drawPanel(App& app, float screenW, float screenH) {
    WorldConfig& c = app.world.config;
    const float x = screenW - kPanelWidth, w = kPanelWidth - 32, px = x + 16;
    DrawRectangleRec({x, 0, kPanelWidth, screenH}, kPanel);
    DrawLineEx({x, 0}, {x, screenH}, 1.0f, kBorder);

    float y = 16;
    text("NEWTON", px, y, 26, kText);
    text("2D rigid-body sandbox", px + 112, y + 8, 14, kDim);
    y += 42;

    // --- statistics
    auto row = [&](const std::string& k, const std::string& v, Color vc = kText) {
        text(k, px, y, 15, kDim);
        text(v, px + w - textWidth(v, 15), y, 15, vc);
        y += 21;
    };
    text("STATISTICS", px, y, 13, kAccent);
    y += 20;
    row("FPS", std::to_string(GetFPS()));
    row("Bodies", std::to_string(app.world.bodies.size()));
    row("Physics step", fmt("%.3f ms", app.stepMsAvg));
    row("Physics per frame", fmt("%.3f ms", app.frameMsAvg) + " (" + std::to_string(app.stepsLastFrame) + " steps)");
    row("Collision checks", std::to_string(app.lastStats.collisionChecks));
    row("Contacts", std::to_string(app.lastStats.contacts));
    row("Wall hits", std::to_string(app.lastStats.wallHits));
    row("Kinetic energy", fmt("%.2f J", app.world.totalKineticEnergy()));
    const Vec2 p = app.world.totalMomentum();
    row("Momentum", fmt("(%.2f, ", p.x) + fmt("%.2f) kg m/s", p.y));
    row("Timestep", "1/120 s fixed");
    if (app.droppingTime) row("Warning", "can't keep real time", kWarn);
    y += 10;

    // --- parameters
    text("PARAMETERS", px, y, 13, kAccent);
    y += 40;
    slider(0, {px, y, w, 14}, "Gravity (m/s^2)", app.gravity, 0.0, 30.0, "%.2f");
    y += 48;
    double e = app.restitution;
    if (slider(1, {px, y, w, 14}, "Restitution e", e, 0.0, 1.0, "%.2f")) app.setRestitution(e);
    y += 30;

    const float half = (w - 8) / 2;
    text("Integrator", px, y, 15, kDim);
    y += 20;
    if (button({px, y, half, 28}, "Explicit", c.integrator == Integrator::ExplicitEuler)) c.integrator = Integrator::ExplicitEuler;
    if (button({px + half + 8, y, half, 28}, "Semi-implicit", c.integrator == Integrator::SemiImplicitEuler))
        c.integrator = Integrator::SemiImplicitEuler;
    y += 36;
    text("Broad phase", px, y, 15, kDim);
    y += 20;
    if (button({px, y, half, 28}, "Brute force", c.broadPhase == BroadPhase::BruteForce)) c.broadPhase = BroadPhase::BruteForce;
    if (button({px + half + 8, y, half, 28}, "Spatial hash", c.broadPhase == BroadPhase::SpatialHash))
        c.broadPhase = BroadPhase::SpatialHash;
    y += 40;

    // --- simulation controls
    text("SIMULATION", px, y, 13, kAccent);
    y += 20;
    const float third = (w - 16) / 3;
    if (button({px, y, third, 28}, app.paused ? "Resume" : "Pause", app.paused)) app.paused = !app.paused;
    if (button({px + third + 8, y, third, 28}, "Reset")) app.reset();
    if (button({px + 2 * (third + 8), y, third, 28}, "Vectors", app.showVectors)) app.showVectors = !app.showVectors;
    y += 40;

    text("PRESETS", px, y, 13, kAccent);
    y += 20;
    for (int k = 0; k < static_cast<int>(Scenario::Count); ++k) {
        const Scenario s = static_cast<Scenario>(k);
        if (button({px, y, w, 26}, std::to_string(k + 1) + "  " + scenarioName(s), app.scenario == s)) {
            app.scenario = s;
            app.reset();
        }
        y += 30;
    }
    y += 8;

    // --- help
    const char* help[] = {"LMB click / drag   spawn / throw ball", "Shift+LMB          heavy ball",
                          "RMB                static obstacle",    "Space  pause    N  single step",
                          "R reset  C clear  V vectors",           "I integrator  H broad phase",
                          "Up/Down gravity   Left/Right e"};
    for (const char* h : help) {
        if (y > screenH - 18) break;
        text(h, px, y, 13, kDim);
        y += 17;
    }
}

} // namespace

int main(int argc, char** argv) {
    int scenarioArg = 0, framesArg = -1;
    std::string screenshot;
    bool vectorsArg = false;
    for (int i = 1; i < argc; ++i) {
        if (!std::strcmp(argv[i], "--scenario") && i + 1 < argc) scenarioArg = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--frames") && i + 1 < argc) framesArg = std::atoi(argv[++i]);
        else if (!std::strcmp(argv[i], "--screenshot") && i + 1 < argc) screenshot = argv[++i];
        else if (!std::strcmp(argv[i], "--vectors")) vectorsArg = true;
    }

    SetTraceLogLevel(LOG_WARNING);
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT | FLAG_WINDOW_RESIZABLE | FLAG_WINDOW_HIGHDPI);
    InitWindow(1440, 860, "NEWTON - 2D physics sandbox");
    SetWindowMinSize(900, 600);
    SetTargetFPS(144);

    // Prefer a crisp system monospace font; fall back to raylib's built-in one.
    g_font = LoadFontEx("C:/Windows/Fonts/consola.ttf", 48, nullptr, 0);
    g_customFont = g_font.texture.id != 0 && g_font.glyphCount > 0;
    if (g_customFont) SetTextureFilter(g_font.texture, TEXTURE_FILTER_BILINEAR);
    else g_font = GetFontDefault();

    App app;
    app.scenario = static_cast<Scenario>(std::clamp(scenarioArg, 0, static_cast<int>(Scenario::Count) - 1));
    app.showVectors = vectorsArg;
    app.reset();

    View view;
    int frame = 0;
    while (!WindowShouldClose()) {
        const float sw = static_cast<float>(GetScreenWidth()), sh = static_cast<float>(GetScreenHeight());
        view.fit(app.world.config, sw, sh);

        handleInput(app, view);
        updatePhysics(app);

        BeginDrawing();
        ClearBackground(kBg);
        drawWorld(app, view);
        drawPanel(app, sw, sh);
        ++frame;
        const bool last = framesArg > 0 && frame >= framesArg;
        if (last && !screenshot.empty()) {
            rlDrawRenderBatchActive();  // flush queued draws so the capture is complete
            TakeScreenshot(screenshot.c_str());
        }
        EndDrawing();
        if (last) break;
    }

    if (g_customFont) UnloadFont(g_font);
    CloseWindow();
    return 0;
}
