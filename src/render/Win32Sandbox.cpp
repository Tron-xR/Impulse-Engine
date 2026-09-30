#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>

#include "imgui.h"
#include "imgui_impl_opengl2.h"
#include "imgui_impl_win32.h"
#include "sandbox/ScenarioLibrary.h"

#include <algorithm>
#include <chrono>
#include <memory>
#include <string>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND window, UINT message,
                                                            WPARAM key, LPARAM data);

namespace {

constexpr int window_width = 1100;
constexpr int window_height = 760;
constexpr float fixed_step = 1.0f / 120.0f;

struct AppState {
    World world;
    size_t scenario_index = static_cast<size_t>(ScenarioId::BoxStack);
    bool paused = false;
    bool single_step = false;
};

AppState app;
HDC device_context = nullptr;
HGLRC render_context = nullptr;

void resetScenario();
void updateWindowTitle(HWND window);

void buildControls(HWND window) {
    ImGui::SetNextWindowPos(ImVec2(16.0f, 16.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(330.0f, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::Begin("Impulse Engine");

    const auto& scenarios = scenarioDefinitions();
    const char* selected_name = scenarios[app.scenario_index].name;
    if (ImGui::BeginCombo("Scenario", selected_name)) {
        for (size_t index = 0; index < scenarios.size(); ++index) {
            const bool selected = index == app.scenario_index;
            if (ImGui::Selectable(scenarios[index].name, selected)) {
                app.scenario_index = index;
                resetScenario();
                updateWindowTitle(window);
            }
            if (selected) ImGui::SetItemDefaultFocus();
        }
        ImGui::EndCombo();
    }

    if (ImGui::Button(app.paused ? "Resume" : "Pause")) app.paused = !app.paused;
    ImGui::SameLine();
    if (ImGui::Button("Single Step")) app.single_step = true;
    ImGui::SameLine();
    if (ImGui::Button("Reset")) resetScenario();

    float gravity[3] = {app.world.gravity.x, app.world.gravity.y, app.world.gravity.z};
    if (ImGui::DragFloat3("Gravity", gravity, 0.1f, -30.0f, 30.0f, "%.2f"))
        app.world.setGravity(Vec3(gravity[0], gravity[1], gravity[2]));

    const char* broad_phase_name = app.world.broadPhaseMode() == BroadPhaseMode::SpatialGrid
        ? "Spatial grid" : "Brute force";
    if (ImGui::BeginCombo("Broad phase", broad_phase_name)) {
        if (ImGui::Selectable("Spatial grid", app.world.broadPhaseMode() == BroadPhaseMode::SpatialGrid))
            app.world.setBroadPhaseMode(BroadPhaseMode::SpatialGrid);
        if (ImGui::Selectable("Brute force", app.world.broadPhaseMode() == BroadPhaseMode::BruteForce))
            app.world.setBroadPhaseMode(BroadPhaseMode::BruteForce);
        ImGui::EndCombo();
    }

    const StepTimings& timings = app.world.lastStepTimings();
    const StabilityReport stability = app.world.stability();
    ImGui::Separator();
    ImGui::Text("Bodies: %zu", app.world.bodyCount());
    ImGui::Text("Candidate pairs: %zu", app.world.lastCandidatePairCount());
    ImGui::Text("Integration: %.3f ms", timings.integrationMilliseconds);
    ImGui::Text("Broad phase: %.3f ms", timings.broadPhaseMilliseconds);
    ImGui::Text("Narrow phase: %.3f ms", timings.narrowPhaseMilliseconds);
    ImGui::Text("Solver: %.3f ms", timings.solverMilliseconds);
    ImGui::Text("Quaternion drift: %.6g", stability.maxNormDrift);
    ImGui::TextColored(stability.valid ? ImVec4(0.3f, 0.9f, 0.4f, 1.0f)
                                       : ImVec4(1.0f, 0.25f, 0.2f, 1.0f),
                       "Stability: %s", stability.valid ? "valid" : "unstable");
    ImGui::TextWrapped("Controls: Space pause, . single step, R reset, Tab next scenario, Esc quit");
    ImGui::End();
}

Vec3 project(const Vec3& point) {
    return Vec3(point.x - point.z * 0.5f, point.y + point.z * 0.25f, 0.0f);
}

void drawLine(const Vec3& first, const Vec3& second) {
    const Vec3 projected_first = project(first);
    const Vec3 projected_second = project(second);
    glVertex2f(projected_first.x, projected_first.y);
    glVertex2f(projected_second.x, projected_second.y);
}

void drawBox(const RigidBody& body, const BoxShape& shape) {
    const Vec3 extents = shape.halfExtents;
    Vec3 vertices[8];
    for (int index = 0; index < 8; ++index) {
        Vec3 local((index & 1) ? extents.x : -extents.x,
                   (index & 2) ? extents.y : -extents.y,
                   (index & 4) ? extents.z : -extents.z);
        vertices[index] = body.position + body.orientation.rotate(local);
    }
    glBegin(GL_LINES);
    for (int index = 0; index < 8; ++index) {
        for (int axis = 0; axis < 3; ++axis) {
            const int neighbor = index ^ (1 << axis);
            if (neighbor > index) drawLine(vertices[index], vertices[neighbor]);
        }
    }
    glEnd();
}

void drawSphere(const RigidBody& body, const SphereShape& shape) {
    const Vec3 center = project(body.position);
    glBegin(GL_LINE_LOOP);
    for (int segment = 0; segment < 32; ++segment) {
        const float angle = segment * 0.19634954085f;
        glVertex2f(center.x + std::cos(angle) * shape.radius,
                   center.y + std::sin(angle) * shape.radius);
    }
    glEnd();
}

void renderScene(HWND window) {
    RECT client;
    GetClientRect(window, &client);
    const int width = std::max(1L, client.right - client.left);
    const int height = std::max(1L, client.bottom - client.top);
    glViewport(0, 0, width, height);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glOrtho(-12.0, 12.0, -2.0, 14.0, -1.0, 1.0);
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
    glClearColor(0.055f, 0.07f, 0.095f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    glLineWidth(1.5f);

    glColor3f(0.38f, 0.44f, 0.52f);
    glBegin(GL_LINES);
    drawLine(Vec3(-12, 0, 0), Vec3(12, 0, 0));
    glEnd();

    for (size_t index = 0; index < app.world.bodyCount(); ++index) {
        const RigidBody* body = app.world.body(index);
        if (!body->shape || body->shape->type() == ShapeType::Plane) continue;
        if (body->isStatic) glColor3f(0.45f, 0.52f, 0.62f);
        else if (body->shape->type() == ShapeType::Sphere) glColor3f(0.35f, 0.78f, 0.96f);
        else glColor3f(0.95f, 0.62f, 0.30f);

        if (body->shape->type() == ShapeType::Sphere)
            drawSphere(*body, static_cast<const SphereShape&>(*body->shape));
        else
            drawBox(*body, static_cast<const BoxShape&>(*body->shape));
    }

    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
    SwapBuffers(device_context);
}

void resetScenario() {
    loadScenario(app.world, scenarioDefinitions()[app.scenario_index].id);
    app.single_step = false;
}

void updateWindowTitle(HWND window) {
    const std::string title = std::string("Impulse Engine | ") +
        scenarioDefinitions()[app.scenario_index].name +
        (app.paused ? " | Paused" : " | Running") +
        " | Space: pause  .: step  R: reset  Tab: next scenario";
    SetWindowTextA(window, title.c_str());
}

LRESULT CALLBACK windowProcedure(HWND window, UINT message, WPARAM key, LPARAM data) {
    if (ImGui::GetCurrentContext() &&
        ImGui_ImplWin32_WndProcHandler(window, message, key, data)) return 1;
    switch (message) {
    case WM_KEYDOWN:
        if (ImGui::GetCurrentContext() && ImGui::GetIO().WantCaptureKeyboard) return 0;
        if (key == VK_ESCAPE) {
            PostQuitMessage(0);
            return 0;
        }
        if (key == VK_SPACE) app.paused = !app.paused;
        else if (key == VK_OEM_PERIOD || key == VK_DECIMAL) app.single_step = true;
        else if (key == 'R') resetScenario();
        else if (key == VK_TAB) {
            app.scenario_index = (app.scenario_index + 1) % scenarioDefinitions().size();
            resetScenario();
        }
        updateWindowTitle(window);
        return 0;
    case WM_CLOSE:
        DestroyWindow(window);
        return 0;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        return DefWindowProc(window, message, key, data);
    }
}

bool createOpenGLContext(HWND window) {
    device_context = GetDC(window);
    PIXELFORMATDESCRIPTOR format = {};
    format.nSize = sizeof(format);
    format.nVersion = 1;
    format.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
    format.iPixelType = PFD_TYPE_RGBA;
    format.cColorBits = 24;
    format.cDepthBits = 16;
    format.iLayerType = PFD_MAIN_PLANE;
    const int pixel_format = ChoosePixelFormat(device_context, &format);
    if (pixel_format == 0 || !SetPixelFormat(device_context, pixel_format, &format)) return false;
    render_context = wglCreateContext(device_context);
    return render_context && wglMakeCurrent(device_context, render_context);
}

}

int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR, int) {
    loadScenario(app.world, scenarioDefinitions()[app.scenario_index].id);

    WNDCLASSA window_class = {};
    window_class.style = CS_OWNDC;
    window_class.lpfnWndProc = windowProcedure;
    window_class.hInstance = instance;
    window_class.hCursor = LoadCursor(nullptr, IDC_ARROW);
    window_class.lpszClassName = "ImpulseEngineWindow";
    if (!RegisterClassA(&window_class)) return 1;

    HWND window = CreateWindowA(window_class.lpszClassName, "Impulse Engine",
        WS_OVERLAPPEDWINDOW, CW_USEDEFAULT, CW_USEDEFAULT, window_width, window_height,
        nullptr, nullptr, instance, nullptr);
    if (!window || !createOpenGLContext(window)) return 1;
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    if (!ImGui_ImplWin32_InitForOpenGL(window) || !ImGui_ImplOpenGL2_Init()) return 1;
    ShowWindow(window, SW_SHOW);
    UpdateWindow(window);
    updateWindowTitle(window);

    auto previous_time = std::chrono::steady_clock::now();
    float accumulator = 0.0f;
    MSG message = {};
    bool running = true;
    while (running) {
        while (PeekMessage(&message, nullptr, 0, 0, PM_REMOVE)) {
            if (message.message == WM_QUIT) running = false;
            TranslateMessage(&message);
            DispatchMessage(&message);
        }
        if (!running) break;

        const auto current_time = std::chrono::steady_clock::now();
        const float frame_time = std::chrono::duration<float>(current_time - previous_time).count();
        previous_time = current_time;
        accumulator = std::min(accumulator + frame_time, 0.25f);

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();
        buildControls(window);
        ImGui::Render();

        if (app.single_step) {
            app.world.step(fixed_step);
            app.single_step = false;
        } else if (!app.paused) {
            while (accumulator >= fixed_step) {
                app.world.step(fixed_step);
                accumulator -= fixed_step;
            }
        }
        renderScene(window);
        Sleep(1);
    }

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    wglMakeCurrent(nullptr, nullptr);
    if (render_context) wglDeleteContext(render_context);
    if (device_context) ReleaseDC(window, device_context);
    return 0;
}
