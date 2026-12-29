#define NOMINMAX
#include <windows.h>
#include <GL/gl.h>

#include "imgui.h"
#include "imgui_impl_opengl2.h"
#include "imgui_impl_win32.h"
#include "render/OrbitCamera.h"
#include "sandbox/ScenarioLibrary.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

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
    bool show_contacts = false;
    bool show_bounds = false;
    OrbitCamera camera;
    RigidBody* grabbed = nullptr;  // body held by the mouse
    Vec3 grab_local;
    float grab_distance = 0.0f;
    Vec3 grab_target;
};

AppState app;
HDC device_context = nullptr;
HGLRC render_context = nullptr;

void resetScenario();
void updateWindowTitle(HWND window);

void stepWorld() {
    if (RigidBody* body = app.grabbed) {
        // Damped spring pulling the grabbed point to the cursor.
        const Vec3 point = body->toWorld(app.grab_local);
        body->wake();
        body->applyForceAt(((app.grab_target - point) * 60.0f - body->velocityAt(point) * 10.0f) *
                           body->mass, point);
        body->angularVelocity *= 0.98f;
    }
    app.world.step(fixed_step);
}

void fireBall() {
    RigidBody& ball = scenario_detail::addSphere(app.world, app.camera.position(), 0.35f, 8.0f);
    ball.linearVelocity = app.camera.forward() * 25.0f;
}

void handleMouse(HWND window) {
    const ImGuiIO& io = ImGui::GetIO();
    if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) app.grabbed = nullptr;
    if (io.WantCaptureMouse) return;
    if (ImGui::IsMouseDown(ImGuiMouseButton_Right)) app.camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
    if (ImGui::IsMouseDown(ImGuiMouseButton_Middle)) app.camera.pan(io.MouseDelta.x, io.MouseDelta.y);
    if (io.MouseWheel != 0.0f) app.camera.zoom(io.MouseWheel);

    RECT client;
    GetClientRect(window, &client);
    const float width = static_cast<float>(std::max(1L, client.right));
    const float height = static_cast<float>(std::max(1L, client.bottom));
    const Vec3 origin = app.camera.position();
    const Vec3 ray = app.camera.rayThrough(2.0f * io.MousePos.x / width - 1.0f,
                                           1.0f - 2.0f * io.MousePos.y / height, width / height);
    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        const RayHit hit = app.world.raycast(origin, ray);
        if (hit && hit.body->isDynamic()) {
            app.grabbed = hit.body;
            app.grab_local = hit.body->toLocal(hit.point);
            app.grab_distance = hit.distance;
        }
    }
    app.grab_target = origin + ray * app.grab_distance;
}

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
    ImGui::Checkbox("Contacts", &app.show_contacts);
    ImGui::SameLine();
    ImGui::Checkbox("Bounding boxes", &app.show_bounds);
    ImGui::Text("Bodies: %zu (%zu asleep)", app.world.bodyCount(), app.world.sleepingCount());
    ImGui::Text("Candidate pairs: %zu", app.world.lastCandidatePairCount());
    ImGui::Text("Integration: %.3f ms", timings.integrationMilliseconds);
    ImGui::Text("Broad phase: %.3f ms", timings.broadPhaseMilliseconds);
    ImGui::Text("Narrow phase: %.3f ms", timings.narrowPhaseMilliseconds);
    ImGui::Text("Solver: %.3f ms", timings.solverMilliseconds);
    ImGui::Text("Quaternion drift: %.6g", stability.maxNormDrift);
    ImGui::TextColored(stability.valid ? ImVec4(0.3f, 0.9f, 0.4f, 1.0f)
                                       : ImVec4(1.0f, 0.25f, 0.2f, 1.0f),
                       "Stability: %s", stability.valid ? "valid" : "unstable");
    ImGui::TextWrapped("Left drag: grab body. Right drag: orbit. Middle drag: pan. Wheel: zoom. "
                       "F fire ball, Space pause, . single step, R reset, Tab next scenario, Esc quit");
    ImGui::End();
}

const Vec3 light_direction = Vec3(0.45f, 1.0f, 0.6f).normalized();

void vertex(const Vec3& v) { glVertex3f(v.x, v.y, v.z); }

void drawLine(const Vec3& first, const Vec3& second) {
    vertex(first);
    vertex(second);
}

void drawSphereSurface(float radius) {
    static GLuint list = 0;
    if (list == 0) {
        list = glGenLists(1);
        constexpr int rings = 12, slices = 20;
        const auto point = [&](int ring, int slice) {
            const float polar = ring * 3.14159265f / rings;
            const float around = slice * 6.28318531f / slices;
            const Vec3 n(std::sin(polar) * std::cos(around), std::cos(polar), std::sin(polar) * std::sin(around));
            glNormal3f(n.x, n.y, n.z);
            vertex(n);
        };
        glNewList(list, GL_COMPILE);
        for (int ring = 0; ring < rings; ++ring) {
            glBegin(GL_QUAD_STRIP);
            for (int slice = 0; slice <= slices; ++slice) {
                point(ring + 1, slice);
                point(ring, slice);
            }
            glEnd();
        }
        glEndList();
    }
    glPushMatrix();
    glScalef(radius, radius, radius);
    glCallList(list);
    glPopMatrix();
}

void drawSurface(const Shape& shape) {
    const Polyhedron* solid = shape.polyhedron();
    if (!solid) {
        drawSphereSurface(static_cast<const SphereShape&>(shape).radius);
        return;
    }
    for (const Polyhedron::Face& face : solid->faces) {
        glBegin(GL_POLYGON);
        glNormal3f(face.normal.x, face.normal.y, face.normal.z);
        for (int index : face.loop) vertex(solid->vertices[index]);
        glEnd();
    }
}

void drawEdges(const Shape& shape) {
    glBegin(GL_LINES);
    if (const Polyhedron* solid = shape.polyhedron()) {
        for (const Polyhedron::Edge& edge : solid->edges)
            drawLine(solid->vertices[edge.start], solid->vertices[edge.end]);
    } else {
        // One great circle makes the spin of a sphere visible.
        const float radius = static_cast<const SphereShape&>(shape).radius * 1.005f;
        for (int i = 0; i < 24; ++i) {
            const float from = i * 0.261799388f, to = from + 0.261799388f;
            drawLine(Vec3(std::cos(from), std::sin(from), 0) * radius,
                     Vec3(std::cos(to), std::sin(to), 0) * radius);
        }
    }
    glEnd();
}

void pushBodyTransform(const RigidBody& body) {
    const Mat3 r = body.orientation.toMat3();
    const float m[16] = {r.at(0, 0), r.at(1, 0), r.at(2, 0), 0, r.at(0, 1), r.at(1, 1), r.at(2, 1), 0,
                         r.at(0, 2), r.at(1, 2), r.at(2, 2), 0,
                         body.position.x, body.position.y, body.position.z, 1};
    glPushMatrix();
    glMultMatrixf(m);
}

void setBodyColor(const RigidBody& body) {
    Vec3 color(0.93f, 0.58f, 0.27f);
    if (body.isStatic) color = Vec3(0.55f, 0.62f, 0.72f);
    else if (body.isKinematic) color = Vec3(0.80f, 0.35f, 0.75f);
    else if (body.shape->type() == ShapeType::Sphere) color = Vec3(0.30f, 0.70f, 0.92f);
    else if (body.shape->type() == ShapeType::ConvexHull) color = Vec3(0.52f, 0.76f, 0.42f);
    if (body.isSleeping()) color *= 0.6f;
    if (&body == app.grabbed) color = Vec3(1.0f, 0.9f, 0.4f);
    glColor4f(color.x, color.y, color.z, body.isStatic ? 0.25f : 1.0f);
}

void applyCamera(float aspect) {
    constexpr float near_plane = 0.1f, far_plane = 200.0f;
    const float top = near_plane * app.camera.halfFovTangent;
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    glFrustum(-top * aspect, top * aspect, -top, top, near_plane, far_plane);
    const Vec3 r = app.camera.right(), u = app.camera.up(), f = app.camera.forward();
    const Vec3 eye = app.camera.position();
    const float view[16] = {r.x, u.x, -f.x, 0, r.y, u.y, -f.y, 0, r.z, u.z, -f.z, 0,
                            -r.dot(eye), -u.dot(eye), f.dot(eye), 1};
    glMatrixMode(GL_MODELVIEW);
    glLoadMatrixf(view);
    const float light[4] = {light_direction.x, light_direction.y, light_direction.z, 0};
    glLightfv(GL_LIGHT0, GL_POSITION, light);
}

void drawGround() {
    constexpr int half = 24;
    glDisable(GL_LIGHTING);
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    glBegin(GL_QUADS);
    for (int x = -half; x < half; ++x)
        for (int z = -half; z < half; ++z) {
            const float shade = ((x + z) & 1) ? 0.20f : 0.235f;
            glColor3f(shade, shade * 1.08f, shade * 1.22f);
            glVertex3f(x + 0.0f, 0, z + 0.0f);
            glVertex3f(x + 0.0f, 0, z + 1.0f);
            glVertex3f(x + 1.0f, 0, z + 1.0f);
            glVertex3f(x + 1.0f, 0, z + 0.0f);
        }
    glEnd();
    glDisable(GL_POLYGON_OFFSET_FILL);
}

// Flattens every body onto y = 0 along the light direction.
void drawShadows() {
    const float sx = -light_direction.x / light_direction.y;
    const float sz = -light_direction.z / light_direction.y;
    const float flatten[16] = {1, 0, 0, 0, sx, 0, sz, 0, 0, 0, 1, 0, 0, 0.004f, 0, 1};
    glPushMatrix();
    glMultMatrixf(flatten);
    glColor3f(0.10f, 0.11f, 0.13f);
    for (size_t index = 0; index < app.world.bodyCount(); ++index) {
        const RigidBody& body = *app.world.body(index);
        if (!body.shape || body.shape->type() == ShapeType::Plane || body.isStatic) continue;
        pushBodyTransform(body);
        drawSurface(*body.shape);
        glPopMatrix();
    }
    glPopMatrix();
}

void drawBodies(bool transparent) {
    for (size_t index = 0; index < app.world.bodyCount(); ++index) {
        const RigidBody& body = *app.world.body(index);
        if (!body.shape || body.shape->type() == ShapeType::Plane || body.isStatic != transparent) continue;
        pushBodyTransform(body);
        setBodyColor(body);
        glEnable(GL_LIGHTING);
        glEnable(GL_POLYGON_OFFSET_FILL);
        glPolygonOffset(1.0f, 1.0f);
        drawSurface(*body.shape);
        glDisable(GL_POLYGON_OFFSET_FILL);
        glDisable(GL_LIGHTING);
        if (body.isStatic) glColor4f(0.65f, 0.72f, 0.82f, 0.6f);
        else glColor4f(0.05f, 0.06f, 0.08f, 0.7f);
        drawEdges(*body.shape);
        glPopMatrix();
    }
}

void drawOverlays() {
    glColor3f(0.95f, 0.85f, 0.55f);
    glBegin(GL_LINES);
    for (const auto& joint : app.world.joints()) {
        if (const auto* rod = dynamic_cast<const DistanceJoint*>(joint.get())) {
            drawLine(rod->anchorA(), rod->anchorB());
        } else if (const auto* ball = dynamic_cast<const BallJoint*>(joint.get())) {
            drawLine(joint->a.position, ball->anchorA());
            drawLine(joint->b.position, ball->anchorB());
        }
    }
    if (app.grabbed) drawLine(app.grabbed->toWorld(app.grab_local), app.grab_target);
    if (app.show_bounds) {
        glColor3f(0.45f, 0.9f, 0.5f);
        for (size_t index = 0; index < app.world.bodyCount(); ++index) {
            broad_phase_detail::Bounds bounds;
            if (!broad_phase_detail::boundsFor(*app.world.body(index), bounds)) continue;
            const auto corner = [&](int bits) {
                return Vec3((bits & 1) ? bounds.maximum.x : bounds.minimum.x,
                            (bits & 2) ? bounds.maximum.y : bounds.minimum.y,
                            (bits & 4) ? bounds.maximum.z : bounds.minimum.z);
            };
            for (int bits = 0; bits < 8; ++bits)
                for (int axis = 1; axis < 8; axis <<= 1)
                    if (!(bits & axis)) drawLine(corner(bits), corner(bits | axis));
        }
    }
    glEnd();
    if (!app.show_contacts) return;
    glDisable(GL_DEPTH_TEST);
    glPointSize(6.0f);
    for (const ContactConstraint& contact : app.world.contacts())
        for (int i = 0; i < contact.count; ++i) {
            const Vec3& point = contact.points[i].position;
            glColor3f(1.0f, 0.25f, 0.25f);
            glBegin(GL_POINTS);
            vertex(point);
            glEnd();
            glColor3f(1.0f, 0.9f, 0.3f);
            glBegin(GL_LINES);
            drawLine(point, point - contact.normal * 0.35f);
            glEnd();
        }
    glEnable(GL_DEPTH_TEST);
}

bool worldHasGround() {
    for (size_t index = 0; index < app.world.bodyCount(); ++index) {
        const Shape* shape = app.world.body(index)->shape.get();
        if (shape && shape->type() == ShapeType::Plane) return true;
    }
    return false;
}

bool saveScreenshot(const std::string& path, int width, int height) {
    const int stride = (width * 3 + 3) & ~3;
    std::vector<unsigned char> pixels(static_cast<size_t>(stride) * height);
    glPixelStorei(GL_PACK_ALIGNMENT, 4);
    glReadPixels(0, 0, width, height, 0x80E0 /* GL_BGR_EXT */, GL_UNSIGNED_BYTE, pixels.data());
    BITMAPFILEHEADER file = {};
    BITMAPINFOHEADER info = {};
    file.bfType = 0x4D42;
    file.bfOffBits = sizeof(file) + sizeof(info);
    file.bfSize = file.bfOffBits + static_cast<DWORD>(pixels.size());
    info.biSize = sizeof(info);
    info.biWidth = width;
    info.biHeight = height;
    info.biPlanes = 1;
    info.biBitCount = 24;
    std::ofstream out(path, std::ios::binary);
    out.write(reinterpret_cast<const char*>(&file), sizeof(file));
    out.write(reinterpret_cast<const char*>(&info), sizeof(info));
    out.write(reinterpret_cast<const char*>(pixels.data()), static_cast<std::streamsize>(pixels.size()));
    return out.good();
}

void renderScene(int width, int height) {
    glViewport(0, 0, width, height);
    glClearColor(0.07f, 0.085f, 0.11f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_NORMALIZE);
    glEnable(GL_COLOR_MATERIAL);
    glEnable(GL_LIGHT0);
    glEnable(GL_LINE_SMOOTH);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    const float ambient[4] = {0.38f, 0.40f, 0.45f, 1.0f};
    glLightModelfv(GL_LIGHT_MODEL_AMBIENT, ambient);
    glLineWidth(1.4f);
    applyCamera(static_cast<float>(width) / height);

    if (worldHasGround()) {
        drawGround();
        drawShadows();
    }
    drawBodies(false);
    drawOverlays();
    glDepthMask(GL_FALSE);  // see-through walls must not hide each other
    drawBodies(true);
    glDepthMask(GL_TRUE);

    glDisable(GL_DEPTH_TEST);
    glDisable(GL_LIGHT0);
    glDisable(GL_COLOR_MATERIAL);
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());
}

void resetScenario() {
    app.grabbed = nullptr;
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
        else if (key == 'F') fireBall();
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
    format.cDepthBits = 24;
    format.iLayerType = PFD_MAIN_PLANE;
    const int pixel_format = ChoosePixelFormat(device_context, &format);
    if (pixel_format == 0 || !SetPixelFormat(device_context, pixel_format, &format)) return false;
    render_context = wglCreateContext(device_context);
    return render_context && wglMakeCurrent(device_context, render_context);
}

}

// Options for automated runs: --scenario INDEX --frames COUNT --screenshot FILE.bmp
int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR, int) {
    long frames_left = 0;  // 0 keeps the window open
    std::string screenshot;
    for (int i = 1; i + 1 < __argc; i += 2) {
        const std::string option = __argv[i];
        const std::string value = __argv[i + 1];
        if (option == "--scenario") {
            const size_t index = std::strtoul(value.c_str(), nullptr, 10);
            if (index >= scenarioDefinitions().size()) return 2;
            app.scenario_index = index;
        } else if (option == "--frames") {
            frames_left = std::strtol(value.c_str(), nullptr, 10);
        } else if (option == "--screenshot") {
            screenshot = value;
        } else {
            return 2;
        }
    }
    const bool automated = frames_left > 0;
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
    int exit_code = 0;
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
        handleMouse(window);
        ImGui::Render();

        if (automated) {
            stepWorld();
            stepWorld();
        } else if (app.paused) {
            accumulator = 0.0f;
            if (app.single_step) stepWorld();
        } else {
            for (; accumulator >= fixed_step; accumulator -= fixed_step) stepWorld();
        }
        app.single_step = false;

        RECT client;
        GetClientRect(window, &client);
        const int width = std::max(1L, client.right);
        const int height = std::max(1L, client.bottom);
        renderScene(width, height);
        if (automated && --frames_left == 0) {
            if (!screenshot.empty() && !saveScreenshot(screenshot, width, height)) exit_code = 1;
            running = false;
        }
        SwapBuffers(device_context);
        Sleep(1);
    }

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    wglMakeCurrent(nullptr, nullptr);
    if (render_context) wglDeleteContext(render_context);
    if (device_context) ReleaseDC(window, device_context);
    return exit_code;
}
