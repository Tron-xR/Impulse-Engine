// Drives the real editor panels with synthetic input. ImGui runs without a
// renderer here, so no window or GPU is needed.
#include "editor/EditorUi.h"

#include "imgui_internal.h"

#include <cmath>
#include <iostream>

namespace {

int failures = 0;
int checks = 0;

void expect(bool condition, const char* label) {
    ++checks;
    if (condition) return;
    ++failures;
    std::cout << "FAIL: " << label << '\n';
}

struct Driver {
    Editor editor;
    EditorUi ui{editor};

    void frame(int count = 1) {
        for (int i = 0; i < count; ++i) {
            ImGui::GetIO().DeltaTime = 1.0f / 60.0f;
            ImGui::NewFrame();
            ui.draw();
            ImGui::Render();
        }
    }
    void moveTo(const ImVec2& p) {
        ImGui::GetIO().AddMousePosEvent(p.x, p.y);
        frame(2);
    }
    void button(int which, bool down) {
        ImGui::GetIO().AddMouseButtonEvent(which, down);
        frame(2);
    }
    void click(const ImVec2& p) {
        moveTo(p);
        button(0, true);
        button(0, false);
    }
    void drag(int which, const ImVec2& from, const ImVec2& to) {
        moveTo(from);
        button(which, true);
        for (int i = 1; i <= 8; ++i)
            moveTo(ImVec2(from.x + (to.x - from.x) * i / 8.0f, from.y + (to.y - from.y) * i / 8.0f));
        button(which, false);
    }
    void key(ImGuiKey k) {
        ImGui::GetIO().AddKeyEvent(k, true);
        frame(2);
        ImGui::GetIO().AddKeyEvent(k, false);
        frame(2);
    }

    ImRect scene() const { return ImGui::FindWindowByName("Viewport")->InnerRect; }
    ImVec2 onScreen(const Vec3& point) const {
        const ImRect area = scene();
        float x = 0.0f, y = 0.0f;
        editor.camera.project(point, area.GetWidth() / area.GetHeight(), x, y);
        return ImVec2(area.Min.x + (x + 1.0f) * 0.5f * area.GetWidth(),
                      area.Min.y + (1.0f - y) * 0.5f * area.GetHeight());
    }
    // Centre of the n-th of the three play controls.
    ImVec2 playControl(int index) const {
        const ImGuiWindow* bar = ImGui::FindWindowByName("##toolbar");
        const float size = ImGui::GetFrameHeight() * 1.12f, gap = ImGui::GetFontSize() * 0.25f;
        return ImVec2(bar->Pos.x + bar->Size.x * 0.5f + (index - 1) * (size + gap), bar->Pos.y + bar->Size.y * 0.5f);
    }
};

}

int main() {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2(1440, 880);
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    io.ConfigErrorRecoveryEnableAssert = true;
    unsigned char* pixels = nullptr;
    int width = 0, height = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &width, &height);
    EditorUi::applyTheme(1.0f);

    Driver d;
    d.frame(4);
    for (const char* name : {"Hierarchy", "Viewport", "Properties", "Scenarios"}) {
        const ImGuiWindow* window = ImGui::FindWindowByName(name);
        expect(window && window->DockIsActive && window->DockTabIsVisible, "default layout docks and shows the panel");
    }
    expect(d.scene().GetWidth() > 600.0f && d.scene().GetHeight() > 400.0f, "viewport gets most of the space");

    d.click(d.playControl(0));
    expect(d.editor.state() == PlayState::Playing, "play button starts the simulation");
    d.editor.advance(0.1f);
    d.click(d.playControl(0));
    expect(d.editor.state() == PlayState::Paused, "the same button pauses");
    const double before = d.editor.simulatedSeconds();
    d.click(d.playControl(1));
    expect(d.editor.simulatedSeconds() > before && d.editor.state() == PlayState::Paused, "step advances one step");
    d.click(d.playControl(2));
    expect(d.editor.state() == PlayState::Edit && d.editor.simulatedSeconds() == 0.0, "stop returns to editing");
    d.key(ImGuiKey_Space);
    expect(d.editor.state() == PlayState::Playing, "space plays");
    d.editor.stop();

    d.editor.newScene();
    RigidBody& box = d.editor.create(Preset::Box, Vec3(0, 1.5f, 0));
    d.editor.selected = nullptr;
    d.editor.frameAll();
    d.editor.camera.distance = 12.0f;
    d.frame(2);
    d.click(d.onScreen(box.position));
    expect(d.editor.selected == &box, "clicking a body selects it");

    const float reach = (box.position - d.editor.camera.position()).length() * d.editor.camera.halfFovTangent * 0.26f;
    d.drag(0, d.onScreen(box.position + Vec3(reach * 0.8f, 0, 0)), d.onScreen(box.position + Vec3(reach * 0.8f + 1.0f, 0, 0)));
    expect(std::abs(box.position.x - 1.0f) < 0.05f, "dragging the red arrow moves the body along x");
    expect(box.position.y == 1.5f && box.position.z == 0.0f, "other axes stay put");

    d.key(ImGuiKey_E);
    expect(d.editor.tool == Tool::Rotate, "E picks the rotate tool");
    const float ring = (box.position - d.editor.camera.position()).length() * d.editor.camera.halfFovTangent * 0.26f;
    const auto on_ring = [&](float angle) {  // around the y axis, near side
        return d.onScreen(box.position + Quat::fromAxisAngle(Vec3(0, 1, 0), angle).rotate(Vec3(0, 0, ring)));
    };
    d.drag(0, on_ring(0.5f), on_ring(0.9f));
    const Vec3 turned = box.orientation.rotate(Vec3(0, 0, 1));
    expect(std::abs(std::atan2(turned.x, turned.z) - 0.4f) < 0.05f, "dragging the green ring turns the body about y");

    const float yaw = d.editor.camera.yaw;
    const ImVec2 empty(d.scene().Min.x + 60.0f, d.scene().Max.y - 60.0f);
    d.drag(1, empty, ImVec2(empty.x + 80.0f, empty.y));
    expect(d.editor.camera.yaw != yaw, "right drag orbits the camera");
    const float distance = d.editor.camera.distance;
    d.moveTo(empty);
    io.AddMouseWheelEvent(0, 2.0f);
    d.frame(2);
    expect(d.editor.camera.distance < distance, "wheel zooms");
    d.click(empty);
    expect(!d.editor.selected, "clicking empty space clears the selection");

    d.editor.play();
    d.moveTo(d.onScreen(box.position));
    d.button(0, true);
    expect(d.editor.grabbed() == &box, "pressing on a body while playing grabs it");
    d.button(0, false);
    expect(!d.editor.grabbed(), "releasing lets go");
    d.editor.stop();

    d.editor.selected = &box;
    d.key(ImGuiKey_Delete);
    expect(d.editor.world.bodyCount() == 1, "delete removes the selection");

    const ImGuiWindow* cards = ImGui::FindWindowByName("Scenarios");
    d.click(ImVec2(cards->InnerRect.Min.x + ImGui::GetFontSize() * 12.0f, cards->InnerRect.Min.y + ImGui::GetFontSize() * 3.0f));
    expect(d.editor.scenario == static_cast<size_t>(ScenarioId::SingleBounce), "clicking a card loads that scenario");

    // Every scenario and panel must draw without tripping an ImGui assertion.
    for (size_t i = 0; i < scenarioDefinitions().size(); ++i) {
        d.editor.load(i);
        for (size_t body = 0; body < d.editor.world.bodyCount(); body += 5) {
            d.editor.selected = d.editor.world.body(body);
            d.frame();
        }
        d.editor.play();
        d.editor.advance(0.1f);
        for (const char* name : {"Profiler", "World", "Scenarios", "Properties"}) {
            ImGui::SetWindowFocus(name);
            d.frame(2);
        }
        d.editor.stop();
    }

    ImGui::DestroyContext();
    std::cout << checks << " checks, " << failures << " failures\n";
    return failures == 0 ? 0 : 1;
}
