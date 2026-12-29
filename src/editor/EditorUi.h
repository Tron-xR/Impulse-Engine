#pragma once

#include "editor/Editor.h"
#include "render/SceneRenderer.h"

#include "imgui.h"

// Dockable editor panels. Call draw() between ImGui::NewFrame and ImGui::Render.
// The 3D scene is part of the Viewport panel and is drawn along with it.
class EditorUi {
public:
    explicit EditorUi(Editor& editor) : editor_(editor) {}

    static void applyTheme(float scale);
    void draw();

    ViewOptions view;
    bool wantsExit = false;

private:
    enum class Icon { Select, Move, Rotate, Play, Pause, Step, Stop };

    void shortcuts();
    void menuBar();
    void toolbar();
    void statusBar();
    void dockspace();
    void hierarchy();
    void properties();
    void bodyProperties(RigidBody& body);
    void worldSettings();
    void scenarios();
    void profiler();
    void viewport();
    static void renderViewport(const ImDrawList* list, const ImDrawCmd* command);
    void viewportInput(const ImVec2& origin, const ImVec2& size, bool hovered, bool active);
    void gizmo(const ImVec2& origin, const ImVec2& size, bool hovered);
    void axisCompass(const ImVec2& origin, const ImVec2& size);
    void createMenu();
    bool iconButton(const char* id, Icon icon, const char* tooltip, bool active, bool enabled, ImU32 color);
    float unit() const { return ImGui::GetFontSize(); }

    Editor& editor_;
    ImVec2 viewport_position_;
    ImVec2 viewport_size_;
    bool show_hierarchy_ = true;
    bool show_properties_ = true;
    bool show_world_ = true;
    bool show_scenarios_ = true;
    bool show_profiler_ = true;
    bool reset_layout_ = false;
    bool open_controls_ = false;
    char filter_[64] = "";

    int hot_axis_ = -1;     // gizmo handle under the cursor
    int active_axis_ = -1;  // gizmo handle being dragged
    float drag_start_ = 0.0f;
    Vec3 drag_position_;
    Quat drag_orientation_;

    const RigidBody* euler_body_ = nullptr;  // keeps angles steady while they are edited
    Quat euler_source_;
    Vec3 euler_degrees_;
};
