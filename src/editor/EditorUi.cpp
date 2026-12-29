#include "editor/EditorUi.h"

#include "editor/Gizmo.h"

#include "imgui_internal.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iterator>

namespace {

constexpr float degrees = 57.2957795f;

const ImU32 accent = IM_COL32(0x33, 0x8c, 0xed, 255);
const ImU32 good = IM_COL32(0x4c, 0xc3, 0x6a, 255);
const ImU32 bad = IM_COL32(0xeb, 0x62, 0x63, 255);
const ImU32 ink = IM_COL32(222, 225, 230, 255);
const ImU32 ink_muted = IM_COL32(146, 152, 162, 255);
const ImU32 axis_colors[3] = {IM_COL32(0xe0, 0x4f, 0x55, 255), IM_COL32(0x5f, 0xb8, 0x4c, 255),
                              IM_COL32(0x45, 0x7f, 0xe6, 255)};
const Vec3 axes[3] = {Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1)};

ImU32 fade(ImU32 color, float alpha) {
    return (color & ~IM_COL32_A_MASK) | (static_cast<ImU32>(alpha * 255.0f) << IM_COL32_A_SHIFT);
}

void tooltip(const char* text) {
    if (ImGui::IsItemHovered(ImGuiHoveredFlags_ForTooltip | ImGuiHoveredFlags_AllowWhenDisabled))
        ImGui::SetTooltip("%s", text);
}

// Two-column table: label on the left, widget filling the right.
bool beginFields(const char* id) {
    if (!ImGui::BeginTable(id, 2, ImGuiTableFlags_NoSavedSettings)) return false;
    ImGui::TableSetupColumn("label", ImGuiTableColumnFlags_WidthFixed, ImGui::GetFontSize() * 6.2f);
    ImGui::TableSetupColumn("value", ImGuiTableColumnFlags_WidthStretch);
    return true;
}

void field(const char* label) {
    ImGui::TableNextRow();
    ImGui::TableNextColumn();
    ImGui::AlignTextToFramePadding();
    ImGui::PushStyleColor(ImGuiCol_Text, ink_muted);
    ImGui::TextUnformatted(label);
    ImGui::PopStyleColor();
    ImGui::TableNextColumn();
    ImGui::SetNextItemWidth(-FLT_MIN);
}

bool dragField(const char* label, float& value, float speed, float low, float high, const char* format) {
    field(label);
    ImGui::PushID(label);
    const bool changed = ImGui::DragFloat("##value", &value, speed, low, high, format,
                                          ImGuiSliderFlags_AlwaysClamp);
    ImGui::PopID();
    return changed;
}

// Three drag boxes, each marked with its axis colour. Double-click types a value.
bool vectorField(const char* label, Vec3& value, float speed, const char* format = "%.2f",
                 float low = 0.0f, float high = 0.0f) {
    field(label);
    ImGui::PushID(label);
    const float spacing = ImGui::GetStyle().ItemInnerSpacing.x;
    const float width = (ImGui::GetContentRegionAvail().x - 2.0f * spacing) / 3.0f;
    float* components[3] = {&value.x, &value.y, &value.z};
    static const char* ids[3] = {"##x", "##y", "##z"};
    bool changed = false;
    for (int i = 0; i < 3; ++i) {
        if (i > 0) ImGui::SameLine(0.0f, spacing);
        ImGui::SetNextItemWidth(width);
        changed |= ImGui::DragFloat(ids[i], components[i], speed, low, high, format,
                                    low < high ? ImGuiSliderFlags_AlwaysClamp : 0);
        const ImVec2 low_corner = ImGui::GetItemRectMin(), high_corner = ImGui::GetItemRectMax();
        ImGui::GetWindowDrawList()->AddRectFilled(
            low_corner, ImVec2(low_corner.x + ImGui::GetFontSize() * 0.2f, high_corner.y),
            axis_colors[i], ImGui::GetStyle().FrameRounding, ImDrawFlags_RoundCornersLeft);
    }
    ImGui::PopID();
    return changed;
}

bool section(const char* title) {
    ImGui::Spacing();
    return ImGui::CollapsingHeader(title, ImGuiTreeNodeFlags_DefaultOpen);
}

void shapeIcon(ImDrawList& draw, const ImVec2& c, float r, const RigidBody& body, ImU32 color) {
    if (!body.shape) return;
    switch (body.shape->type()) {
    case ShapeType::Sphere: draw.AddCircleFilled(c, r, color); break;
    case ShapeType::Box:
        draw.AddRectFilled(ImVec2(c.x - r * 0.9f, c.y - r * 0.9f), ImVec2(c.x + r * 0.9f, c.y + r * 0.9f),
                           color, r * 0.2f);
        break;
    case ShapeType::ConvexHull: draw.AddNgonFilled(c, r * 1.1f, color, 5); break;
    case ShapeType::Plane:
        draw.AddRectFilled(ImVec2(c.x - r * 1.1f, c.y + r * 0.2f), ImVec2(c.x + r * 1.1f, c.y + r * 0.7f), color);
        break;
    }
}

ImU32 bodyColor(const RigidBody& body) {
    if (body.isStatic) return IM_COL32(150, 163, 184, 255);
    if (body.isKinematic) return IM_COL32(184, 107, 204, 255);
    if (body.shape && body.shape->type() == ShapeType::Sphere) return IM_COL32(77, 158, 237, 255);
    if (body.shape && body.shape->type() == ShapeType::ConvexHull) return IM_COL32(102, 184, 140, 255);
    return IM_COL32(230, 143, 71, 255);
}

bool contains(const std::string& text, const char* needle) {
    const auto same = [](char a, char b) {
        return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
    };
    return std::search(text.begin(), text.end(), needle, needle + std::strlen(needle), same) != text.end();
}

// Small picture of what a scenario contains.
void scenarioArt(ImDrawList& draw, const ImVec2& c, float s, ScenarioId id) {
    const ImU32 box = IM_COL32(230, 143, 71, 255), ball = IM_COL32(77, 158, 237, 255);
    const ImU32 hull = IM_COL32(102, 184, 140, 255), fixed = IM_COL32(150, 163, 184, 255);
    const auto rect = [&](float x, float y, float w, float h, ImU32 color) {
        draw.AddRectFilled(ImVec2(c.x + (x - w) * s, c.y - (y + h) * s),
                           ImVec2(c.x + (x + w) * s, c.y - (y - h) * s), color, s * 0.05f);
    };
    const auto disc = [&](float x, float y, float r, ImU32 color) {
        draw.AddCircleFilled(ImVec2(c.x + x * s, c.y - y * s), r * s, color);
    };
    const auto line = [&](float x1, float y1, float x2, float y2, ImU32 color) {
        draw.AddLine(ImVec2(c.x + x1 * s, c.y - y1 * s), ImVec2(c.x + x2 * s, c.y - y2 * s), color, s * 0.07f);
    };
    line(-1.6f, -0.85f, 1.6f, -0.85f, fade(fixed, 0.5f));
    switch (id) {
    case ScenarioId::EmptyWorld: break;
    case ScenarioId::SingleBounce:
        for (int i = 0; i < 4; ++i)
            disc(-1.0f + i * 0.6f, std::abs(std::cos(i * 0.9f)) - 0.45f, 0.22f, fade(ball, 0.25f + i * 0.25f));
        break;
    case ScenarioId::BoxStack:
        for (int i = 0; i < 5; ++i) rect(0, -0.66f + i * 0.37f, 0.17f, 0.17f, box);
        break;
    case ScenarioId::SpherePit:
    case ScenarioId::HighRestitutionChaos:
        rect(-1.2f, -0.2f, 0.05f, 0.65f, fixed);
        rect(1.2f, -0.2f, 0.05f, 0.65f, fixed);
        for (int i = 0; i < 12; ++i) {
            const bool chaos = id == ScenarioId::HighRestitutionChaos;
            disc(-0.85f + (i % 5) * 0.42f, -0.65f + (i / 5) * 0.38f + (chaos ? 0.35f * (i * 7 % 4) : 0.0f), 0.18f, ball);
        }
        break;
    case ScenarioId::Pyramid:
        for (int row = 0; row < 4; ++row)
            for (int i = 0; i < 4 - row; ++i)
                rect((i - (3 - row) * 0.5f) * 0.44f, -0.64f + row * 0.42f, 0.2f, 0.19f, box);
        break;
    case ScenarioId::OrbitingBodies:
        draw.AddCircle(ImVec2(c.x, c.y), s * 0.8f, fade(fixed, 0.5f), 0, s * 0.05f);
        disc(0, 0, 0.28f, fixed);
        for (int i = 0; i < 5; ++i) disc(0.8f * std::cos(i * 1.257f), 0.8f * std::sin(i * 1.257f), 0.13f, ball);
        break;
    case ScenarioId::FrictionRamp:
        draw.AddTriangleFilled(ImVec2(c.x - 1.2f * s, c.y - 0.3f * s), ImVec2(c.x - 1.2f * s, c.y + 0.8f * s),
                               ImVec2(c.x + 1.2f * s, c.y + 0.8f * s), fixed);
        for (int i = 0; i < 3; ++i) disc(-0.8f + i * 0.6f, 0.35f - i * 0.275f, 0.18f, ball);
        break;
    case ScenarioId::TumblingBoxes:
        for (int i = 0; i < 4; ++i)
            draw.AddNgonFilled(ImVec2(c.x + (-0.9f + i * 0.6f) * s, c.y - ((i % 2) * 0.7f - 0.3f) * s),
                               s * 0.28f, box, 4);
        break;
    case ScenarioId::MixedShapesMosaic:
        for (int i = 0; i < 8; ++i) {
            const float x = -0.75f + (i % 4) * 0.5f, y = -0.6f + (i / 4) * 0.5f;
            if ((i + i / 4) % 2) rect(x, y, 0.19f, 0.19f, box);
            else disc(x, y, 0.2f, ball);
        }
        break;
    case ScenarioId::ExplosionImpulse:
        for (int i = 0; i < 9; ++i) {
            const float x = std::cos(i * 0.698f), y = std::sin(i * 0.698f);
            line(x * 0.25f, y * 0.25f, x * 0.55f, y * 0.55f, fade(ball, 0.5f));
            disc(x * 0.72f, y * 0.72f, 0.13f, ball);
        }
        break;
    case ScenarioId::ConvexRubble:
        for (int i = 0; i < 6; ++i)
            draw.AddNgonFilled(ImVec2(c.x + (-0.7f + (i % 3) * 0.6f + (i / 3) * 0.3f) * s, c.y - (-0.52f + (i / 3) * 0.55f) * s),
                               s * 0.33f, i % 2 ? hull : fade(hull, 0.75f), 5 + i % 3);
        break;
    case ScenarioId::RopeBridge:
        rect(-1.2f, -0.35f, 0.2f, 0.5f, fixed);
        rect(1.2f, -0.35f, 0.2f, 0.5f, fixed);
        for (int i = 0; i < 6; ++i) {
            const float x = -0.8f + i * 0.32f;
            rect(x, 0.05f - 0.35f * (1.0f - x * x), 0.13f, 0.05f, box);
        }
        break;
    case ScenarioId::WreckingBall:
        line(-0.2f, 1.0f, -0.75f, 0.0f, fixed);
        disc(-0.8f, -0.1f, 0.3f, ball);
        for (int i = 0; i < 8; ++i) rect(0.4f + (i % 2) * 0.36f, -0.66f + (i / 2) * 0.36f, 0.165f, 0.165f, box);
        break;
    case ScenarioId::Dominoes:
        for (int i = 0; i < 6; ++i) {
            const float lean = std::max(0.0f, 0.45f - i * 0.16f), x = -1.0f + i * 0.4f;
            line(x, -0.75f, x + lean, 0.35f - lean * 0.6f, box);
        }
        break;
    case ScenarioId::SpinningPaddle:
        draw.AddLine(ImVec2(c.x - 0.8f * s, c.y + 0.35f * s), ImVec2(c.x + 0.8f * s, c.y - 0.35f * s),
                     IM_COL32(184, 107, 204, 255), s * 0.18f);
        disc(-0.35f, 0.5f, 0.17f, ball);
        rect(0.4f, -0.4f, 0.16f, 0.16f, box);
        break;
    }
}

}

void EditorUi::applyTheme(float scale) {
    ImGuiStyle& style = ImGui::GetStyle();
    style = ImGuiStyle();
    ImGui::StyleColorsDark(&style);
    style.WindowPadding = ImVec2(10, 8);
    style.FramePadding = ImVec2(8, 4);
    style.CellPadding = ImVec2(4, 3);
    style.ItemSpacing = ImVec2(8, 5);
    style.ItemInnerSpacing = ImVec2(5, 4);
    style.ScrollbarSize = 11;
    style.WindowBorderSize = 0;
    style.PopupBorderSize = 1;
    style.FrameRounding = 4;
    style.PopupRounding = 6;
    style.GrabRounding = 4;
    style.ScrollbarRounding = 6;
    style.TabRounding = 4;
    style.TabBarOverlineSize = 2;
    style.DockingSeparatorSize = 2;
    style.WindowMenuButtonPosition = ImGuiDir_None;
    style.ScaleAllSizes(scale);

    const auto set = [&style](int slot, int r, int g, int b, float a = 1.0f) {
        style.Colors[slot] = ImVec4(r / 255.0f, g / 255.0f, b / 255.0f, a);
    };
    set(ImGuiCol_Text, 222, 225, 230);
    set(ImGuiCol_TextDisabled, 146, 152, 162);
    for (int slot : {ImGuiCol_WindowBg, ImGuiCol_TabSelected, ImGuiCol_TabDimmedSelected}) set(slot, 27, 29, 33);
    for (int slot : {ImGuiCol_TitleBg, ImGuiCol_TitleBgActive, ImGuiCol_TitleBgCollapsed, ImGuiCol_Tab,
                     ImGuiCol_TabDimmed, ImGuiCol_MenuBarBg, ImGuiCol_DockingEmptyBg}) set(slot, 19, 20, 23);
    set(ImGuiCol_PopupBg, 33, 35, 40);
    set(ImGuiCol_Border, 52, 55, 62);
    set(ImGuiCol_Separator, 14, 15, 17);
    set(ImGuiCol_SeparatorHovered, 51, 140, 237, 0.6f);
    set(ImGuiCol_SeparatorActive, 51, 140, 237);
    for (int slot : {ImGuiCol_FrameBg, ImGuiCol_Button, ImGuiCol_Header}) set(slot, 42, 45, 51);
    for (int slot : {ImGuiCol_FrameBgHovered, ImGuiCol_ButtonHovered, ImGuiCol_HeaderHovered, ImGuiCol_TabHovered})
        set(slot, 56, 60, 68);
    for (int slot : {ImGuiCol_FrameBgActive, ImGuiCol_ButtonActive, ImGuiCol_HeaderActive}) set(slot, 66, 71, 81);
    set(ImGuiCol_TabSelectedOverline, 51, 140, 237);
    set(ImGuiCol_TabDimmedSelectedOverline, 70, 75, 85);
    set(ImGuiCol_CheckMark, 51, 140, 237);
    set(ImGuiCol_SliderGrab, 51, 140, 237);
    set(ImGuiCol_SliderGrabActive, 94, 167, 245);
    set(ImGuiCol_TextSelectedBg, 51, 140, 237, 0.4f);
    set(ImGuiCol_NavCursor, 51, 140, 237);
    set(ImGuiCol_DockingPreview, 51, 140, 237, 0.5f);
    set(ImGuiCol_ScrollbarBg, 0, 0, 0, 0.0f);
}

void EditorUi::draw() {
    shortcuts();
    menuBar();
    toolbar();
    statusBar();
    dockspace();
    if (show_hierarchy_) hierarchy();
    if (show_world_) worldSettings();
    if (show_properties_) properties();
    if (show_profiler_) profiler();
    if (show_scenarios_) scenarios();
    viewport();

    if (open_controls_) ImGui::OpenPopup("Controls");
    open_controls_ = false;
    ImGui::SetNextWindowPos(ImGui::GetMainViewport()->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
    if (ImGui::BeginPopupModal("Controls", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        static const char* rows[][2] = {
            {"Left click", "Select a body"}, {"Left drag while playing", "Pull a body"},
            {"Right drag", "Orbit"}, {"Middle drag", "Pan"}, {"Wheel", "Zoom"},
            {"Q / W / E", "Select, move, rotate"}, {"Hold Ctrl", "Snap while moving or rotating"},
            {"Space", "Play or pause"}, {".", "Single step"}, {"Shift + Space", "Stop and restore the scene"},
            {"F", "Focus the selection"}, {"Home", "Show the whole scene"}, {"B", "Fire a ball"},
            {"Ctrl + D", "Duplicate"}, {"Delete", "Delete"}, {"Esc", "Clear the selection"}};
        if (ImGui::BeginTable("controls", 2)) {
            for (const auto& row : rows) {
                ImGui::TableNextColumn();
                ImGui::TextUnformatted(row[0]);
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", row[1]);
            }
            ImGui::EndTable();
        }
        ImGui::Spacing();
        if (ImGui::Button("Close", ImVec2(-FLT_MIN, 0)) || ImGui::IsKeyPressed(ImGuiKey_Escape))
            ImGui::CloseCurrentPopup();
        ImGui::EndPopup();
    }
}

void EditorUi::shortcuts() {
    const ImGuiIO& io = ImGui::GetIO();
    if (io.WantTextInput || ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup)) return;
    const auto pressed = [](ImGuiKey key) { return ImGui::IsKeyPressed(key, false); };
    if (io.KeyCtrl) {
        if (pressed(ImGuiKey_D)) editor_.duplicateSelected();
        if (pressed(ImGuiKey_N)) editor_.newScene();
        return;
    }
    if (pressed(ImGuiKey_Space)) {
        if (io.KeyShift) editor_.stop();
        else if (editor_.state() == PlayState::Playing) editor_.pause();
        else editor_.play();
    }
    if (ImGui::IsKeyPressed(ImGuiKey_Period)) editor_.stepOnce();
    if (pressed(ImGuiKey_Q)) editor_.tool = Tool::Select;
    if (pressed(ImGuiKey_W)) editor_.tool = Tool::Move;
    if (pressed(ImGuiKey_E)) editor_.tool = Tool::Rotate;
    if (pressed(ImGuiKey_F)) editor_.focusSelected();
    if (pressed(ImGuiKey_Home)) editor_.frameAll();
    if (pressed(ImGuiKey_B)) editor_.fireBall();
    if (pressed(ImGuiKey_Delete)) editor_.deleteSelected();
    if (pressed(ImGuiKey_Escape)) editor_.selected = nullptr;
}

void EditorUi::createMenu() {
    static const std::pair<const char*, Preset> presets[] = {
        {"Sphere", Preset::Sphere}, {"Box", Preset::Box}, {"Plank", Preset::Plank}, {"Rock", Preset::Rock}};
    for (const auto& preset : presets)
        if (ImGui::MenuItem(preset.first))
            editor_.create(preset.second, Vec3(editor_.camera.target.x,
                                               std::max(editor_.camera.target.y, 0.0f) + 1.5f, editor_.camera.target.z));
}

void EditorUi::menuBar() {
    if (!ImGui::BeginMainMenuBar()) return;
    if (ImGui::BeginMenu("File")) {
        if (ImGui::MenuItem("New scene", "Ctrl+N")) editor_.newScene();
        if (ImGui::MenuItem("Reload scenario")) editor_.load(editor_.scenario);
        ImGui::Separator();
        if (ImGui::MenuItem("Exit", "Alt+F4")) wantsExit = true;
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Edit")) {
        if (ImGui::MenuItem("Duplicate", "Ctrl+D", false, editor_.selected != nullptr)) editor_.duplicateSelected();
        if (ImGui::MenuItem("Delete", "Del", false, editor_.canDelete())) editor_.deleteSelected();
        ImGui::Separator();
        if (ImGui::MenuItem("Focus selection", "F", false, editor_.selected != nullptr)) editor_.focusSelected();
        if (ImGui::MenuItem("Show whole scene", "Home")) editor_.frameAll();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Create")) {
        createMenu();
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Window")) {
        ImGui::MenuItem("Hierarchy", nullptr, &show_hierarchy_);
        ImGui::MenuItem("Properties", nullptr, &show_properties_);
        ImGui::MenuItem("World", nullptr, &show_world_);
        ImGui::MenuItem("Scenarios", nullptr, &show_scenarios_);
        ImGui::MenuItem("Profiler", nullptr, &show_profiler_);
        ImGui::Separator();
        if (ImGui::MenuItem("Reset layout")) {
            show_hierarchy_ = show_properties_ = show_world_ = show_scenarios_ = show_profiler_ = true;
            reset_layout_ = true;
        }
        ImGui::EndMenu();
    }
    if (ImGui::BeginMenu("Help")) {
        if (ImGui::MenuItem("Controls")) open_controls_ = true;
        ImGui::EndMenu();
    }
    ImGui::EndMainMenuBar();
}

bool EditorUi::iconButton(const char* id, Icon icon, const char* text, bool active, bool enabled, ImU32 color) {
    const float size = ImGui::GetFrameHeight() * 1.12f;
    const ImVec2 corner = ImGui::GetCursorScreenPos();
    ImGui::BeginDisabled(!enabled);
    const bool clicked = ImGui::InvisibleButton(id, ImVec2(size, size));
    const bool hovered = ImGui::IsItemHovered();
    const bool held = ImGui::IsItemActive();
    const bool focused = ImGui::IsItemFocused() && ImGui::GetIO().NavVisible;
    ImGui::EndDisabled();
    tooltip(text);

    ImDrawList& draw = *ImGui::GetWindowDrawList();
    const ImVec2 far_corner(corner.x + size, corner.y + size);
    const float rounding = ImGui::GetStyle().FrameRounding;
    if (active) draw.AddRectFilled(corner, far_corner, fade(accent, 0.32f), rounding);
    else if (held || hovered) draw.AddRectFilled(corner, far_corner, ImGui::GetColorU32(ImGuiCol_ButtonHovered), rounding);
    if (focused) draw.AddRect(corner, far_corner, accent, rounding);

    if (!enabled) color = fade(ink_muted, 0.35f);
    const ImVec2 c(corner.x + size * 0.5f, corner.y + size * 0.5f);
    const float r = size * 0.24f, thick = std::max(1.5f, size * 0.06f);
    const auto at = [&](float x, float y) { return ImVec2(c.x + x * r, c.y + y * r); };
    switch (icon) {
    case Icon::Select: {
        const ImVec2 arrow[] = {at(-0.7f, -1.2f), at(-0.7f, 0.9f), at(-0.15f, 0.4f), at(0.9f, 0.35f)};
        draw.AddTriangleFilled(arrow[0], arrow[1], arrow[2], color);
        draw.AddTriangleFilled(arrow[0], arrow[2], arrow[3], color);
        draw.AddLine(at(0.0f, 0.3f), at(0.45f, 1.25f), color, thick);
        break;
    }
    case Icon::Move:
        for (int i = 0; i < 4; ++i) {
            const float x = i == 0 ? 1.0f : i == 1 ? -1.0f : 0.0f, y = i == 2 ? 1.0f : i == 3 ? -1.0f : 0.0f;
            draw.AddLine(c, at(x, y), color, thick);
            draw.AddTriangleFilled(at(x * 1.45f, y * 1.45f), at(x * 0.85f + y * 0.45f, y * 0.85f - x * 0.45f),
                                   at(x * 0.85f - y * 0.45f, y * 0.85f + x * 0.45f), color);
        }
        break;
    case Icon::Rotate:
        draw.PathArcTo(c, r * 1.05f, -0.9f, 4.0f, 24);
        draw.PathStroke(color, 0, thick);
        draw.AddTriangleFilled(at(0.1f, -1.05f), at(1.2f, -1.15f), at(0.85f, -0.1f), color);
        break;
    case Icon::Play: draw.AddTriangleFilled(at(-0.75f, -1.1f), at(-0.75f, 1.1f), at(1.2f, 0), color); break;
    case Icon::Pause:
        draw.AddRectFilled(at(-0.9f, -1), at(-0.25f, 1), color, 1.0f);
        draw.AddRectFilled(at(0.25f, -1), at(0.9f, 1), color, 1.0f);
        break;
    case Icon::Step:
        draw.AddTriangleFilled(at(-1, -1), at(-1, 1), at(0.5f, 0), color);
        draw.AddRectFilled(at(0.6f, -1), at(1.05f, 1), color, 1.0f);
        break;
    case Icon::Stop: draw.AddRectFilled(at(-0.95f, -0.95f), at(0.95f, 0.95f), color, r * 0.2f); break;
    }
    return clicked && enabled;
}

void EditorUi::toolbar() {
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings;
    const float button = ImGui::GetFrameHeight() * 1.12f;
    const float height = button + ImGui::GetStyle().WindowPadding.y;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,
                        ImVec2(ImGui::GetStyle().WindowPadding.x, ImGui::GetStyle().WindowPadding.y * 0.5f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    if (ImGui::BeginViewportSideBar("##toolbar", ImGui::GetMainViewport(), ImGuiDir_Up, height, flags)) {
        const PlayState state = editor_.state();
        const float gap = unit() * 0.25f;
        if (iconButton("select", Icon::Select, "Select (Q)", editor_.tool == Tool::Select, true, ink))
            editor_.tool = Tool::Select;
        ImGui::SameLine(0, gap);
        if (iconButton("move", Icon::Move, "Move (W)", editor_.tool == Tool::Move, true, ink))
            editor_.tool = Tool::Move;
        ImGui::SameLine(0, gap);
        if (iconButton("rotate", Icon::Rotate, "Rotate (E)", editor_.tool == Tool::Rotate, true, ink))
            editor_.tool = Tool::Rotate;

        ImGui::SameLine();
        ImGui::SetCursorPosX((ImGui::GetWindowWidth() - 3.0f * button - 2.0f * gap) * 0.5f);
        if (state == PlayState::Playing) {
            if (iconButton("play", Icon::Pause, "Pause (Space)", true, true, ink)) editor_.pause();
        } else if (iconButton("play", Icon::Play, state == PlayState::Paused ? "Resume (Space)" : "Play (Space)",
                              false, true, good)) {
            editor_.play();
        }
        ImGui::SameLine(0, gap);
        if (iconButton("step", Icon::Step, "Step once (.)", false, state != PlayState::Playing, ink)) editor_.stepOnce();
        ImGui::SameLine(0, gap);
        if (iconButton("stop", Icon::Stop, "Stop and restore the scene (Shift+Space)", false,
                       state != PlayState::Edit, bad)) editor_.stop();

        const float width = unit() * 7.0f;
        ImGui::SameLine(ImGui::GetWindowWidth() - width - ImGui::GetStyle().WindowPadding.x);
        ImGui::SetCursorPosY((ImGui::GetWindowHeight() - ImGui::GetFrameHeight()) * 0.5f);
        ImGui::SetNextItemWidth(width);
        ImGui::DragFloat("##speed", &editor_.timeScale, 0.005f, 0.05f, 2.0f, "Speed %.2fx", ImGuiSliderFlags_AlwaysClamp);
        tooltip("Simulation speed. Drag sideways, or double-click to type.");
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
}

void EditorUi::statusBar() {
    const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoSavedSettings;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(ImGui::GetStyle().WindowPadding.x, unit() * 0.2f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1, 1));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, ImGui::GetStyleColorVec4(ImGuiCol_MenuBarBg));
    if (ImGui::BeginViewportSideBar("##status", ImGui::GetMainViewport(), ImGuiDir_Down, unit() * 1.5f, flags)) {
        static const char* names[] = {"Editing", "Playing", "Paused"};
        const ImU32 colors[] = {ink_muted, good, IM_COL32(0xd2, 0x8e, 0x05, 255)};
        const int state = static_cast<int>(editor_.state());
        const ImVec2 dot = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddCircleFilled(ImVec2(dot.x + unit() * 0.3f, dot.y + unit() * 0.55f),
                                                    unit() * 0.25f, colors[state]);
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + unit() * 0.9f);
        ImGui::Text("%s", names[state]);
        ImGui::SameLine(0, unit() * 1.5f);
        ImGui::TextDisabled("%s", scenarioDefinitions()[editor_.scenario].name);
        ImGui::SameLine(0, unit() * 1.5f);
        ImGui::TextDisabled("%.2f s", editor_.simulatedSeconds());
        char text[96];
        std::snprintf(text, sizeof(text), "%zu bodies, %zu asleep     %.0f FPS", editor_.world.bodyCount(),
                      editor_.world.sleepingCount(), ImGui::GetIO().Framerate);
        ImGui::SameLine(ImGui::GetWindowWidth() - ImGui::CalcTextSize(text).x - ImGui::GetStyle().WindowPadding.x);
        ImGui::TextDisabled("%s", text);
    }
    ImGui::End();
    ImGui::PopStyleColor();
    ImGui::PopStyleVar(2);
}

void EditorUi::dockspace() {
    const ImGuiViewport* window = ImGui::GetMainViewport();
    const ImGuiID root = ImGui::GetID("editor");
    if (reset_layout_ || !ImGui::DockBuilderGetNode(root)) {
        reset_layout_ = false;
        ImGui::DockBuilderRemoveNode(root);
        ImGui::DockBuilderAddNode(root, ImGuiDockNodeFlags_DockSpace);
        ImGui::DockBuilderSetNodeSize(root, window->WorkSize);
        ImGuiID center = root;
        const ImGuiID right = ImGui::DockBuilderSplitNode(center, ImGuiDir_Right, 0.23f, nullptr, &center);
        const ImGuiID bottom = ImGui::DockBuilderSplitNode(center, ImGuiDir_Down, 0.27f, nullptr, &center);
        const ImGuiID left = ImGui::DockBuilderSplitNode(center, ImGuiDir_Left, 0.21f, nullptr, &center);
        ImGui::DockBuilderDockWindow("Viewport", center);
        ImGui::DockBuilderDockWindow("Hierarchy", left);
        ImGui::DockBuilderDockWindow("Properties", right);
        ImGui::DockBuilderDockWindow("World", right);
        ImGui::DockBuilderDockWindow("Scenarios", bottom);
        ImGui::DockBuilderDockWindow("Profiler", bottom);
        const auto open_tab = [](ImGuiID node, const char* name) {
            ImGui::DockBuilderGetNode(node)->SelectedTabId = ImHashStr("#TAB", 0, ImHashStr(name));
        };
        open_tab(right, "Properties");
        open_tab(bottom, "Scenarios");
        ImGui::DockBuilderFinish(root);
    }
    ImGui::DockSpaceOverViewport(root, window);
}

void EditorUi::hierarchy() {
    if (ImGui::Begin("Hierarchy", &show_hierarchy_)) {
        const float add_width = ImGui::CalcTextSize("Add").x + ImGui::GetStyle().FramePadding.x * 2.0f;
        ImGui::SetNextItemWidth(-add_width - ImGui::GetStyle().ItemSpacing.x);
        ImGui::InputTextWithHint("##filter", "Search bodies", filter_, sizeof(filter_));
        ImGui::SameLine();
        if (ImGui::Button("Add")) ImGui::OpenPopup("create");
        if (ImGui::BeginPopup("create")) {
            createMenu();
            ImGui::EndPopup();
        }

        std::vector<size_t> rows;
        for (size_t i = 0; i < editor_.world.bodyCount(); ++i)
            if (contains(Editor::label(*editor_.world.body(i), i), filter_)) rows.push_back(i);

        if (ImGui::BeginChild("bodies")) {
            if (rows.empty()) ImGui::TextDisabled(filter_[0] ? "No matching bodies" : "The scene is empty");
            bool duplicate = false, remove = false;
            ImGui::PushStyleColor(ImGuiCol_Header, fade(accent, 0.35f));
            ImGuiListClipper clipper;
            clipper.Begin(static_cast<int>(rows.size()));
            while (clipper.Step())
                for (int row = clipper.DisplayStart; row < clipper.DisplayEnd; ++row) {
                    const size_t index = rows[row];
                    RigidBody& body = *editor_.world.body(index);
                    ImGui::PushID(&body);
                    const ImVec2 corner = ImGui::GetCursorScreenPos();
                    const float height = ImGui::GetTextLineHeight();
                    if (ImGui::Selectable("##row", editor_.selected == &body,
                                          ImGuiSelectableFlags_AllowDoubleClick)) {
                        editor_.selected = &body;
                        if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) editor_.focusSelected();
                    }
                    if (ImGui::BeginPopupContextItem()) {
                        editor_.selected = &body;
                        if (ImGui::MenuItem("Focus", "F")) editor_.focusSelected();
                        if (ImGui::MenuItem("Duplicate", "Ctrl+D")) duplicate = true;
                        if (ImGui::MenuItem("Delete", "Del", false, editor_.canDelete())) remove = true;
                        ImGui::EndPopup();
                    }
                    ImDrawList& draw = *ImGui::GetWindowDrawList();
                    const float dim = body.isSleeping() ? 0.5f : 1.0f;
                    shapeIcon(draw, ImVec2(corner.x + height * 0.5f, corner.y + height * 0.5f), height * 0.3f,
                              body, fade(bodyColor(body), dim));
                    draw.AddText(ImVec2(corner.x + height * 1.3f, corner.y), fade(ink, dim < 1.0f ? 0.6f : 1.0f),
                                 Editor::label(body, index).c_str());
                    const char* note = body.isSleeping() ? "asleep" : body.isStatic ? "static" :
                                       body.isKinematic ? "kinematic" : "";
                    draw.AddText(ImVec2(ImGui::GetItemRectMax().x - ImGui::CalcTextSize(note).x - height * 0.3f,
                                        corner.y), ink_muted, note);
                    ImGui::PopID();
                }
            clipper.End();
            ImGui::PopStyleColor();
            // Applied after the loop, because they change the list being drawn.
            if (duplicate) editor_.duplicateSelected();
            if (remove) editor_.deleteSelected();
        }
        ImGui::EndChild();
    }
    ImGui::End();
}

void EditorUi::properties() {
    if (ImGui::Begin("Properties", &show_properties_)) {
        if (editor_.selected) {
            ImGui::PushID(editor_.selected);
            bodyProperties(*editor_.selected);
            ImGui::PopID();
        } else {
            ImGui::PushStyleColor(ImGuiCol_Text, ink_muted);
            ImGui::TextWrapped("Select a body in the viewport or the hierarchy to edit it.");
            ImGui::PopStyleColor();
        }
    }
    ImGui::End();
}

void EditorUi::bodyProperties(RigidBody& body) {
    size_t index = 0;
    while (index < editor_.world.bodyCount() && editor_.world.body(index) != &body) ++index;
    char name[64];
    std::snprintf(name, sizeof(name), "%s", body.name.c_str());
    ImGui::SetNextItemWidth(-FLT_MIN);
    const std::string fallback = Editor::label(body, index);
    if (ImGui::InputTextWithHint("##name", fallback.c_str(), name, sizeof(name))) body.name = name;

    const bool plane = body.shape && body.shape->type() == ShapeType::Plane;
    bool changed = false;
    if (section("Transform") && beginFields("transform")) {
        changed |= vectorField("Position", body.position, 0.02f);
        if (!plane) {
            const Quat& q = body.orientation;
            const Quat& s = euler_source_;
            if (euler_body_ != &body || q.w != s.w || q.x != s.x || q.y != s.y || q.z != s.z) {
                euler_body_ = &body;
                euler_source_ = q;
                euler_degrees_ = toEuler(q) * degrees;
                for (float* angle : {&euler_degrees_.x, &euler_degrees_.y, &euler_degrees_.z})
                    if (std::abs(*angle) < 0.05f) *angle = 0.0f;  // avoids showing "-0.0"
            }
            if (vectorField("Rotation", euler_degrees_, 0.5f, "%.1f")) {
                body.setOrientation(fromEuler(euler_degrees_ / degrees));
                euler_source_ = body.orientation;
                changed = true;
            }
        }
        ImGui::EndTable();
    }

    if (body.shape && !plane && section("Shape") && beginFields("shape")) {
        if (body.shape->type() == ShapeType::Sphere) {
            float radius = static_cast<const SphereShape&>(*body.shape).radius;
            if (dragField("Radius", radius, 0.01f, 0.05f, 20.0f, "%.2f m")) {
                body.setShape(std::make_shared<SphereShape>(radius));  // shapes can be shared, so replace
                changed = true;
            }
        } else if (body.shape->type() == ShapeType::Box) {
            Vec3 size = static_cast<const BoxShape&>(*body.shape).halfExtents * 2.0f;
            if (vectorField("Size", size, 0.01f, "%.2f", 0.05f, 50.0f)) {
                body.setShape(std::make_shared<BoxShape>(size * 0.5f));
                changed = true;
            }
        } else {
            const Polyhedron& hull = *body.shape->polyhedron();
            field("Hull");
            ImGui::Text("%zu vertices, %zu faces", hull.vertices.size(), hull.faces.size());
        }
        ImGui::EndTable();
    }

    if (!plane && section("Rigid body") && beginFields("body")) {
        static const char* types[] = {"Dynamic", "Static", "Kinematic"};
        int type = body.isKinematic ? 2 : body.isStatic ? 1 : 0;
        field("Type");
        if (ImGui::Combo("##type", &type, types, 3)) {
            body.isKinematic = type == 2;
            const float mass = type == 1 ? 0.0f : body.mass > 0.0f ? body.mass : 1.0f;
            body.setMassInertia(mass, body.shape->inertia(mass));
            if (type == 1) body.linearVelocity = body.angularVelocity = Vec3::zero();
            changed = true;
        }
        if (body.isDynamic()) {
            float mass = body.mass;
            if (dragField("Mass", mass, 0.05f, 0.01f, 10000.0f, "%.2f kg")) {
                body.setMassInertia(mass, body.shape->inertia(mass));
                changed = true;
            }
        }
        if (!body.isStatic) {
            changed |= vectorField("Velocity", body.linearVelocity, 0.05f);
            changed |= vectorField("Spin", body.angularVelocity, 0.05f);
        }
        if (body.isDynamic()) {
            dragField("Drag", body.linearDamping, 0.01f, 0.0f, 10.0f, "%.2f");
            dragField("Spin drag", body.angularDamping, 0.01f, 0.0f, 10.0f, "%.2f");
            field("Can sleep");
            if (ImGui::Checkbox("##sleep", &body.allowSleep)) changed = true;
        }
        ImGui::EndTable();
    }

    if (section("Surface") && beginFields("surface")) {
        changed |= dragField("Friction", body.friction, 0.01f, 0.0f, 2.0f, "%.2f");
        changed |= dragField("Bounciness", body.restitution, 0.01f, 0.0f, 1.0f, "%.2f");
        ImGui::EndTable();
    }
    if (changed) editor_.world.wakeAll();
}

void EditorUi::worldSettings() {
    if (ImGui::Begin("World", &show_world_)) {
        World& world = editor_.world;
        if (section("Gravity") && beginFields("gravity")) {
            Vec3 gravity = world.gravity;
            if (vectorField("m/s2", gravity, 0.05f)) world.setGravity(gravity);
            field("Preset");
            static const std::pair<const char*, float> presets[] = {{"Earth", 9.81f}, {"Moon", 1.62f}, {"None", 0.0f}};
            const float gap = ImGui::GetStyle().ItemInnerSpacing.x;
            const float width = (ImGui::GetContentRegionAvail().x - 2.0f * gap) / 3.0f;
            ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(0, ImGui::GetStyle().FramePadding.y));
            for (const auto& preset : presets) {
                if (preset.first != presets[0].first) ImGui::SameLine(0, gap);
                if (ImGui::Button(preset.first, ImVec2(width, 0))) world.setGravity(Vec3(0, -preset.second, 0));
            }
            ImGui::PopStyleVar();
            ImGui::EndTable();
        }
        if (section("Collision") && beginFields("collision")) {
            int mode = world.broadPhaseMode() == BroadPhaseMode::SpatialGrid ? 0 : 1;
            field("Broad phase");
            if (ImGui::Combo("##broad", &mode, "Spatial grid\0Brute force\0"))
                world.setBroadPhaseMode(mode == 0 ? BroadPhaseMode::SpatialGrid : BroadPhaseMode::BruteForce);
            field("Pairs");
            ImGui::Text("%zu", world.lastCandidatePairCount());
            field("Contacts");
            ImGui::Text("%zu", world.contacts().size());
            field("Joints");
            ImGui::Text("%zu", world.joints().size());
            ImGui::EndTable();
        }
        if (section("Stability") && beginFields("stability")) {
            const StabilityReport report = world.stability();
            field("Status");
            ImGui::PushStyleColor(ImGuiCol_Text, report.valid ? good : bad);
            ImGui::TextUnformatted(report.valid ? "Stable" : "Unstable");
            ImGui::PopStyleColor();
            field("Broken bodies");
            ImGui::Text("%d", report.nonFiniteBodies + report.outOfRangeBodies);
            field("Rotation drift");
            ImGui::Text("%.2g", report.maxNormDrift);
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

void EditorUi::scenarios() {
    if (ImGui::Begin("Scenarios", &show_scenarios_)) {
        const auto& all = scenarioDefinitions();
        const float gap = ImGui::GetStyle().ItemSpacing.x;
        const float wanted = unit() * 8.2f, height = unit() * 5.6f;
        const float available = ImGui::GetContentRegionAvail().x;
        const int columns = std::max(1, static_cast<int>((available + gap) / (wanted + gap)));
        const float width = (available - gap * (columns - 1)) / columns;
        for (size_t i = 0; i < all.size(); ++i) {
            if (i % columns != 0) ImGui::SameLine();
            ImGui::PushID(static_cast<int>(i));
            const ImVec2 corner = ImGui::GetCursorScreenPos();
            const ImVec2 far_corner(corner.x + width, corner.y + height);
            if (ImGui::InvisibleButton("card", ImVec2(width, height))) editor_.load(i);
            tooltip(all[i].name);
            ImDrawList& draw = *ImGui::GetWindowDrawList();
            const float rounding = ImGui::GetStyle().FrameRounding * 1.5f;
            const bool current = i == editor_.scenario;
            draw.AddRectFilled(corner, far_corner,
                               ImGui::GetColorU32(ImGui::IsItemHovered() ? ImGuiCol_ButtonHovered : ImGuiCol_Button), rounding);
            if (current || (ImGui::IsItemFocused() && ImGui::GetIO().NavVisible))
                draw.AddRect(corner, far_corner, accent, rounding, 0, std::max(1.5f, unit() * 0.12f));
            draw.PushClipRect(corner, far_corner, true);
            scenarioArt(draw, ImVec2(corner.x + width * 0.5f, corner.y + height * 0.4f), unit() * 1.5f, all[i].id);
            const float text_width = ImGui::CalcTextSize(all[i].name).x;
            draw.AddText(ImVec2(corner.x + std::max((width - text_width) * 0.5f, unit() * 0.4f),
                                far_corner.y - unit() * 1.35f), current ? ink : ink_muted, all[i].name);
            draw.PopClipRect();
            ImGui::PopID();
        }
    }
    ImGui::End();
}

void EditorUi::profiler() {
    if (ImGui::Begin("Profiler", &show_profiler_)) {
        // Fixed order; checked for colour-blind separation on this panel's background.
        static const char* names[4] = {"Integration", "Broad phase", "Narrow phase", "Solver"};
        static const ImU32 colors[4] = {IM_COL32(0x33, 0x8c, 0xed, 255), IM_COL32(0xe7, 0x66, 0x24, 255),
                                        IM_COL32(0x00, 0xa8, 0x88, 255), IM_COL32(0xd2, 0x8e, 0x05, 255)};
        const auto phase = [](const StepTimings& t, int i) {
            return static_cast<float>(i == 0 ? t.integrationMilliseconds : i == 1 ? t.broadPhaseMilliseconds :
                                      i == 2 ? t.narrowPhaseMilliseconds : t.solverMilliseconds);
        };
        const auto& history = editor_.history;
        const float table_width = unit() * 17.0f;
        const ImVec2 area = ImGui::GetContentRegionAvail();
        const ImVec2 corner = ImGui::GetCursorScreenPos();
        const ImVec2 size(std::max(area.x - table_width - unit(), unit() * 8.0f), std::max(area.y, unit() * 4.0f));
        ImGui::InvisibleButton("chart", size);
        const bool hovered = ImGui::IsItemHovered();
        ImDrawList& draw = *ImGui::GetWindowDrawList();

        const float bar = std::max(3.0f, std::floor(unit() * 0.25f)), stride = bar + 1.0f;
        const float gutter = unit() * 4.2f;  // room for the axis labels
        const size_t shown = std::min(history.size(), static_cast<size_t>((size.x - gutter) / stride));
        const size_t first = history.size() - shown;
        float peak = 0.0f, average[4] = {}, highest[4] = {};
        for (size_t i = first; i < history.size(); ++i) {
            float total = 0.0f;
            for (int p = 0; p < 4; ++p) {
                const float value = phase(history[i], p);
                total += value;
                average[p] += value / shown;
                highest[p] = std::max(highest[p], value);
            }
            peak = std::max(peak, total);
        }
        float top = 0.05f;  // rounded axis: 0.05, 0.1, 0.2, 0.5, 1 ...
        for (int i = 0; top < peak; ++i) top *= i % 3 == 2 ? 2.5f : 2.0f;

        const float base = corner.y + size.y - 1.0f, plot = size.y - unit() * 1.2f;
        for (int i = 0; i <= 2; ++i) {
            const float y = base - plot * i * 0.5f;
            draw.AddLine(ImVec2(corner.x + gutter, y), ImVec2(corner.x + size.x, y), IM_COL32(255, 255, 255, i ? 14 : 40));
            if (i == 0) continue;
            char text[24];
            std::snprintf(text, sizeof(text), "%.3g ms", top * i * 0.5f);
            draw.AddText(ImVec2(corner.x, y - unit() * 0.5f), ink_muted, text);
        }
        if (shown == 0) {
            const char* text = "Press play to record step times";
            const ImVec2 extent = ImGui::CalcTextSize(text);
            draw.AddText(ImVec2(corner.x + (size.x - extent.x) * 0.5f, corner.y + (size.y - extent.y) * 0.5f), ink_muted, text);
        }
        const float left = corner.x + size.x - shown * stride;
        const float mouse = ImGui::GetIO().MousePos.x;
        for (size_t i = 0; i < shown; ++i) {
            const StepTimings& t = history[first + i];
            const float x = left + i * stride;
            float y = base;
            for (int p = 0; p < 4; ++p) {
                const float h = phase(t, p) / top * plot;
                draw.AddRectFilled(ImVec2(x, y - h), ImVec2(x + bar, y), colors[p]);
                y -= h;
            }
            if (hovered && mouse >= x && mouse < x + stride) {
                draw.AddRectFilled(ImVec2(x, base - plot), ImVec2(x + bar, base), IM_COL32(255, 255, 255, 40));
                ImGui::BeginTooltip();
                ImGui::TextDisabled("%zu steps ago", shown - 1 - i);
                for (int p = 3; p >= 0; --p) ImGui::Text("%.3f ms  %s", phase(t, p), names[p]);
                ImGui::EndTooltip();
            }
        }

        ImGui::SameLine(0, unit());
        if (ImGui::BeginTable("phases", 3, ImGuiTableFlags_NoSavedSettings, ImVec2(table_width, 0))) {
            ImGui::TableSetupColumn("Phase", ImGuiTableColumnFlags_WidthStretch, 2.2f);
            ImGui::TableSetupColumn("Avg ms");
            ImGui::TableSetupColumn("Max ms");
            ImGui::TableNextRow();
            for (const char* title : {"Phase", "Avg ms", "Max ms"}) {
                ImGui::TableNextColumn();
                ImGui::TextDisabled("%s", title);
            }
            for (int p = 3; p >= 0; --p) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                const ImVec2 at = ImGui::GetCursorScreenPos();
                draw.AddRectFilled(ImVec2(at.x, at.y + unit() * 0.25f), ImVec2(at.x + unit() * 0.6f, at.y + unit() * 0.85f), colors[p], 2);
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + unit());
                ImGui::TextUnformatted(names[p]);
                ImGui::TableNextColumn();
                ImGui::Text("%.3f", average[p]);
                ImGui::TableNextColumn();
                ImGui::Text("%.3f", highest[p]);
            }
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted("Whole step");
            ImGui::TableNextColumn();
            ImGui::Text("%.3f", average[0] + average[1] + average[2] + average[3]);
            ImGui::TableNextColumn();
            ImGui::Text("%.3f", peak);
            ImGui::EndTable();
        }
    }
    ImGui::End();
}

void EditorUi::viewport() {
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    const bool visible = ImGui::Begin("Viewport", nullptr, ImGuiWindowFlags_NoScrollbar |
        ImGuiWindowFlags_NoScrollWithMouse | ImGuiWindowFlags_NoCollapse);
    ImGui::PopStyleVar();
    const ImVec2 size = ImGui::GetContentRegionAvail();
    if (visible && size.x >= 1.0f && size.y >= 1.0f) {
        const ImVec2 origin = ImGui::GetCursorScreenPos();
        viewport_position_ = origin;
        viewport_size_ = size;
        ImGui::GetWindowDrawList()->AddCallback(renderViewport, this);
        ImGui::SetNextItemAllowOverlap();
        ImGui::InvisibleButton("scene", size, ImGuiButtonFlags_MouseButtonLeft |
                               ImGuiButtonFlags_MouseButtonRight | ImGuiButtonFlags_MouseButtonMiddle);
        const bool hovered = ImGui::IsItemHovered(), active = ImGui::IsItemActive();
        gizmo(origin, size, hovered);
        viewportInput(origin, size, hovered, active);
        axisCompass(origin, size);

        ImGui::SetCursorScreenPos(ImVec2(origin.x + unit() * 0.6f, origin.y + unit() * 0.6f));
        ImGui::PushStyleColor(ImGuiCol_Button, IM_COL32(27, 29, 33, 215));
        if (ImGui::Button("Display")) ImGui::OpenPopup("display");
        ImGui::PopStyleColor();
        if (ImGui::BeginPopup("display")) {
            ImGui::Checkbox("Grid", &view.grid);
            ImGui::Checkbox("Shadows", &view.shadows);
            ImGui::Checkbox("Joints", &view.joints);
            ImGui::Checkbox("Contacts", &view.contacts);
            ImGui::Checkbox("Bounding boxes", &view.bounds);
            ImGui::Checkbox("Wireframe", &view.wireframe);
            ImGui::EndPopup();
        }
    }
    ImGui::End();
}

void EditorUi::renderViewport(const ImDrawList*, const ImDrawCmd* command) {
    const EditorUi& ui = *static_cast<const EditorUi*>(command->UserCallbackData);
    const int height = static_cast<int>(ui.viewport_size_.y);
    renderScene(ui.editor_.world, ui.editor_.camera, ui.view, ui.editor_.selected,
                static_cast<int>(ui.viewport_position_.x),
                static_cast<int>(ImGui::GetDrawData()->DisplaySize.y - ui.viewport_position_.y) - height,
                static_cast<int>(ui.viewport_size_.x), height);
}

void EditorUi::viewportInput(const ImVec2& origin, const ImVec2& size, bool hovered, bool active) {
    const ImGuiIO& io = ImGui::GetIO();
    OrbitCamera& camera = editor_.camera;
    if (hovered && io.MouseWheel != 0.0f) camera.zoom(io.MouseWheel);
    if (active && ImGui::IsMouseDown(ImGuiMouseButton_Right)) camera.orbit(io.MouseDelta.x, io.MouseDelta.y);
    if (active && ImGui::IsMouseDown(ImGuiMouseButton_Middle)) camera.pan(io.MouseDelta.x, io.MouseDelta.y);

    const Vec3 eye = camera.position();
    const Vec3 ray = camera.rayThrough(2.0f * (io.MousePos.x - origin.x) / size.x - 1.0f,
                                       1.0f - 2.0f * (io.MousePos.y - origin.y) / size.y, size.x / size.y);
    if (hovered && hot_axis_ < 0 && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
        const RayHit hit = editor_.pick(eye, ray);
        editor_.selected = hit.body;
        if (editor_.state() == PlayState::Playing) editor_.grab(hit);
    }
    if (editor_.grabbed()) {
        editor_.moveGrab(eye, ray);
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left) || editor_.state() == PlayState::Edit) editor_.release();
    }
    if (editor_.grabbed()) {
        float x1, y1, x2, y2;
        const float aspect = size.x / size.y;
        if (camera.project(editor_.grabPoint(), aspect, x1, y1) && camera.project(editor_.grabTarget(), aspect, x2, y2)) {
            const auto screen = [&](float x, float y) {
                return ImVec2(origin.x + (x + 1.0f) * 0.5f * size.x, origin.y + (1.0f - y) * 0.5f * size.y);
            };
            ImGui::GetWindowDrawList()->AddLine(screen(x1, y1), screen(x2, y2), accent, 2.0f);
            ImGui::GetWindowDrawList()->AddCircleFilled(screen(x1, y1), 4.0f, accent);
        }
    }
}

void EditorUi::gizmo(const ImVec2& origin, const ImVec2& size, bool hovered) {
    RigidBody* body = editor_.selected;
    const bool usable = body && body->shape && body->shape->type() != ShapeType::Plane &&
                        editor_.state() == PlayState::Edit && editor_.tool != Tool::Select;
    if (!usable) {
        hot_axis_ = active_axis_ = -1;
        return;
    }
    const OrbitCamera& camera = editor_.camera;
    const ImVec2 mouse = ImGui::GetIO().MousePos;
    const float aspect = size.x / size.y;
    const Vec3 eye = camera.position();
    const Vec3 ray = camera.rayThrough(2.0f * (mouse.x - origin.x) / size.x - 1.0f,
                                       1.0f - 2.0f * (mouse.y - origin.y) / size.y, aspect);
    const bool moving = editor_.tool == Tool::Move;

    if (active_axis_ >= 0) {
        const Vec3 axis = axes[active_axis_];
        const bool snap = ImGui::GetIO().KeyCtrl;
        float now = 0.0f;
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) {
            active_axis_ = -1;
        } else if (moving && closestOnAxis(eye, ray, drag_position_, axis, now)) {
            float offset = now - drag_start_;
            if (snap) offset = std::round(offset * 4.0f) * 0.25f;
            body->position = drag_position_ + axis * offset;
            editor_.world.wakeAll();
        } else if (!moving && angleOnPlane(eye, ray, body->position, axis, now)) {
            float turn = now - drag_start_;
            if (snap) turn = std::round(turn * degrees / 15.0f) * 15.0f / degrees;
            body->setOrientation(Quat::fromAxisAngle(axis, turn) * drag_orientation_);
            editor_.world.wakeAll();
        }
    }

    // Handles keep a constant size on screen.
    const float reach = (body->position - eye).length() * camera.halfFovTangent * 0.26f;
    bool in_front = true;
    const auto screen = [&](const Vec3& point) {
        float x = 0.0f, y = 0.0f;
        in_front = camera.project(point, aspect, x, y) && in_front;
        return ImVec2(origin.x + (x + 1.0f) * 0.5f * size.x, origin.y + (1.0f - y) * 0.5f * size.y);
    };
    constexpr int segments = 48;
    std::vector<ImVec2> paths[3];
    for (int a = 0; a < 3; ++a) {
        if (moving) {
            paths[a] = {screen(body->position), screen(body->position + axes[a] * reach)};
            continue;
        }
        Vec3 u, v;
        makeTangents(axes[a], u, v);
        for (int i = 0; i <= segments; ++i) {
            const float angle = i * 6.28318531f / segments;
            paths[a].push_back(screen(body->position + (u * std::cos(angle) + v * std::sin(angle)) * reach));
        }
    }
    if (!in_front) return;

    if (active_axis_ < 0) {
        hot_axis_ = -1;
        float nearest = unit() * 0.6f;
        for (int a = 0; hovered && a < 3; ++a)
            for (size_t i = 0; i + 1 < paths[a].size(); ++i) {
                const ImVec2 close = ImLineClosestPoint(paths[a][i], paths[a][i + 1], mouse);
                const float distance = std::hypot(close.x - mouse.x, close.y - mouse.y);
                if (distance < nearest) {
                    nearest = distance;
                    hot_axis_ = a;
                }
            }
        if (hot_axis_ >= 0 && ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            const bool ready = moving ? closestOnAxis(eye, ray, body->position, axes[hot_axis_], drag_start_)
                                      : angleOnPlane(eye, ray, body->position, axes[hot_axis_], drag_start_);
            if (ready) {
                active_axis_ = hot_axis_;
                drag_position_ = body->position;
                drag_orientation_ = body->orientation;
            }
        }
    }

    ImDrawList& draw = *ImGui::GetWindowDrawList();
    draw.PushClipRect(origin, ImVec2(origin.x + size.x, origin.y + size.y), true);
    for (int a = 0; a < 3; ++a) {
        const bool lit = a == hot_axis_ || a == active_axis_;
        const ImU32 color = lit ? IM_COL32(255, 214, 92, 255) : axis_colors[a];
        const float thick = unit() * (lit ? 0.26f : 0.19f);
        draw.AddPolyline(paths[a].data(), static_cast<int>(paths[a].size()), color, 0, thick);
        if (!moving) continue;
        const ImVec2 tip = paths[a][1];
        const float dx = tip.x - paths[a][0].x, dy = tip.y - paths[a][0].y, length = std::hypot(dx, dy);
        if (length < 2.0f) continue;
        const float x = dx / length * unit() * 0.5f, y = dy / length * unit() * 0.5f;
        draw.AddTriangleFilled(ImVec2(tip.x + x * 1.6f, tip.y + y * 1.6f), ImVec2(tip.x - y, tip.y + x),
                               ImVec2(tip.x + y, tip.y - x), color);
    }
    if (moving) draw.AddCircleFilled(paths[0][0], unit() * 0.25f, IM_COL32(235, 235, 235, 255));
    draw.PopClipRect();
}

void EditorUi::axisCompass(const ImVec2& origin, const ImVec2& size) {
    ImDrawList& draw = *ImGui::GetWindowDrawList();
    const float arm = unit() * 1.7f;
    const ImVec2 center(origin.x + size.x - unit() * 3.0f, origin.y + unit() * 3.0f);
    const OrbitCamera& camera = editor_.camera;
    int order[3] = {0, 1, 2};
    std::sort(order, order + 3, [&](int l, int r) { return axes[l].dot(camera.forward()) > axes[r].dot(camera.forward()); });
    static const char* names[3] = {"X", "Y", "Z"};
    for (int a : order) {
        const ImVec2 end(center.x + axes[a].dot(camera.right()) * arm, center.y - axes[a].dot(camera.up()) * arm);
        draw.AddLine(center, end, axis_colors[a], unit() * 0.14f);
        draw.AddCircleFilled(end, unit() * 0.58f, axis_colors[a]);
        const ImVec2 text = ImGui::CalcTextSize(names[a]);
        draw.AddText(ImVec2(end.x - text.x * 0.5f, end.y - text.y * 0.5f), IM_COL32(18, 19, 22, 255), names[a]);
    }
}
