#define NOMINMAX
#include "editor/EditorUi.h"

#include <windows.h>
#include <GL/gl.h>

#include "imgui_impl_opengl2.h"
#include "imgui_impl_win32.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

extern IMGUI_IMPL_API LRESULT ImGui_ImplWin32_WndProcHandler(HWND window, UINT message,
                                                            WPARAM key, LPARAM data);

namespace {

HDC device_context = nullptr;
HGLRC render_context = nullptr;

LRESULT CALLBACK windowProcedure(HWND window, UINT message, WPARAM key, LPARAM data) {
    if (ImGui::GetCurrentContext() &&
        ImGui_ImplWin32_WndProcHandler(window, message, key, data)) return 1;
    switch (message) {
    case WM_GETMINMAXINFO:
        reinterpret_cast<MINMAXINFO*>(data)->ptMinTrackSize = {800, 520};
        return 0;
    case WM_ERASEBKGND:
        return 1;
    case WM_SYSCOMMAND:
        if ((key & 0xfff0) == SC_KEYMENU) return 0;  // Alt must not freeze the simulation
        break;
    case WM_DESTROY:
        PostQuitMessage(0);
        return 0;
    default:
        break;
    }
    return DefWindowProc(window, message, key, data);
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

// ImGui's helper only covers the calling thread; OpenGL drivers need the whole process.
void enableDpiAwareness() {
    using Setter = BOOL(WINAPI*)(HANDLE);
    const auto set = reinterpret_cast<Setter>(reinterpret_cast<void*>(
        GetProcAddress(GetModuleHandleA("user32.dll"), "SetProcessDpiAwarenessContext")));
    if (!set || !set(reinterpret_cast<HANDLE>(-4) /* per monitor v2 */)) SetProcessDPIAware();
}

// Both are optional: older Windows versions and drivers simply lack them.
void useDarkTitleBar(HWND window) {
    if (HMODULE library = LoadLibraryA("dwmapi.dll")) {
        using Setter = HRESULT(WINAPI*)(HWND, DWORD, LPCVOID, DWORD);
        const auto set = reinterpret_cast<Setter>(reinterpret_cast<void*>(GetProcAddress(library, "DwmSetWindowAttribute")));
        const BOOL dark = TRUE;
        if (set) set(window, 20 /* DWMWA_USE_IMMERSIVE_DARK_MODE */, &dark, sizeof(dark));
        FreeLibrary(library);
    }
}

bool enableVerticalSync() {
    using Setter = BOOL(WINAPI*)(int);
    const auto set = reinterpret_cast<Setter>(reinterpret_cast<void*>(wglGetProcAddress("wglSwapIntervalEXT")));
    return set && set(1);
}

void loadFont(float size) {
    char path[MAX_PATH];
    const UINT length = GetWindowsDirectoryA(path, MAX_PATH);
    if (length > 0 && length < MAX_PATH) {
        const std::string file = std::string(path) + "\\Fonts\\segoeui.ttf";
        if (GetFileAttributesA(file.c_str()) != INVALID_FILE_ATTRIBUTES &&
            ImGui::GetIO().Fonts->AddFontFromFileTTF(file.c_str(), size)) return;
    }
    ImFontConfig config;
    config.SizePixels = size;
    ImGui::GetIO().Fonts->AddFontDefault(&config);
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

struct Options {
    size_t scenario = static_cast<size_t>(ScenarioId::Dominoes);
    long frames = 0;  // 0 keeps the window open
    bool edit = false;
    long select = -1;
    std::string screenshot;
    std::string panel;
};

bool parseOptions(Options& options) {
    for (int i = 1; i < __argc; i += 2) {
        if (i + 1 >= __argc) return false;
        const std::string name = __argv[i], value = __argv[i + 1];
        if (name == "--scenario") options.scenario = std::strtoul(value.c_str(), nullptr, 10);
        else if (name == "--frames") options.frames = std::strtol(value.c_str(), nullptr, 10);
        else if (name == "--screenshot") options.screenshot = value;
        else if (name == "--panel") options.panel = value;
        else if (name == "--select") options.select = std::strtol(value.c_str(), nullptr, 10);
        else if (name == "--mode" && (value == "edit" || value == "play")) options.edit = value == "edit";
        else return false;
    }
    return options.scenario < scenarioDefinitions().size();
}

}

// Options for automated runs:
// --scenario INDEX --frames COUNT --mode edit|play --select BODY
// --panel NAME --screenshot FILE.bmp
int WINAPI WinMain(HINSTANCE instance, HINSTANCE, LPSTR, int) {
    Options options;
    if (!parseOptions(options)) return 2;
    const bool automated = options.frames > 0;

    enableDpiAwareness();
    WNDCLASSA window_class = {};
    window_class.style = CS_OWNDC;
    window_class.lpfnWndProc = windowProcedure;
    window_class.hInstance = instance;
    window_class.hCursor = LoadCursor(nullptr, IDC_ARROW);
    window_class.lpszClassName = "ImpulseEngineWindow";
    if (!RegisterClassA(&window_class)) return 1;
    HWND window = CreateWindowA(window_class.lpszClassName, "Impulse Engine", WS_OVERLAPPEDWINDOW,
        CW_USEDEFAULT, CW_USEDEFAULT, 1440, 880, nullptr, nullptr, instance, nullptr);
    if (!window || !createOpenGLContext(window)) return 1;
    useDarkTitleBar(window);
    const bool synced = enableVerticalSync();

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_DockingEnable;
    if (automated) io.IniFilename = nullptr;  // screenshots always use the default layout
    const float scale = ImGui_ImplWin32_GetDpiScaleForHwnd(window);
    loadFont(std::floor(17.0f * scale));
    EditorUi::applyTheme(scale);
    if (!ImGui_ImplWin32_InitForOpenGL(window) || !ImGui_ImplOpenGL2_Init()) return 1;

    Editor editor;
    EditorUi ui(editor);
    editor.load(options.scenario);
    if (options.select >= 0) editor.selected = editor.world.body(static_cast<size_t>(options.select));

    ShowWindow(window, SW_SHOW);
    UpdateWindow(window);

    auto previous_time = std::chrono::steady_clock::now();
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
        if (IsIconic(window)) {
            Sleep(20);
            continue;
        }

        if (!automated) {
            editor.advance(frame_time);
        } else if (!options.edit) {
            editor.play();
            editor.step();
            editor.step();
        }

        ImGui_ImplOpenGL2_NewFrame();
        ImGui_ImplWin32_NewFrame();
        ImGui::NewFrame();
        ui.draw();
        if (automated && !options.panel.empty()) ImGui::SetWindowFocus(options.panel.c_str());
        ImGui::Render();
        if (ui.wantsExit) running = false;

        RECT client;
        GetClientRect(window, &client);
        const int width = std::max(1L, client.right);
        const int height = std::max(1L, client.bottom);
        glViewport(0, 0, width, height);
        glClearColor(0.055f, 0.059f, 0.067f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

        if (automated && --options.frames == 0) {
            if (!options.screenshot.empty() && !saveScreenshot(options.screenshot, width, height)) exit_code = 1;
            running = false;
        }
        SwapBuffers(device_context);
        if (!synced) Sleep(1);
    }

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplWin32_Shutdown();
    ImGui::DestroyContext();
    wglMakeCurrent(nullptr, nullptr);
    if (render_context) wglDeleteContext(render_context);
    if (device_context) ReleaseDC(window, device_context);
    return exit_code;
}
