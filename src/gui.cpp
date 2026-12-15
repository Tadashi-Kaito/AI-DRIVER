#include "gui.h"
#include "ai_driver.h"

#include <algorithm>
#include <plugin-sdk/game_sa/engine/RsGlobal.h>
#include <plugin-sdk/renderware/imgui/imgui_impl_renderware.h>

namespace {
bool g_Open = false;

void DrawMenu(float scale) {
    auto &settings = AIDriver::GetSettings();
    ImGui::SetNextWindowSize(ImVec2(430.0f * scale, 0.0f), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(ImVec2(RsGlobal.maximumWidth * 0.5f, RsGlobal.maximumHeight * 0.5f),
                            ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.5f));

    if (ImGui::Begin("AI Driver - by DamzMods", &g_Open, ImGuiWindowFlags_NoCollapse)) {
        ImGui::TextDisabled("Road-following beta test");
        ImGui::Separator();

        bool changed = false;
        changed |= ImGui::Checkbox("AI Driver ON", &settings.enabled);
        ImGui::Spacing();
        ImGui::Text("Speed limit: %.0f km/h", settings.speedLimitKmh);
        ImGui::SetNextItemWidth(-1.0f);
        changed |= ImGui::SliderFloat("##speed", &settings.speedLimitKmh, 20.0f, 200.0f, "%.0f km/h");

        const char *styles[] = {"Santai", "Normal", "Agresif"};
        int style = static_cast<int>(settings.style);
        if (ImGui::Combo("Driving style", &style, styles, IM_ARRAYSIZE(styles))) {
            settings.style = static_cast<AIDriver::Style>(std::clamp(style, 0, 2));
            changed = true;
        }

        changed |= ImGui::Checkbox("Prefer right lane", &settings.rightLane);
        if (changed)
            AIDriver::SaveSettings();

        ImGui::Separator();
        ImGui::TextWrapped("BETA: experimental road-node steering. Test only on an empty, open road. Speed is temporarily capped at 40 km/h. Waypoint routing, traffic/pedestrian avoidance, traffic lights and stuck recovery are not implemented yet. Turn AI Driver OFF immediately to return control.");
        if (ImGui::Button("Close", ImVec2(-1.0f, 42.0f * scale)))
            g_Open = false;
    }
    ImGui::End();
}
}

namespace Gui {
void Draw() {
    const float scale = std::clamp(static_cast<float>(RsGlobal.maximumHeight) / 720.0f, 0.85f, 1.8f);
    ImGui::SetNextWindowPos(ImVec2(RsGlobal.maximumWidth - 92.0f * scale, 28.0f * scale),
                            ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(72.0f * scale, 52.0f * scale));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
    if (ImGui::Begin("##AIDriverLauncher", nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground |
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings)) {
        if (ImGui::Button("AI", ImVec2(72.0f * scale, 48.0f * scale)))
            g_Open = !g_Open;
    }
    ImGui::End();
    ImGui::PopStyleVar();

    if (g_Open)
        DrawMenu(scale);
}

void Shutdown() { g_Open = false; }
}
