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
        ImGui::TextDisabled("Waypoint navigation beta test");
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

        changed |= ImGui::Checkbox("Prefer right lane (approx.)", &settings.rightLane);
        if (changed)
            AIDriver::SaveSettings();

        ImGui::Separator();
        ImGui::TextWrapped("Set a map waypoint first, sit in the driver seat, then enable AI Driver. The car waits if no waypoint is detected or route sectors are still loading, follows GTA vehicle-road nodes toward the marker, and only uses direct steering for the final 35 meters if no road route is available. Test speed is capped at 40 km/h. Basic stopping for vehicles, pedestrians and objects directly ahead, plus red/yellow traffic-light stopping, are active. Steering around obstacles/overtaking and reverse recovery are not implemented yet; if no movement is detected for 6 seconds, AI recalculates the road route. Bikes/BMX use gentler steering and a 32 km/h test cap. Right-lane preference is an approximate offset from the road path, not lane-by-lane traffic logic. Turn AI Driver OFF to return control.");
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
