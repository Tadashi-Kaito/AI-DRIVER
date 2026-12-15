#include <mod/amlmod.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/Events.h>
#include <plugin-sdk/renderware/imgui/imgui_impl_renderware.h>

#include "src/ai_driver.h"
#include "src/gui.h"

MYMOD(damz.ai.driver, AIDriver, 0.2, DamzMods)

ON_MOD_LOAD() {
    logger->SetTag("AI Driver - DamzMods");
    logger->Info("AI Driver - by DamzMods loading");

    AIDriver::Initialize();
    ImGui_ImplRenderWare_Init(Gui::Draw);
    Events::gameProcessEvent += AIDriver::Update;
    Events::shutdownRwEvent += Gui::Shutdown;
    Events::shutdownRwEvent += AIDriver::Shutdown;

    logger->Info("AI Driver - by DamzMods initialized (configuration milestone)");
}
