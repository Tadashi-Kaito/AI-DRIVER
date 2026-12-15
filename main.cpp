#include <mod/amlmod.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/Events.h>
#include <plugin-sdk/renderware/imgui/imgui_impl_renderware.h>

#include "src/ai_driver.h"
#include "src/gui.h"

MYMOD(damz.ai.driver, AIDriver, 0.3, DamzMods)

namespace {
void InitializeDriverGui() {
    if (!ImGui_ImplRenderWare_Init(Gui::Draw))
        logger->Error("AI Driver: ImGui/RenderWare initialization failed; GUI will retry after RenderWare init");
}
}

ON_MOD_LOAD() {
    logger->SetTag("AI Driver - DamzMods");
    logger->Info("AI Driver - by DamzMods loading");

    AIDriver::Initialize();
    InitializeDriverGui();
    Events::initRwEvent.after += InitializeDriverGui;
    // Run before game logic consumes CPad::NewState; the after phase was too late for vehicle controls.
    Events::gameLogicUpdateEvent.before += AIDriver::Update;
    Events::shutdownRwEvent += Gui::Shutdown;
    Events::shutdownRwEvent += AIDriver::Shutdown;

    logger->Info("AI Driver - by DamzMods initialized (beta control)");
}
