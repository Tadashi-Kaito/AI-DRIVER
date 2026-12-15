#pragma once

namespace AIDriver {
enum class Style : int { Relaxed = 0, Normal = 1, Aggressive = 2 };

struct Settings {
    bool enabled = false;
    bool rightLane = true;
    float speedLimitKmh = 80.0f;
    Style style = Style::Normal;
};

Settings &GetSettings();
void Initialize();
void SaveSettings();
void Update();
void Shutdown();
}
