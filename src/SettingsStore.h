#pragma once
#include "Config.h"

namespace SettingsStore {
    void sanitize(TcuSettings& s);
    bool load(TcuSettings& s);
    bool save(const TcuSettings& s);
    bool resetToDefaults(TcuSettings& s);
}
