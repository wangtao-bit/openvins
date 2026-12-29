#pragma once

#include <cstdlib>
#include <cstring>

namespace xingji::sensing {
// Only the operator launcher opts in. Machine logs, CSV headers, and fault IDs
// retain their original spelling for replay tools and archived recordings.
inline bool chinese_console() {
    static const bool enabled = [] {
        const char* language = std::getenv("XINGJI_CONSOLE_LANG");
        if (!language)
            language = std::getenv("OV_CONSOLE_LANG");
        return language && std::strcmp(language, "zh") == 0;
    }();
    return enabled;
}
} // namespace xingji::sensing

// Keep both alternatives literal so printf-format checks can see both branches.
#define XINGJI_TEXT(en, zh) (::xingji::sensing::chinese_console() ? (zh) : (en))
