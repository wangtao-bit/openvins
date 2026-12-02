#ifndef OV_CORE_CONSOLE_LANGUAGE_H
#define OV_CORE_CONSOLE_LANGUAGE_H

#include <cstdlib>
#include <cstring>

namespace ov_core {
// Only the operator launcher opts in. Machine logs, CSV headers, and fault IDs
// retain their original spelling for replay tools and archived recordings.
inline bool chinese_console() {
  static const bool enabled = [] {
    const char *language = std::getenv("OV_CONSOLE_LANG");
    return language && std::strcmp(language, "zh") == 0;
  }();
  return enabled;
}
} // namespace ov_core

// Keep both alternatives literal so printf-format checks can see both branches.
#define OV_CONSOLE_TEXT(en, zh) (::ov_core::chinese_console() ? (zh) : (en))
#endif
