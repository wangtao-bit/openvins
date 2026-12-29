#pragma once

#include <cstdarg>
#include <cstdio>
#include <string>

namespace xingji::sensing {
// Only the ordered estimator opts in. Collect formatted routine messages in the
// calling frame; never pass a va_list or references to filter state to a writer.
class FrameConsole {
public:
    FrameConsole() : previous(active()) { active() = this; }
    ~FrameConsole() { active() = previous; }
    FrameConsole(const FrameConsole&) = delete;
    FrameConsole& operator=(const FrameConsole&) = delete;
    static FrameConsole* current() { return active(); }
    void append(const char* prefix, const char* format, va_list args) {
        constexpr size_t limit = 8192;
        if (truncated)
            return;
        // Format into a bounded scratch buffer. Keep short live INFO lines exact.
        char line[2048];
        const int n = std::vsnprintf(line, sizeof(line), format, args);
        const size_t prefix_size = std::char_traits<char>::length(prefix);
        if (n < 0 || static_cast<size_t>(n) >= sizeof(line) ||
            text.size() + prefix_size + static_cast<size_t>(n) > limit) {
            text += "\n[Xingji VIO: remaining frame log truncated]\n";
            truncated = true;
            return;
        }
        text.append(prefix, prefix_size).append(line, static_cast<size_t>(n));
    }
    std::string text;

private:
    static FrameConsole*& active() {
        static thread_local FrameConsole* p = nullptr;
        return p;
    }
    FrameConsole* previous;
    bool truncated = false;
};
} // namespace xingji::sensing
