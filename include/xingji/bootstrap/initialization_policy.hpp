#pragma once

#include <cstddef>

namespace xingji::bootstrap {

// The ordered worker owns a bounded FIFO. Permit a long Ceres solve only
// when caught up (one following stereo pair may already be ready). Other
// callers omit the queue depth. A backlog never disables static startup.
inline bool startup_backlogged(bool initialized, std::size_t pending_pairs) {
    return !initialized && pending_pairs > 1;
}

// Only the ordered stereo worker updates this flag. Keep the same tracking
// budget while draining a failed solve, even when the queue briefly empties.
// On a successful solve, the worker sees the committed state one camera
// before bootstrap_complete changes. Never change that first tracking pass.
inline bool startup_tracking_limited(bool initialized, bool committed, bool recovering,
                                     std::size_t pending_pairs) {
    return !initialized && !committed && (recovering || pending_pairs > 1);
}

enum class InitPath { Static, Dynamic, Defer };
inline InitPath initialization_path(bool jerk, bool still, bool wait_for_jerk, bool static_enabled,
                                    bool dynamic_enabled, std::size_t pending_pairs = 0) {
    if (static_enabled && ((jerk && wait_for_jerk) || (still && !wait_for_jerk)))
        return InitPath::Static;
    if (dynamic_enabled && !still && !startup_backlogged(false, pending_pairs))
        return InitPath::Dynamic;
    return InitPath::Defer;
}

} // namespace xingji::bootstrap
