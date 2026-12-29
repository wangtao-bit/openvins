#include "xingji/bootstrap/initialization_policy.hpp"
#include <initializer_list>
#include <cstdlib>

int main() {
    using namespace xingji::bootstrap;
    auto check = [](bool ok) {
        if (!ok)
            std::abort();
    };
    // A successful solve may have left a queue before the manager reports
    // initialized. The first post-solve frame must match unpaced replay.
    check(!startup_tracking_limited(false, true, false, 11));
    check(!startup_tracking_limited(false, false, false, 1));
    bool limited = false;
    for (auto depth : {14, 8, 1, 0, 6}) {
        limited = startup_tracking_limited(false, false, limited, depth);
        check(limited);
    }
    check(!startup_tracking_limited(false, true, limited, 11));
    check(!startup_tracking_limited(true, false, limited, 11));
    // First solve fails. Continue to track until its backlog drains.
    for (auto depth : {0, 17, 8, 2, 1, 0}) {
        check(startup_backlogged(false, depth) == (depth > 1));
        check(!startup_backlogged(true, depth));
        check(initialization_path(false, false, false, true, true, depth) ==
              (depth <= 1 ? InitPath::Dynamic : InitPath::Defer));
        check(initialization_path(true, false, true, true, true, depth) == InitPath::Static);
        check(initialization_path(false, true, false, true, true, depth) == InitPath::Static);
        check(initialization_path(false, true, true, true, true, depth) == InitPath::Defer);
    }
    check(initialization_path(true, false, false, true, true) == InitPath::Dynamic);
    check(initialization_path(false, false, false, true, false) == InitPath::Defer);
    check(initialization_path(true, false, true, false, true) == InitPath::Dynamic);
}
