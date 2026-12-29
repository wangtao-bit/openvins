#include "xingji/observation/short_track_update.hpp"
#include "xingji/tracking/track_store.hpp"
#include <stdexcept>

using xingji::fusion::ShortTrackUpdate;
using Tracks = std::vector<std::shared_ptr<xingji::sensing::TrackHistory>>;

static void check(bool ok, const char* why) {
    if (!ok)
        throw std::runtime_error(why);
}

int main() {
    xingji::sensing::TrackStore db;
    auto add = [&](size_t id, int t, int eye) {
        db.append_observation(id, t, eye, t, eye, t / 10.f, eye / 10.f);
    };
    add(1, 3, 0);
    add(1, 3, 1);
    check(!ShortTrackUpdate::spans_clones(db.get_feature(1)), "one stereo pair is not a temporal constraint");
    add(2, 2, 0);
    add(2, 3, 1);
    check(ShortTrackUpdate::spans_clones(db.get_feature(2)), "cross-camera time span not detected");
    for (size_t id = 3; id <= 20; ++id) {
        for (int t : {1, 2, 3}) {
            add(id, t, 0);
            if (!(id == 3 && t == 2) && !(id == 4 && t == 3))
                add(id, t, 1);
        }
    }
    db.get_feature(5)->to_delete = true;
    Tracks batch{db.get_feature(6)}, slam{db.get_feature(7), db.get_feature(8)};
    auto live = db.at_timestamp(3);
    ShortTrackUpdate early;
    early.append(live, slam, batch, 40, 0, 1, 2, 3);
    check(early.size() == 8 && batch.size() == 9 && batch.front() == db.get_feature(6),
          "incorrect per-frame budget");
    for (size_t i = 1; i < batch.size(); ++i) {
        const auto& f = batch[i];
        check(f->featid == 8 + i && !f->to_delete && f != db.get_feature(f->featid),
              "reserved, incomplete or aliased track");
        for (int eye : {0, 1}) {
            check(f->timestamps.at(eye) == std::vector<double>({2, 3}) && f->uvs.at(eye).size() == 2 &&
                      f->uvs.at(eye)[0] == Eigen::Vector2f(2, eye) &&
                      f->uvs_norm.at(eye)[1] == Eigen::Vector2f(.3f, eye / 10.f),
                  "wrong clone or pixel");
        }
    }
    Tracks limited{db.get_feature(6)};
    ShortTrackUpdate capped;
    capped.append(live, slam, limited, 2, 0, 1, 2, 3);
    check(capped.size() == 1 && limited.size() == 2, "exceeded total MSCKF capacity");
    ShortTrackUpdate full;
    full.append(live, slam, limited, 2, 0, 1, 2, 3);
    check(!full.size() && limited.size() == 2, "full ordinary batch must take priority");

    // The real updater mutates rejected copies and erases them from the accepted vector.
    batch[1]->to_delete = true;
    batch[1]->uvs[0].clear();
    check(early.consume({batch[0], batch[2]}) == 1, "only accepted early copies should be consumed");
    db.cleanup();
    check(db.get_feature(6) && db.get_feature(9) && db.get_feature(9)->uvs.at(0).size() == 3 &&
              !db.get_feature(10),
          "rejection damaged the source or successful observations survived");
    for (int eye : {0, 1})
        add(10, 4, eye);
    Tracks next;
    ShortTrackUpdate retry;
    retry.append(db.at_timestamp(4), {}, next, 40, 0, 1, 3, 4);
    check(next.empty(), "an already fused observation was reused");
}
