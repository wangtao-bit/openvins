#pragma once

#include "xingji/tracking/track_history.hpp"
#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace xingji::fusion {

// One update only. The tracker owns the original tracks; MSCKF can freely
// prune, triangulate and reject the two-clone copies without changing them.
class ShortTrackUpdate {
    using Track = std::shared_ptr<xingji::sensing::TrackHistory>;
    std::unordered_map<size_t, Track> sources;

public:
    int rejected = 0;
    double peak_rejected_ratio = 0;
    void gate_reject(size_t id, double ratio) {
        if (!sources.count(id))
            return;
        ++rejected;
        if (std::isfinite(ratio))
            peak_rejected_ratio = std::max(peak_rejected_ratio, ratio);
    }

    size_t size() const { return sources.size(); }

    static bool paired(const Track& f, size_t id, double prev, double now) {
        const auto it = f->timestamps.find(id);
        return it != f->timestamps.end() && it->second.size() >= 2 && it->second.back() == now &&
               it->second[it->second.size() - 2] == prev;
    }

    static bool spans_clones(const Track& f) {
        const double* first = nullptr;
        for (const auto& eye : f->timestamps) {
            if (eye.second.empty())
                continue;
            if (!first)
                first = &eye.second.front();
            if (eye.second.front() != *first || eye.second.back() != *first)
                return true;
        }
        return false;
    }

    void append(const std::vector<Track>& live, const std::vector<Track>& slam, std::vector<Track>& batch,
                int limit, size_t left, size_t right, double prev, double now) {
        const int budget = std::min(8, limit - int(batch.size()));
        if (budget <= 0 || left == right || !(prev < now))
            return;
        std::unordered_set<size_t> reserved;
        for (const auto& f : slam)
            reserved.insert(f->featid);
        for (const auto& f : batch)
            reserved.insert(f->featid);
        std::vector<Track> candidates;
        for (const auto& f : live) {
            if (f->to_delete || reserved.count(f->featid))
                continue;
            if (paired(f, left, prev, now) && paired(f, right, prev, now))
                candidates.push_back(f);
        }
        const auto count = std::min(candidates.size(), size_t(budget));
        // KLT assigns increasing IDs. Prefer earlier detections regardless of DB iteration order.
        std::partial_sort(candidates.begin(), candidates.begin() + count, candidates.end(),
                          [](const Track& a, const Track& b) { return a->featid < b->featid; });
        for (size_t i = 0; i < count; ++i) {
            const auto& f = candidates[i];
            auto recent = std::make_shared<xingji::sensing::TrackHistory>();
            recent->featid = f->featid;
            for (size_t id : {left, right}) {
                recent->timestamps[id] = {prev, now};
                const auto &raw = f->uvs.at(id), &norm = f->uvs_norm.at(id);
                recent->uvs[id].assign(raw.end() - 2, raw.end());
                recent->uvs_norm[id].assign(norm.end() - 2, norm.end());
            }
            sources.emplace(f->featid, f);
            batch.push_back(recent);
        }
    }

    int consume(const std::vector<Track>& accepted) const {
        if (sources.empty())
            return 0;
        int used = 0;
        for (const auto& f : accepted) {
            const auto it = sources.find(f->featid);
            if (it == sources.end())
                continue;
            it->second->to_delete = true;
            ++used;
        }
        return used;
    }
};
} // namespace xingji::fusion
