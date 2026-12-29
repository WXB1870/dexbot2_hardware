#pragma once
#include "ipc_protocol.hpp"

namespace robot_ipc {
// Only samples actually written to SHM are eligible. A 500 Hz bridge can
// publish 100 different commands per 200 ms lease. Never interpolate IDs.
class CommandReceipts {
    struct Entry {
        uint64_t session{}, writer{}, sample{}, stamp{}, first_write{};
    };
    std::array<Entry, 128> entries_{};
    std::size_t next_{};
public:
    void written(const Command& out, uint64_t stamp) noexcept {
        if (out.enable != 1 || !out.sample || !stamp) {
            clear();
            return;
        }
        const auto& old = entries_[(next_ + entries_.size() - 1) % entries_.size()];
        if (old.session == out.session && old.writer == out.writer && old.sample == out.sample)
            return; // Never renew a repeated sample.
        entries_[next_] = {out.session, out.writer, out.sample, stamp, out.published_ns};
        next_ = (next_ + 1) % entries_.size();
    }
    void clear() noexcept {
        if (entries_[0].sample) entries_ = {};
        next_ = 0;
    }
    uint64_t lookup(const Command& out, const Feedback& fb) const noexcept {
        if (out.enable != 1 || !out.writer || !out.session || fb.session != out.session ||
            !fb.accepted_sample || fb.accepted_sample > out.sample || fb.error ||
            fb.state != uint64_t(State::Active)) return 0;
        for (std::size_t i = 1; i <= entries_.size(); ++i) {
            const auto& e = entries_[(next_ + entries_.size() - i) % entries_.size()];
            if (e.sample == fb.accepted_sample && e.writer == out.writer && e.session == fb.session)
                return fb.timestamp_ns >= e.first_write ? e.stamp : 0;
            if (!e.sample || e.sample < fb.accepted_sample) break;
        }
        return 0;
    }
};
} // namespace robot_ipc
