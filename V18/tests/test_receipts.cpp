#include "../S600/bridge/command_receipts.hpp"
#include <cassert>

int main() {
    using namespace robot_ipc;
    Command c{};
    Feedback f{};
    CommandReceipts h;
    c.session = f.session = 7;
    c.enable = 1;
    c.writer = 12;
    f.state = uint64_t(State::Active);
    f.timestamp_ns = 500;
    constexpr uint64_t sent = 1798528429181150511ULL;
    for (auto id : {596, 605, 606}) {
        c.sample = id;
        c.published_ns = 400 + id - 596;
        h.written(c, sent + id - 605);
    }
    f.accepted_sample = 605;
    assert(h.lookup(c, f) == sent);
    f.accepted_sample = 603;
    assert(!h.lookup(c, f));
    f.accepted_sample = 606;
    h.written(c, sent + 5000);
    assert(h.lookup(c, f) == sent + 1);
    ++c.writer;
    assert(!h.lookup(c, f));
    --c.writer;
    ++f.session;
    assert(!h.lookup(c, f));
    --f.session;
    f.timestamp_ns = 390;
    assert(!h.lookup(c, f));
    f.timestamp_ns = 500;
    for (int i=0; i<128; ++i) {
        ++c.sample;
        h.written(c, sent + 2 + i);
    }
    assert(!h.lookup(c, f));
    f.accepted_sample = c.sample;
    assert(h.lookup(c, f) == sent + 129);
    h.clear();
    assert(!h.lookup(c, f));
}
