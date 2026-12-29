#pragma once
/*
 * Candidate-only sliced CoE SDO engine (option B1).
 *
 * Why this exists
 * ---------------
 * The arm CSP candidate switches drive Kp (0x60FB:01) at runtime. Doing that
 * with ec_SDOread/ec_SDOwrite from a second thread puts mailbox frames on the
 * wire concurrently with the 1 ms PDO frame. Measured effect on this robot:
 * PDO receive time climbed 145 us -> 260 us -> 395 us as mailbox traffic
 * overlapped, and one PDO response then failed to return inside EC_TIMEOUTRET
 * (2000 us), which latched the WKC stop. SOEM's own rx diagnostics recorded
 * the interleaving as rx_other_index incrementing every cycle.
 *
 * This engine performs the same expedited SDO transfers from inside the PDO
 * thread while issuing AT MOST ONE EtherCAT datagram per step() call. The
 * caller steps it once per PDO cycle, so mailbox and process data are
 * serialised in time instead of racing, and rx_other_index stays at zero.
 *
 * Deliberate limits
 * -----------------
 *   - Expedited transfers only (1..4 payload bytes). No segmented transfer,
 *     no complete access. 0x60FB:01 is int16, which is all this candidate
 *     needs. A larger object must not be routed through here.
 *   - No emergency / EoE / FoE demultiplexing. A mailbox response that is not
 *     the expected CoE SDO response is a hard failure, not something to skip.
 *   - A datagram that returns no work counter is a HARD FAILURE. The engine
 *     never silently retries a lost frame: on this robot a lost frame is
 *     exactly what the WKC policy must latch on, and hiding it here would
 *     defeat that. Only the slave mailbox handshake (waiting for SM0 to go
 *     empty or SM1 to go full) spans cycles, bounded by max_wait_cycles.
 *
 * What it does NOT fix
 * --------------------
 * Each datagram still uses the caller-supplied timeout, and SOEM's datagram
 * layer blocks for up to that long. So a single lost mailbox datagram can
 * still stretch one cycle. This removes the interleaving that caused the loss;
 * it does not formally bound the worst case. Bounding it is option B2: pass a
 * short timeout here and accept retry-on-timeout semantics.
 *
 * Requires "ethercat.h" to have been included (inside extern "C") first.
 */

#include <cstdint>
#include <cstring>

namespace sliced_coe {

/* Wire layout of an expedited CoE SDO request/response. This mirrors SOEM's
 * ec_SDOt, which ethercatcoe.c keeps private; the layout is fixed by
 * ETG.1000 and is not ours to choose. Only the first 16 bytes are used. */
#pragma pack(push, 1)
struct SdoFrame {
    ec_mbxheadert MbxHeader;
    uint16_t      CANOpen;
    uint8_t       Command;
    uint16_t      Index;
    uint8_t       SubIndex;
    uint8_t       data[4];
};
#pragma pack(pop)
static_assert(sizeof(SdoFrame) == sizeof(ec_mbxheadert) + 10,
              "expedited SDO frame layout must stay packed");

enum class Op : uint8_t { Read, Write };

enum class Phase : uint8_t {
    Idle,        /* nothing in flight; step() costs one branch */
    TxWaitEmpty, /* polling SM0 status until the write mailbox is free */
    TxWrite,     /* writing the SDO request into the slave mailbox */
    RxWaitFull,  /* polling SM1 status until a response is available */
    RxRead,      /* reading and parsing the response */
    Done,
    Failed
};

class Engine {
public:
    /* Upper bound on how many PDO cycles one transfer may spend waiting for
     * the slave mailbox handshake. At 1 kHz this is a wall-clock budget. */
    static constexpr unsigned kDefaultMaxWaitCycles = 200;

    void begin(Op op, uint16_t slave, uint16_t index, uint8_t subindex,
               int16_t value, int datagram_timeout_us,
               unsigned max_wait_cycles = kDefaultMaxWaitCycles) noexcept
    {
        op_ = op;
        slave_ = slave;
        index_ = index;
        subindex_ = subindex;
        value_ = value;
        timeout_us_ = datagram_timeout_us;
        max_wait_cycles_ = max_wait_cycles;
        phase_ = Phase::TxWaitEmpty;
        wait_cycles_ = 0;
        total_cycles_ = 0;
        datagrams_ = 0;
        abort_code_ = 0;
        reason_ = nullptr;
    }

    void reset() noexcept { phase_ = Phase::Idle; reason_ = nullptr; }

    /* Issues at most one EtherCAT datagram. Call once per PDO cycle. */
    void step() noexcept
    {
        switch (phase_) {
        case Phase::TxWaitEmpty: ++total_cycles_; step_tx_wait_empty(); break;
        case Phase::TxWrite:     ++total_cycles_; step_tx_write();      break;
        case Phase::RxWaitFull:  ++total_cycles_; step_rx_wait_full();  break;
        case Phase::RxRead:      ++total_cycles_; step_rx_read();       break;
        case Phase::Idle:
        case Phase::Done:
        case Phase::Failed:
            break;
        }
    }

    bool busy() const noexcept
    {
        return phase_ != Phase::Idle && phase_ != Phase::Done &&
               phase_ != Phase::Failed;
    }
    bool done() const noexcept { return phase_ == Phase::Done; }
    bool failed() const noexcept { return phase_ == Phase::Failed; }
    Phase phase() const noexcept { return phase_; }
    int16_t value() const noexcept { return value_; }
    uint32_t abort_code() const noexcept { return abort_code_; }
    unsigned datagrams() const noexcept { return datagrams_; }
    unsigned cycles() const noexcept { return total_cycles_; }
    const char *reason() const noexcept { return reason_ ? reason_ : "none"; }

    static const char *phase_name(Phase p) noexcept
    {
        switch (p) {
        case Phase::Idle:        return "idle";
        case Phase::TxWaitEmpty: return "tx-wait-empty";
        case Phase::TxWrite:     return "tx-write";
        case Phase::RxWaitFull:  return "rx-wait-full";
        case Phase::RxRead:      return "rx-read";
        case Phase::Done:        return "done";
        case Phase::Failed:      return "failed";
        }
        return "?";
    }

private:
    void fail(const char *why) noexcept { reason_ = why; phase_ = Phase::Failed; }

    /* Returns false once the handshake budget is spent. */
    bool spend_wait_cycle() noexcept
    {
        if (++wait_cycles_ <= max_wait_cycles_) return true;
        fail("slave mailbox handshake exceeded cycle budget");
        return false;
    }

    void step_tx_wait_empty() noexcept
    {
        uint8_t sm = 0;
        ++datagrams_;
        const int wkc = ecx_FPRD(ecx_context.port, ec_slave[slave_].configadr,
                                 ECT_REG_SM0STAT, sizeof(sm), &sm, timeout_us_);
        if (wkc <= 0) { fail("SM0 status datagram returned no work counter"); return; }
        if (sm & 0x08) { spend_wait_cycle(); return; } /* still full */
        phase_ = Phase::TxWrite;
        wait_cycles_ = 0;
    }

    void step_tx_write() noexcept
    {
        SdoFrame req{};
        req.MbxHeader.length = htoes(0x000a);
        req.MbxHeader.address = htoes(0x0000);
        req.MbxHeader.priority = 0x00;
        const uint8_t cnt = ec_nextmbxcnt(ec_slave[slave_].mbx_cnt);
        ec_slave[slave_].mbx_cnt = cnt;
        req.MbxHeader.mbxtype = uint8_t(ECT_MBXT_COE + MBX_HDR_SET_CNT(cnt));
        req.CANOpen = htoes(uint16_t(ECT_COES_SDOREQ << 12));
        if (op_ == Op::Read) {
            req.Command = ECT_SDO_UP_REQ;
        } else {
            /* Expedited download, payload size encoded in bits 2..3. */
            req.Command = uint8_t(ECT_SDO_DOWN_EXP |
                                  (((4 - int(sizeof(int16_t))) << 2) & 0x0c));
            std::memcpy(req.data, &value_, sizeof(value_));
        }
        req.Index = htoes(index_);
        req.SubIndex = subindex_;
        sent_index_ = req.Index;

        /* SOEM transmits a full-size mailbox buffer; the slave's mailbox
         * length may exceed the 16 request bytes, so pad through a real
         * ec_mbxbuft rather than handing over a short struct. */
        /* Same bound SOEM's ecx_mbxsend enforces; mbx is only EC_MAXMBX+1. */
        if (ec_slave[slave_].mbx_l < sizeof(req) || ec_slave[slave_].mbx_l > EC_MAXMBX) {
            fail("slave write mailbox length out of range"); return;
        }
        ec_mbxbuft mbx;
        ec_clearmbx(&mbx);
        std::memcpy(&mbx, &req, sizeof(req));

        ++datagrams_;
        const int wkc = ecx_FPWR(ecx_context.port, ec_slave[slave_].configadr,
                                 ec_slave[slave_].mbx_wo, ec_slave[slave_].mbx_l,
                                 &mbx, timeout_us_);
        if (wkc <= 0) { fail("mailbox write datagram returned no work counter"); return; }
        phase_ = Phase::RxWaitFull;
        wait_cycles_ = 0;
    }

    void step_rx_wait_full() noexcept
    {
        uint16_t sm = 0;
        ++datagrams_;
        const int wkc = ecx_FPRD(ecx_context.port, ec_slave[slave_].configadr,
                                 ECT_REG_SM1STAT, sizeof(sm), &sm, timeout_us_);
        if (wkc <= 0) { fail("SM1 status datagram returned no work counter"); return; }
        sm = etohs(sm);
        if (!(sm & 0x08)) { spend_wait_cycle(); return; } /* no response yet */
        phase_ = Phase::RxRead;
        wait_cycles_ = 0;
    }

    void step_rx_read() noexcept
    {
        if (ec_slave[slave_].mbx_rl < sizeof(SdoFrame) || ec_slave[slave_].mbx_rl > EC_MAXMBX) {
            fail("slave read mailbox length out of range"); return;
        }
        ec_mbxbuft mbx;
        ec_clearmbx(&mbx);
        ++datagrams_;
        const int wkc = ecx_FPRD(ecx_context.port, ec_slave[slave_].configadr,
                                 ec_slave[slave_].mbx_ro, ec_slave[slave_].mbx_rl,
                                 &mbx, timeout_us_);
        if (wkc <= 0) { fail("mailbox read datagram returned no work counter"); return; }

        SdoFrame res{};
        std::memcpy(&res, &mbx, sizeof(res));
        parse(res);
    }

    void parse(const SdoFrame &res) noexcept
    {
        if ((res.MbxHeader.mbxtype & 0x0f) != ECT_MBXT_COE) {
            fail("mailbox response is not CoE"); return;
        }
        if (res.Command == ECT_SDO_ABORT) {
            std::memcpy(&abort_code_, res.data, sizeof(abort_code_));
            abort_code_ = etohl(abort_code_);
            fail("slave returned SDO abort");
            return;
        }
        if ((etohs(res.CANOpen) >> 12) != ECT_COES_SDORES) {
            fail("mailbox response is not an SDO response"); return;
        }
        if (res.Index != sent_index_) {
            fail("SDO response index mismatch"); return;
        }
        if (op_ == Op::Write) {
            if (res.SubIndex != subindex_) {
                fail("SDO response subindex mismatch"); return;
            }
        } else {
            if (!(res.Command & 0x02)) {
                fail("SDO upload response is not expedited"); return;
            }
            const unsigned bytes = 4u - ((unsigned(res.Command) >> 2) & 0x03u);
            if (bytes < sizeof(int16_t)) {
                fail("SDO upload response shorter than int16"); return;
            }
            int16_t v = 0;
            std::memcpy(&v, res.data, sizeof(v));
            value_ = v;
        }
        phase_ = Phase::Done;
    }

    Phase phase_ = Phase::Idle;
    Op op_ = Op::Read;
    uint16_t slave_ = 0, index_ = 0, sent_index_ = 0;
    uint8_t subindex_ = 0;
    int16_t value_ = 0;
    int timeout_us_ = 0;
    unsigned max_wait_cycles_ = kDefaultMaxWaitCycles;
    unsigned wait_cycles_ = 0, total_cycles_ = 0, datagrams_ = 0;
    uint32_t abort_code_ = 0;
    const char *reason_ = nullptr;
};

} // namespace sliced_coe
