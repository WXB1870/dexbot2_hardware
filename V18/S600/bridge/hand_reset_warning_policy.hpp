#pragma once

#include <cstdint>

namespace hand_reset_warning_policy {

// Candidate-only recovery attempt for the exact status seen on the right
// thumb while both hands were idle. This does not approve position commands.
constexpr bool right_thumb_reset_only(int hand, int finger, uint16_t state)
{
    return hand == 1 && finger == 0 && state == 0x0002U;
}

// Opt-in recovery attempt for ANY finger reporting exactly 0x0002 (position
// over limit), used by --hand-reset-limit-recover. Like the right-thumb rule
// it only carries the finger through ONE vendor 0x55 reset attempt: it never
// approves position commands, never relaxes angle limits, and a state that
// survives the reset still withholds reset_ready.
constexpr bool position_limit_reset_only(uint16_t state)
{
    return state == 0x0002U;
}

} // namespace hand_reset_warning_policy
