#!/usr/bin/env bash
baseline="$HOME/dexbot2_ws/releases/dexbot2-teleop-20261207.t8OIhL"
candidate="$HOME/dexbot2_ws/candidates/v18-contact-1229.tgCj5fBx"
source "$baseline/teleop_env.bash" || return
source "$candidate/install/local_setup.bash" || return
export PYTHONPATH="$candidate/input:${PYTHONPATH}"
