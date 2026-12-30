"""
FM Pilot's turn settings: what tells the driving model about a signaled turn (FM_TurnDesire) and when it is told again (FM_RepeatDesires),
and the steering help in it (FM_TurnMode): StarPilot Turn Assist's curvature ramps and low-speed torque assist, or EVP Follow Path
(evp_turn.py, from EVPilot).

The rest is ported from StarPilot via FM Pilot's StarPilot port 546ad3b68: starpilot/lateral and starpilot/navigation.

Copyright (c) 2018, Comma.ai, Inc.
Copyright (c) 2026, firestar5683 and StarPilot contributors
SPDX-License-Identifier: MIT
"""
