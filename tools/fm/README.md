# FM Pilot log tools

Offline tools that read rlogs (`~/fm-logs/<route>--<seg>/rlog.zst`). Run them from the repo root with the repo's
`PYTHONPATH` (see `CLAUDE.md` on `fm-dev-sync-a`). They don't change anything in the repo or on the comma.

## steer_report.py: why did the wheel do that?

A short explanation of what happened to the steering at a bookmark or a route time, stage by stage, then a 0.1 s
trace:

```bash
python tools/fm/steer_report.py 00000156--85aa196382--1 +43.0       # one moment (s into the segment)
python tools/fm/steer_report.py 00000156--1 43 --before 6 --after 2  # the hash may be left out
python tools/fm/steer_report.py --bookmarks 00000159 --no-trace      # every bookmark in the route's local segments
```

Times are seconds from the segment's first carState, the same clock as the other FM tools. Each moment is checked
stage by stage:

- **model**: what the model asked (`modelV2.action.desiredCurvature`), with the turn desire and Queue Guard. A jump
  in the request counts only when it goes away from the turn desire (or there is none); a jump into the turn is listed.
  A turn-desire, Queue Guard or Blendful change within 0.5 s before a swing is reported with it (modeld's FM logic is
  part of the model path).
- **controls**: what controlsd made of it. The FM steps (Follow the Plan, Lane Guard, off-tracking, Keep Straight, No
  Swing-Out, the curvature limits) are replayed with the drive's settings from initData and checked against the log.
- **card**: the angle the car code sent, and which of `ext_controller.py`'s limits held it back: the VM max angle
  (lateral accel), the VM rate (lateral jerk), the EPAS angle envelope, the EPAS rate budget or the panda step. The
  limit named is the last one that moved the angle; a rate limit says which angle limit it was moving toward. In
  torque mode: what openpilot commanded on 0x120 (read as positive left) and whether the rate limit or the
  driver-torque allowance (`apply_driver_steer_torque_limits`) held it.
- **CAN**: sendcan against the panda's echo (an echo pairs with a send at most 50 ms older; the counter, shifted as
  pandad's keepalive shifts it, pairs the constant 0x100/0x120 frames), and the keepalive's repeats when card was late.
- **rack**: 0x390 from both racks.
- **wheel and truck**: the wheel angle, and yaw rate / speed against what the wheel implies.
- **driver**: torque from ext_controller's torsion observer, plus the press flag, wheel touch, hands-on level and
  gas/brake, and every angle <-> torque handover. The press flag counts only when held 0.3 s.

The cause is named only from strong findings that come before you stepped in, are still going within 1 s of your input,
and that your input corrected. Your input has to go against what the finding did to the wheel, except for a car-code
limit that started first: that is the cause and your input is read as a response to it. A controlsd change this
checkout's replay doesn't reproduce is "uncertain: ... settings may have changed mid-drive". Otherwise the report
says **uncertain** and why. "When you stepped in the model asked X; you took the truck to Y" compares the model's
request with the curvature you steered to. It counts as a model-path cause only when you steered the way the turn
desire pointed.

Bus roles (checked on 00000156--85aa196382--1):

| src | what |
|-----|------|
| 0 | primary car side: primary rack 0x390 |
| 1 | HS |
| 2 | primary ACM side: the stock ACM's own 0x100/0x110/0x120 |
| 4 | red panda bus 0, front-object car side: front-object rack 0x390 |
| 5 | park assist |
| 6 | front-object ACM side |
| 128 + b | frames the panda put on bus b. Ours are sendcan bus 0 (0x110, 0x100, 0x120) and bus 4 (0x110, 0x100) |

The primary rack reads EacStatus 2 (active) and the front-object rack reads 3 (standby) while openpilot steers on
angle. That is normal, as in the stock captures.

Limits: the replays run this checkout's code (a drive on another build can differ; the report says when it can't
reproduce the log). Settings come from initData only (a mid-drive change shows as a replay mismatch; every report
says so). Curb Guard
isn't recomputed. The truck is compared with the wheel only above 3 m/s. Nothing in the signals says where the road
went, so a path that was simply wrong for the road stays "uncertain" unless you corrected it. Tests:
`python -m pytest tools/fm/tests/test_steer_report.py`.
