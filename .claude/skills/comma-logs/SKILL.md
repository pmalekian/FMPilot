---
name: comma-logs
description: Fetch rlogs from Frankie's comma through comma connect and analyze them. Use whenever he asks to look at a drive or log by time, date, route or description ("look at the most recent log", "the log from 10 minutes ago", "that turn around 2:15 today", "yesterday's drive home", "segments 3-5 of 000001a3--c20ba54385"), or a log needed for analysis isn't on this PC yet.
---

# Fetch logs from the comma via comma connect

`tools/fm/connect.py` finds the drive, asks the comma to upload any rlog the cloud doesn't have yet (works on his
phone hotspot while driving), waits, and downloads to `~/fm-logs/<route>--<n>/rlog.zst`. It only lists and uploads
logs; it changes nothing on the comma. Run from the repo root with the venv:

```bash
cd ~/fmpilot && source .venv/bin/activate
python tools/fm/connect.py drives --since 2d --device      # what drives exist, local times; --device adds the comma's own list
python tools/fm/connect.py fetch --latest --segs last3
python tools/fm/connect.py fetch --at "10m ago"
python tools/fm/connect.py fetch --at "2026-11-28 14:15" --around 2
python tools/fm/connect.py fetch --from "13:50" --to "14:02"
python tools/fm/connect.py fetch --route 000001a3--c20ba54385 --segs 3-7
```

The last lines after `FOLDERS:` are the downloaded segment folders. Pass them to the tools in `tools/fm`
(`turns.py`, `timeline.py`, `events.py`, `lead.py`, `sway.py`, `dm.py`, `settle.py`, `jetlink.py`).

## Turning his words into a fetch

- Times are his local time (the PC's zone, America/Chicago). Relative times ("10 minutes ago") go in as `--at "10m ago"`.
  For a date or a drive described in words ("yesterday's drive home"), run `drives --date YYYY-MM-DD` (or `--since`)
  first, pick the drive from its times, and say which one you picked.
- Each segment is one minute. Fetch only what he names: a moment is the one segment containing it (`--at`, no
  `--around`); a stretch ("from 2:10 to 2:14", "the turn onto Main") is the segments covering it (`--from/--to`). Add
  a neighbor only if the event turns out to run across a segment boundary, and say so. For "the drive" or "the last drive", don't pull every segment blindly: long drives
  are ~11-14 MB per minute (rlog.zst) over his hotspot. If he didn't say which part, fetch `--qlog` for the whole drive (small)
  to find the events he describes, then fetch rlogs only for those segments. Over ~10 rlog segments, say how many and
  why before fetching. `--max-segs` (30) refuses larger requests.
- "Most recent" while he's still driving: `--latest --segs last3` (the segment being recorded is skipped and noted).
- Run fetch in the background if it will wait on uploads (it polls up to `--wait` 900 s), and tell him briefly what
  you're waiting on.

## When it fails

- `not signed in` / `token expired`: ask him to run, in Ubuntu (WSL), `cd ~/fmpilot && source .venv/bin/activate &&
  python tools/fm/connect.py login` (opens a browser on the PC for Google sign-in; `login github` or `login apple`
  also work). From his phone he can instead get a token at https://jwt.comma.ai and paste it; then run
  `python tools/fm/connect.py login --jwt <token>` yourself. The token is stored in `~/.comma/auth.json`; never echo it.
- `the comma is offline`: it uploads only while it's on (driving, or awake after a drive) with a connection. Segments
  already in the cloud still download. Tell him, and fall back to `ssh comma` + `scp -O` if he's home on Wi-Fi
  (see CLAUDE.md).
- `ssh comma` times out while connect says the comma is online: its home address changed. Run
  `python tools/fm/connect.py find` (scans the home network, confirms the comma by dongle id, updates `~/.ssh/config`).
- The comma's storage runs near full (10% free on Nov 28), so it deletes old logs fast: fetch soon after a drive.
- `upload not finished`: re-run the same fetch later; finished segments are kept and not downloaded again.
- `not on the comma`: the comma deleted it to free space, or that segment was never recorded.
