# roxx_watchdog_rs

The safety process. Reads telemetry, decides, acts, records. Nothing else.

## Two binaries, on purpose

| binary | links ROS | job |
|---|---|---|
| `roxx_watchdog` | **no** | the decision loop, the actuation, the blackbox |
| `roxx_watchdog_bridge` | yes (on the flight image) | republishes blackbox decisions on `/roxx/watchdog/decision` |

The watchdog does not link DDS, rclpy, or anything that can block on a peer. Its safety
argument is that it keeps running and keeps landing the aircraft when the ROS graph is
wedged — a watchdog that shares a middleware with the thing it watches is not a watchdog.

The decision therefore leaves the safety process through **the blackbox file**, which
already exists, already fsyncs every decision record, and already survives a power cut.
`roxx_watchdog_bridge` tails that file and republishes. Latency is one fsync plus a 20 ms
poll, about 30 ms, against a fastest ladder step of 300 ms (`link_warn_ms`).

That indirection has a cost worth stating: if the bridge dies, `/roxx/watchdog/decision`
stops arriving. The mission manager and the GCS both treat silence as *unknown*, not as
*continue* — see the staleness handling in `gcs_bridge.py`, where a greyed panel is the
default state rather than a latched green one.

## The ladder

50 Hz evaluation, 2 s de-escalation so a single bad sample cannot flap the mission.

| level | trigger | action |
|---|---|---|
| `continue` | everything nominal | fly |
| `warn` | link age > 300 ms | log, keep flying |
| `return_home` | battery < 32 %, or link lost 3 s, or mission time > max − 240 s, or position σ > 0.50 m for 2 s | RTH |
| `land_in_place` | battery < 22 %, or link lost 8 s, or geofence breach held 0.30 s, or altitude outside 2.20 / −0.10 m for 1.5 s | descend where it is |
| `cut_motors` | battery < 8 % | stop |

Escalation is immediate; de-escalation waits 2 s. Both directions are tested in
`tests/ladder_replay.rs` by replaying telemetry at 1000× real time and asserting
byte-identical decisions.

## Blackbox

Append-only JSONL, one record per line: `boot`, `decision`, `telemetry`. Decisions and boot
records are `fsync`'d immediately; telemetry is flushed at 2 Hz. On a full SD card the
writer degrades to a temp file and then to stderr — it **never refuses to start**, because a
watchdog that will not run because the disk is full is a watchdog that will not land the
aircraft.

Read it with `tools/bag_scripts/blackbox_summary.py`, which leads with state *transitions*
because in a crash the cause is always earlier than the symptom.

## Build

```bash
cargo test --release          # 19 ladder tests + bridge parser tests
cargo build --release         # both binaries
```

`tools/run_all_tests.sh` skips this suite when `cargo` is absent rather than failing, and
says so in its output: a silently skipped safety suite is worse than a red one.
