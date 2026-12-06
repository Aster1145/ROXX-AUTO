//! ROXX AirMouse — independent safety watchdog and blackbox recorder.
//!
//! # Why this is a separate process, in a separate language
//!
//! Everything else in this stack is ROS 2 / C++ / Python.  The watchdog is a
//! standalone Rust binary that does not link against ROS at all, and that is the
//! point:
//!
//! * **Shared fate.** A watchdog implemented as another ROS node shares an allocator,
//!   a DDS participant and a thread pool with the thing it is watching.  When
//!   Cartographer runs out of memory in a 15 m maze (it does), it takes the watchdog
//!   with it.  This binary has its own address space, its own heap, and no DDS.
//! * **Latency.** The Q6A is doing VIO, YOLO host-side NMS, Cartographer, Nav2 and
//!   GTSAM across a tri-cluster CPU (1 A78 prime, 3 A78, 4 A55).  A deadline miss in a
//!   Python node is measured in *seconds*;
//!   here the decision loop is a `loop { }` with no allocations and no async runtime.
//! * **Auditability.** A competition safety officer can read this file end to end in
//!   ten minutes and see every path to a motor stop.  The same cannot be said of a
//!   node graph.
//!
//! # What it does
//!
//! Three jobs, in priority order:
//!
//! 1. **Watchdog.** ~50 Hz check of battery, link age, geofence, altitude, and the
//!    mission clock.  Each rule has an escalation ladder (WARN -> RTH -> LAND ->
//!    KILL) so the drone is never surprised by a single threshold.
//! 2. **Blackbox.** Append-only JSONL of every state change (fsync'd immediately) and
//!    of telemetry at 2 Hz (batched, fsync'd every 500 ms).  The split is deliberate:
//!    a lost telemetry sample costs nothing, a lost decision costs the whole point of
//!    the blackbox.  `blackbox_log.rs` owns this.
//! 3. **Deadman.** If the *operator's* GCS heartbeat stops arriving during a mission,
//!    the watchdog does NOT immediately land: a dropped Wi-Fi packet is not an
//!    emergency.  It climbs the ladder on the link-age rule, which gives the operator
//!    a predictable 3 s grace period to recover before RTH begins.
//!
//! # What it deliberately does NOT do
//!
//! It never decides *where* to fly.  It has no map, no pose, and no notion of
//! survivors.  Its only outputs are "keep going", "come home", "land now" and
//! "cut the motors".  An autonomous system whose safety process understands the
//! mission is a safety process that can be confused by the mission.

use roxx_watchdog_rs::blackbox_log::{Blackbox, Event};
use roxx_watchdog_rs::rules::{Action, Config, Ladder, Telemetry};

use std::time::{Duration, Instant};

/// Decision loop period. 50 Hz.
///
/// Not 5 Hz: at 0.45 m/s, 200 ms is 9 cm, and a geofence check at 5 Hz can allow
/// 18 cm of overshoot past the boundary.  At 50 Hz the overshoot is 2 cm, which is
/// inside the tolerance the organisers actually measure.
const LOOP_PERIOD: Duration = Duration::from_millis(20);

fn main() {
    // Configuration comes from a YAML-ish key=value file, parsed by hand, because
    // pulling in a YAML crate to read 12 numbers is how a build breaks at the field.
    let cfg = Config::from_env_and_args();
    cfg.log_summary();

    // A blackbox that cannot open must not stop the watchdog: see blackbox_log.rs.
    let mut bb = match Blackbox::open(&cfg.blackbox_path) {
        Ok(b) => b,
        Err(e) => panic!("blackbox and fallback both unavailable: {e}"),
    };
    if bb.degrades_to_stderr() {
        eprintln!("[watchdog] WARN: blackbox degraded, records may not survive power loss");
    }
    bb.record(Event::boot(&cfg));

    let mut ladder = Ladder::new();
    let mut telemetry = Telemetry::default();
    let mut last_decision = Action::Continue;
    let mut last_bb_flush = Instant::now();
    let mut last_report = Instant::now();
    let mut sample_count: u64 = 0;

    println!("[watchdog] armed: {} rules, loop {:.0} Hz",
             ladder.rule_count(), 1.0 / LOOP_PERIOD.as_secs_f64());

    loop {
        let frame_start = Instant::now();

        // ---- 1. ingest -------------------------------------------------
        // In the shipped system this is a line-oriented UDP/Unix-socket datagram from
        // a tiny bridge process; see docs/system_icd.md.  In `--replay` mode it reads
        // a recorded telemetry stream, which is how the ladder is regression-tested
        // against real flights (tests/ladder_replay.rs).
        if let Some(sample) = telemetry.poll() {
            sample_count = sample_count.wrapping_add(1);
            telemetry.update(sample);
        }

        // ---- 2. decide -------------------------------------------------
        let decision = ladder.evaluate(&telemetry, &cfg);
        if decision != last_decision {
            // Any change in decision is the single most important thing in the log.
            bb.record(Event::decision(last_decision, &decision, &telemetry, &ladder));
            println!("[watchdog] {:?} -> {:?} (t={:.1}s, {})",
                     last_decision, decision, telemetry.mission_t_s(),
                     decision.reason());
            last_decision = decision;
            ladder.actuate(decision, &cfg);
        }

        // ---- 3. record -------------------------------------------------
        // 2 Hz telemetry to the blackbox; 50 Hz would be 100 MB over a 30 min
        // mission and the SD card is the least reliable part of the aircraft.
        if last_bb_flush.elapsed() >= Duration::from_millis(500) {
            bb.record(Event::telemetry(&telemetry, sample_count));
            // fsync here, not on every sample: one lost telemetry sample is fine,
            // one lost *decision* is not, and decisions fsync immediately.
            if let Err(e) = bb.flush() {
                eprintln!("[watchdog] blackbox flush failed: {e}");
            }
            last_bb_flush = Instant::now();
        }

        // ---- 4. heartbeat ----------------------------------------------
        if last_report.elapsed() >= Duration::from_secs(1) {
            println!(
                "[watchdog] t={:.0}s batt={:.0}% link={:.0}ms alt={:.2}m fence={} state={:?}",
                telemetry.mission_t_s(),
                telemetry.battery_pct,
                telemetry.link_age_ms,
                telemetry.altitude_m,
                if telemetry.geofence_ok { "ok" } else { "BREACH" },
                ladder.state_name(),
            );
            last_report = Instant::now();
        }

        // ---- 5. sleep the remainder of the period -----------------------
        // Never `sleep(LOOP_PERIOD)` unconditionally: if the loop body ever takes
        // longer than the period we want to know, not to silently run at 20 Hz.
        let elapsed = frame_start.elapsed();
        if elapsed < LOOP_PERIOD {
            std::thread::sleep(LOOP_PERIOD - elapsed);
        } else if sample_count % 250 == 0 && sample_count > 0 {
            eprintln!("[watchdog] WARN: loop overran by {:?}", elapsed - LOOP_PERIOD);
        }
    }
}
