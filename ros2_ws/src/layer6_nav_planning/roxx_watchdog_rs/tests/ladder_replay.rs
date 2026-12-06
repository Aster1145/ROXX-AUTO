//! Regression tests for the safety ladder.
//!
//! These are the most important tests in the repository. Every other test protects a
//! score line; these protect the airframe and the people in the arena.
//!
//! Run with `cargo test`. The ladder is time-injected so every test below is
//! deterministic and runs in milliseconds.

use std::time::{Duration, Instant};

use roxx_watchdog_rs::rules::{Action, Config, Ladder, Sample, Telemetry};

/// Drive the telemetry forward by `dt` with a flat sample.
fn step(t: &mut Telemetry, now: &mut Instant, dt: f32, s: Sample) {
    *now += Duration::from_secs_f32(dt);
    t.update_at(s, *now);
}

fn base_sample() -> Sample {
    Sample {
        battery_pct: 100.0,
        voltage_v: 16.8,
        altitude_m: 0.75,
        link_age_ms: 20,
        geofence_ok: true,
        mission_t_s: 10.0,
        armed: true,
        position_sigma_m: 0.05,
    }
}

// --------------------------------------------------------------------------- //
//  Battery ladder
// --------------------------------------------------------------------------- //
#[test]
fn fresh_battery_keeps_flying() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    for _ in 0..50 {
        step(&mut t, &mut now, 0.02, base_sample());
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);
}

#[test]
fn battery_advisory_then_rth_then_land_then_cut() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();

    // 100 % -> advisory band (rth + 5 = 37 %)
    let mut s = base_sample();
    s.battery_pct = 100.0;
    step(&mut t, &mut now, 0.02, s);
    for _ in 0..400 {                  // 8 s: past the ~1 s EMA time constant 25x
        s.battery_pct = 36.0;
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Warn);

    // into the RTH band
    for _ in 0..300 {
        s.battery_pct = 30.0;
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);

    // into the land band
    for _ in 0..300 {
        s.battery_pct = 20.0;
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);

    // below the cut band
    for _ in 0..300 {
        s.battery_pct = 5.0;
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::CutMotors);
}

#[test]
fn a_single_current_spike_does_not_trigger_rth() {
    // The pack sags under a punch-out; the EMA must absorb it.
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.battery_pct = 70.0;
    step(&mut t, &mut now, 0.02, s);
    s.battery_pct = 18.0;              // one horrible sample
    step(&mut t, &mut now, 0.02, s);
    for _ in 0..10 {
        s.battery_pct = 70.0;
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);
}

// --------------------------------------------------------------------------- //
//  Link ladder
// --------------------------------------------------------------------------- //
#[test]
fn brief_link_dropout_is_only_advisory() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();

    for _ in 0..25 {
        s.link_age_ms = 900;           // 0.5 s of loss
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Warn);

    s.link_age_ms = 20;                // recovered
    for _ in 0..250 {                  // > the 2 s de-escalation hold
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);
}

#[test]
fn sustained_link_loss_returns_home_then_lands() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.link_age_ms = 900;

    for _ in 0..200 {                  // 4 s
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);

    for _ in 0..400 {                  // +8 s = 12 s total
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);
}

// --------------------------------------------------------------------------- //
//  Geofence
// --------------------------------------------------------------------------- //
#[test]
fn geofence_breach_escalates_after_the_grace_period() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.geofence_ok = false;

    // The first sample only starts the timer (dt is unknown on the first sample),
    // so breach time is zero after one step.
    step(&mut t, &mut now, 0.02, s);
    step(&mut t, &mut now, 0.02, s);
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Warn);

    for _ in 0..30 {                   // 0.6 s total, past the 0.3 s grace
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);
}

// --------------------------------------------------------------------------- //
//  Ceiling / altitude
// --------------------------------------------------------------------------- //
#[test]
fn altitude_above_the_ceiling_lands_in_place() {
    // Brief 3: 8 ft clearance, covered with a net. Touching it is a hard fail.
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.altitude_m = 2.35;               // above the 2.20 m anomaly threshold

    for _ in 0..120 {                  // 2.4 s
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);
}

#[test]
fn negative_altitude_while_armed_is_an_anomaly() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.altitude_m = -0.2;

    for _ in 0..120 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);
}

// --------------------------------------------------------------------------- //
//  Mission clock
// --------------------------------------------------------------------------- //
#[test]
fn mission_clock_returns_home_before_the_hard_limit() {
    // Rule 8 / Brief 4: 30 minutes. 235 of 240 s of margin means RTH at 1560 s.
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();

    s.mission_t_s = 1500.0;
    step(&mut t, &mut now, 0.02, s);
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);

    s.mission_t_s = 1570.0;
    step(&mut t, &mut now, 0.02, s);
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);

    s.mission_t_s = 1805.0;
    step(&mut t, &mut now, 0.02, s);
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);
}

#[test]
fn mission_clock_is_ignored_while_disarmed() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.armed = false;
    s.mission_t_s = 5000.0;
    for _ in 0..20 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);
}

// --------------------------------------------------------------------------- //
//  Hysteresis and priority
// --------------------------------------------------------------------------- //
#[test]
fn escalation_is_immediate_and_deescalation_is_not() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.battery_pct = 30.0;
    for _ in 0..200 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);

    // Battery recovers (the operator swapped packs mid-mission — contrived, but the
    // ladder must still behave): it must NOT immediately drop back to Continue.
    s.battery_pct = 90.0;
    for _ in 0..50 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::ReturnHome);

    // After the 2 s hold, it de-escalates.
    for _ in 0..200 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Continue);
}

#[test]
fn worst_rule_wins() {
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.battery_pct = 30.0;              // ReturnHome
    s.altitude_m = 2.35;               // LandNow
    for _ in 0..120 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::LandNow);
}

#[test]
fn localisation_quality_never_escalates_beyond_warn() {
    // Flying home on a bad pose is worse than hovering to re-localise.
    let cfg = Config::default();
    let mut t = Telemetry::default();
    let mut ladder = Ladder::new();
    let mut now = Instant::now();
    let mut s = base_sample();
    s.position_sigma_m = 5.0;
    for _ in 0..500 {
        step(&mut t, &mut now, 0.02, s);
    }
    assert_eq!(ladder.evaluate_at(&t, &cfg, now), Action::Warn);
}

// --------------------------------------------------------------------------- //
//  Config parsing
// --------------------------------------------------------------------------- //
#[test]
fn config_parses_key_value_and_ignores_comments() {
    let mut cfg = Config::default();
    cfg.apply_kv(
        "# safety thresholds\n\
         battery_rth_pct = 35.0\n\
         link_lost_rth_s = 2.5\n\
         link_warn_ms = 250\n\
         mission_max_s = 1700\n",
    );
    assert!((cfg.battery_rth_pct - 35.0).abs() < 1e-6);
    assert!((cfg.link_lost_rth_s - 2.5).abs() < 1e-6);
    assert_eq!(cfg.link_warn_ms, 250);
    assert!((cfg.mission_max_s - 1700.0).abs() < 1e-6);
}

#[test]
fn unknown_config_key_does_not_crash() {
    let mut cfg = Config::default();
    cfg.apply_kv("this_key_does_not_exist = 42\nbattery_rth_pct = 30.0\n");
    assert!((cfg.battery_rth_pct - 30.0).abs() < 1e-6);
}

#[test]
fn action_ordering_is_the_escalation_order() {
    assert!(Action::CutMotors > Action::LandNow);
    assert!(Action::LandNow > Action::ReturnHome);
    assert!(Action::ReturnHome > Action::Warn);
    assert!(Action::Warn > Action::Continue);
}

// --------------------------------------------------------------------------- //
//  Blackbox
// --------------------------------------------------------------------------- //
#[test]
fn blackbox_writes_valid_jsonl_and_survives_reopen() {
    let dir = std::env::temp_dir().join(format!("roxx_bb_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("blackbox.log");
    let _ = std::fs::remove_file(&path);

    {
        let mut bb = roxx_watchdog_rs::blackbox_log::Blackbox::open(&path).unwrap();
        let cfg = Config::default();
        bb.record(roxx_watchdog_rs::blackbox_log::Event::boot(&cfg));
        bb.record(roxx_watchdog_rs::blackbox_log::Event::note("test note"));
        bb.flush().unwrap();
    }
    {
        let mut bb = roxx_watchdog_rs::blackbox_log::Blackbox::open(&path).unwrap();
        bb.record(roxx_watchdog_rs::blackbox_log::Event::note("second run"));
        bb.flush().unwrap();
    }

    let text = std::fs::read_to_string(&path).unwrap();
    let lines: Vec<&str> = text.lines().collect();
    // append, never truncate
    assert_eq!(lines.len(), 3, "records from the first run must survive");
    for line in &lines {
        assert!(line.starts_with('{') && line.ends_with('}'), "not JSON: {line}");
        assert!(line.contains("\"type\":"));
    }
    assert!(lines[0].contains("\"type\":\"boot\""));
    assert!(lines[2].contains("second run"));

    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn blackbox_escapes_quotes_in_text() {
    let dir = std::env::temp_dir().join(format!("roxx_bbq_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let path = dir.join("bb.log");
    let _ = std::fs::remove_file(&path);
    let mut bb = roxx_watchdog_rs::blackbox_log::Blackbox::open(&path).unwrap();
    bb.record(roxx_watchdog_rs::blackbox_log::Event::note("he said \"go\"\nnext"));
    bb.flush().unwrap();
    let text = std::fs::read_to_string(&path).unwrap();
    assert_eq!(text.lines().count(), 1, "an embedded newline must be escaped");
    assert!(text.contains("\\\"go\\\""));
    let _ = std::fs::remove_dir_all(&dir);
}
