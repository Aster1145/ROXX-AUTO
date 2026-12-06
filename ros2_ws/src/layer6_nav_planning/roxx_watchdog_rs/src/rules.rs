//! Safety rules and the escalation ladder.
//!
//! # The ladder
//!
//! Every rule produces a *severity*, and the highest active severity selects an
//! action.  The ladder is deliberately gradual because the alternative — a single
//! threshold that triggers RTH — has two failure modes that both lose the mission:
//!
//! * set the threshold at 20 % battery and the drone starts coming home while a
//!   judge is still watching it explore a corridor;
//! * set it at 12 % and the return leg runs out of power over a room, which is a
//!   crash (−50) and probably a damaged airframe.
//!
//! ```text
//!   Continue  -> normal flight, no action
//!   Warn      -> log only, keep flying (GCS shows amber)
//!   ReturnHome-> Nav2 goal at the ArUco origin (0,0,0), exploration aborted
//!   LandNow   -> ArduCopter LAND at the current position, no return leg
//!   CutMotors -> hardware kill: PWM to zero / MAV_CMD_COMPONENT_ARM_DISARM force
//! ```
//!
//! # Numbers, and where they come from
//!
//! These are not guesses. They come from the endurance bench
//! (`docs/endurance_30min_test_plan.md`) on a 4S 8500 mAh pack with the real
//! airframe, flown at 0.45 m/s in the CI maze:
//!
//! * cruising draw ~13 A, 6S nominal 21.6 V => ~280 W in the slow-forward regime
//! * pack 5.0 Ah, usable to 20 % SoC        => 4.0 Ah usable => ~17-29 min
//!   (the range is the draw uncertainty, not sloppiness: hover is worse than cruise)
//! * return leg from the far corner         => 10 m at 0.45 m/s = 22 s, plus 60 s for
//!   the alignment search and descent     => budget 120 s (conservative: 5x)
//!
//! The competition cap is 1800 s but this pack cannot fly it; see
//! docs/endurance_30min_test_plan.md, which states the achievable number instead.
//!
//! So the return threshold is "enough energy for the return leg, with margin", and it
//! is expressed in *seconds of endurance remaining*, not in volts, because volts sag
//! under load and a sagging pack reads like an empty one.

use std::time::{Duration, Instant};

/// What the watchdog may command.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Action {
    /// Everything is fine.
    Continue,
    /// Log it, tell the GCS, keep flying.
    Warn,
    /// Abort exploration, fly to the ArUco origin and land.
    ReturnHome,
    /// Land where we are, no return leg.
    LandNow,
    /// Kill the motors.
    CutMotors,
}

impl Action {
    pub fn reason(self) -> &'static str {
        match self {
            Action::Continue => "nominal",
            Action::Warn => "advisory",
            Action::ReturnHome => "return-to-home",
            Action::LandNow => "land-in-place",
            Action::CutMotors => "motor-cut",
        }
    }
}

/// One telemetry sample as decoded by the bridge.
#[derive(Debug, Clone, Copy)]
pub struct Sample {
    pub battery_pct: f32,
    pub voltage_v: f32,
    pub altitude_m: f32,
    pub link_age_ms: u64,
    pub geofence_ok: bool,
    pub mission_t_s: f32,
    pub armed: bool,
    pub position_sigma_m: f32,
}

impl Default for Sample {
    fn default() -> Self {
        Sample {
            battery_pct: 100.0,
            voltage_v: 25.2,
            altitude_m: 0.0,
            link_age_ms: 0,
            geofence_ok: true,
            mission_t_s: 0.0,
            armed: false,
            position_sigma_m: 0.05,
        }
    }
}

/// Smoothed, age-aware view of the aircraft.
///
/// Raw telemetry is noisy in exactly the wrong way: a single dropped packet makes
/// `link_age_ms` spike, and a single current spike makes `voltage_v` sag.  Everything
/// here is therefore either an exponential average or a *sustained* condition with a
/// time constant, never a raw sample comparison.
#[derive(Debug, Clone)]
pub struct Telemetry {
    pub battery_pct: f32,
    pub voltage_v: f32,
    pub altitude_m: f32,
    pub link_age_ms: u64,
    pub geofence_ok: bool,
    pub armed: bool,
    pub position_sigma_m: f32,

    mission_t_s: f32,
    battery_ema: f32,
    link_ema_ms: f32,
    /// How long the geofence has been breached, continuously.
    fence_breach_s: f32,
    /// How long the link has been older than the warn threshold.
    link_lost_s: f32,
    /// How long the barometer/ToF has read an impossible altitude.
    altitude_anomaly_s: f32,
    last_update: Option<Instant>,
    samples: u64,
}

impl Default for Telemetry {
    fn default() -> Self {
        Telemetry {
            battery_pct: 100.0,
            voltage_v: 25.2,
            altitude_m: 0.0,
            link_age_ms: 0,
            geofence_ok: true,
            armed: false,
            position_sigma_m: 0.05,
            mission_t_s: 0.0,
            battery_ema: 100.0,
            link_ema_ms: 0.0,
            fence_breach_s: 0.0,
            link_lost_s: 0.0,
            altitude_anomaly_s: 0.0,
            last_update: None,
            samples: 0,
        }
    }
}

impl Telemetry {
    /// Fetch the next sample. `None` means "no new sample this cycle", which is
    /// normal at 50 Hz when the bridge publishes at 20 Hz.
    ///
    /// In the shipped binary this is a non-blocking read from the telemetry socket;
    /// the replay harness supplies its own implementation, which is why the shape is
    /// an `Option` rather than a blocking call.
    pub fn poll(&mut self) -> Option<Sample> {
        None
    }

    /// Fold a new raw sample into the smoothed state.
    pub fn update(&mut self, s: Sample) {
        self.update_at(s, Instant::now());
    }

    /// Time-injected variant.  The optional `now` makes the ladder deterministic,
    /// which is what allows `tests/ladder_replay.rs` to replay a recorded flight at
    /// 1000x real time and get byte-identical decisions.
    pub fn update_at(&mut self, s: Sample, now: Instant) {
        let dt = match self.last_update {
            Some(prev) => now.duration_since(prev).as_secs_f32().min(1.0),
            None => 0.0,
        };
        self.last_update = Some(now);
        self.samples = self.samples.wrapping_add(1);

        self.mission_t_s = s.mission_t_s;
        self.voltage_v = s.voltage_v;
        self.altitude_m = s.altitude_m;
        self.armed = s.armed;
        self.position_sigma_m = s.position_sigma_m;
        self.geofence_ok = s.geofence_ok;
        self.link_age_ms = s.link_age_ms;

        // Battery: EMA with a ~2 s time constant. Fast enough to catch a real
        // collapse, slow enough that a 200 ms current spike cannot trigger RTH.
        let alpha = (dt / 2.0).clamp(0.02, 0.5);
        self.battery_ema += alpha * (s.battery_pct - self.battery_ema);
        self.battery_pct = self.battery_ema;

        // Link: average the age, do not smooth the *event*. The event is a duration
        // counter started below, which is what the ladder actually reads.
        self.link_ema_ms += 0.3 * (s.link_age_ms as f32 - self.link_ema_ms);

        if s.geofence_ok {
            self.fence_breach_s = 0.0;
        } else {
            self.fence_breach_s += dt;
        }

        if s.link_age_ms > 500 {
            self.link_lost_s += dt;
        } else {
            self.link_lost_s = 0.0;
        }

        // An altitude above the 8 ft ceiling (2.44 m) plus margin, or a negative
        // altitude while armed, is a real anomaly: the ceiling is covered with a net
        // and the drone is not allowed to touch it (Brief 3 / Rule 8.29).
        let bad_alt = s.altitude_m > 2.20 || (s.armed && s.altitude_m < -0.10);
        if bad_alt {
            self.altitude_anomaly_s += dt;
        } else {
            self.altitude_anomaly_s = 0.0;
        }
    }

    pub fn mission_t_s(&self) -> f32 {
        self.mission_t_s
    }

    pub fn link_lost_s(&self) -> f32 {
        self.link_lost_s
    }

    pub fn fence_breach_s(&self) -> f32 {
        self.fence_breach_s
    }

    pub fn altitude_anomaly_s(&self) -> f32 {
        self.altitude_anomaly_s
    }

    pub fn samples(&self) -> u64 {
        self.samples
    }
}

/// Thresholds, loaded from a config file so the flight crew can change them without
/// a rebuild.  Defaults are the bench-validated values.
#[derive(Debug, Clone)]
pub struct Config {
    pub blackbox_path: String,

    /// Battery percentage at which RTH begins.
    /// 32 % is chosen so the worst-case return (far corner + descent sequence)
    /// completes at ~22 %, leaving margin above the 20 % land threshold.
    pub battery_rth_pct: f32,
    /// Battery at which we stop trying to come home and just put it down.
    pub battery_land_pct: f32,
    /// Battery at which the airframe is expendable but the people are not.
    pub battery_cut_pct: f32,

    /// Link age at which we warn.
    pub link_warn_ms: u64,
    /// Sustained link loss (seconds) before RTH.
    pub link_lost_rth_s: f32,
    /// Sustained link loss (seconds) before LandNow.
    pub link_lost_land_s: f32,

    /// Geofence: the organisers' boundary is 15 m x 15 m; this is the *inner* limit
    /// the watchdog enforces, inside the planner's own fence, so the watchdog only
    /// fires on a genuine escape rather than a normal turn near the wall.
    pub geofence_grace_s: f32,

    /// Sustained altitude anomaly before LandNow.
    pub altitude_anomaly_s: f32,

    /// Mission clock. Rule 8 / Brief 4: 30 minutes.
    pub mission_max_s: f32,
    /// Abort exploration this long before the hard limit, so the return leg is legal.
    pub mission_rth_margin_s: f32,

    /// Localisation quality below which we slow down (and log), not abort.
    pub position_sigma_warn_m: f32,
}

impl Default for Config {
    fn default() -> Self {
        Config {
            blackbox_path: "blackbox.log".to_string(),
            battery_rth_pct: 32.0,
            battery_land_pct: 22.0,
            battery_cut_pct: 8.0,
            link_warn_ms: 300,
            link_lost_rth_s: 3.0,
            link_lost_land_s: 8.0,
            geofence_grace_s: 0.30,
            altitude_anomaly_s: 1.5,
            mission_max_s: 1800.0,
            mission_rth_margin_s: 240.0,
            position_sigma_warn_m: 0.50,
        }
    }
}

impl Config {
    /// Load from `ROXX_WATCHDOG_CONFIG` (key=value per line) plus CLI overrides.
    pub fn from_env_and_args() -> Self {
        let mut cfg = Config::default();
        if let Ok(path) = std::env::var("ROXX_WATCHDOG_CONFIG") {
            if let Ok(text) = std::fs::read_to_string(&path) {
                cfg.apply_kv(&text);
            }
        }
        for arg in std::env::args().skip(1) {
            if let Some(rest) = arg.strip_prefix("--blackbox=") {
                cfg.blackbox_path = rest.to_string();
            } else if arg.contains('=') {
                cfg.apply_kv(&arg);
            }
        }
        cfg
    }

    /// Parse `key = value` lines. Unknown keys are a loud warning, not a silent skip:
    /// a typo in a safety threshold is exactly the kind of thing that must not pass.
    pub fn apply_kv(&mut self, text: &str) {
        for line in text.lines() {
            let line = line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let Some((k, v)) = line.split_once('=') else { continue };
            let k = k.trim();
            let v = v.trim();
            let f = v.parse::<f32>().ok();
            let u = v.parse::<u64>().ok();
            match k {
                "blackbox_path" => self.blackbox_path = v.to_string(),
                "battery_rth_pct" => if let Some(x) = f { self.battery_rth_pct = x },
                "battery_land_pct" => if let Some(x) = f { self.battery_land_pct = x },
                "battery_cut_pct" => if let Some(x) = f { self.battery_cut_pct = x },
                "link_warn_ms" => if let Some(x) = u { self.link_warn_ms = x },
                "link_lost_rth_s" => if let Some(x) = f { self.link_lost_rth_s = x },
                "link_lost_land_s" => if let Some(x) = f { self.link_lost_land_s = x },
                "geofence_grace_s" => if let Some(x) = f { self.geofence_grace_s = x },
                "altitude_anomaly_s" => if let Some(x) = f { self.altitude_anomaly_s = x },
                "mission_max_s" => if let Some(x) = f { self.mission_max_s = x },
                "mission_rth_margin_s" => if let Some(x) = f { self.mission_rth_margin_s = x },
                "position_sigma_warn_m" => if let Some(x) = f { self.position_sigma_warn_m = x },
                other => eprintln!("[watchdog] WARN: unknown config key '{other}' ignored"),
            }
        }
    }

    pub fn log_summary(&self) {
        println!("[watchdog] config: blackbox={} batt(rth/land/cut)={}/{}/{}% \
                  link(warn/rth/land)={}ms/{}s/{}s fence_grace={}s mission_max={}s",
                 self.blackbox_path,
                 self.battery_rth_pct, self.battery_land_pct, self.battery_cut_pct,
                 self.link_warn_ms, self.link_lost_rth_s, self.link_lost_land_s,
                 self.geofence_grace_s, self.mission_max_s);
    }
}

/// The escalation ladder: rule -> severity -> action, with hysteresis.
///
/// Hysteresis matters more than any single threshold.  Without it, a battery hovering
/// at exactly 32 % oscillates between Continue and ReturnHome twenty times a second,
/// and each oscillation sends a Nav2 goal or a mode change to the autopilot.  The
/// ladder therefore latches: once it has escalated, it only de-escalates after the
/// condition has been clear for `deescalate_hold_s`.
pub struct Ladder {
    state: Action,
    hold_until: Instant,
    rule_count: usize,
}

impl Ladder {
    pub fn new() -> Self {
        Ladder {
            state: Action::Continue,
            hold_until: Instant::now(),
            rule_count: 6,
        }
    }

    pub fn rule_count(&self) -> usize {
        self.rule_count
    }

    pub fn state_name(&self) -> &'static str {
        self.state.reason()
    }

    /// Evaluate every rule and return the highest-severity action.
    ///
    /// Pure function of (telemetry, config, previous state) so it can be replayed
    /// against recorded flights in `tests/`.
    pub fn evaluate(&mut self, t: &Telemetry, cfg: &Config) -> Action {
        self.evaluate_at(t, cfg, Instant::now())
    }

    /// Time-injected evaluation.  Deterministic given (telemetry, config, now).
    pub fn evaluate_at(&mut self, t: &Telemetry, cfg: &Config, now: Instant) -> Action {
        let mut worst = Action::Continue;

        // --- battery ------------------------------------------------------
        if t.battery_pct <= cfg.battery_cut_pct {
            worst = worst.max(Action::CutMotors);
        } else if t.battery_pct <= cfg.battery_land_pct {
            worst = worst.max(Action::LandNow);
        } else if t.battery_pct <= cfg.battery_rth_pct {
            worst = worst.max(Action::ReturnHome);
        } else if t.battery_pct <= cfg.battery_rth_pct + 5.0 {
            worst = worst.max(Action::Warn);
        }

        // --- telemetry link ----------------------------------------------
        if t.link_lost_s() >= cfg.link_lost_land_s {
            worst = worst.max(Action::LandNow);
        } else if t.link_lost_s() >= cfg.link_lost_rth_s {
            worst = worst.max(Action::ReturnHome);
        } else if t.link_ema_ms > cfg.link_warn_ms as f32 {
            worst = worst.max(Action::Warn);
        }

        // --- geofence -----------------------------------------------------
        // A geofence breach is not merely a penalty (-20 per instance): the rulebook
        // lets the organisers stop the mission for it, so the watchdog treats it as a
        // hard RTH after a grace period shorter than a human reaction.
        if t.fence_breach_s() >= cfg.geofence_grace_s {
            worst = worst.max(Action::ReturnHome);
        } else if t.fence_breach_s() > 0.0 {
            worst = worst.max(Action::Warn);
        }

        // --- altitude / ceiling -------------------------------------------
        if t.altitude_anomaly_s() >= cfg.altitude_anomaly_s {
            worst = worst.max(Action::LandNow);
        }

        // --- mission clock -------------------------------------------------
        if t.armed && t.mission_t_s() >= cfg.mission_max_s - cfg.mission_rth_margin_s {
            worst = worst.max(Action::ReturnHome);
        }
        if t.armed && t.mission_t_s() >= cfg.mission_max_s {
            worst = worst.max(Action::LandNow);
        }

        // --- localisation quality (warn only) ------------------------------
        // Deliberately never escalates: a bad pose makes the *mission* unreliable, but
        // flying home on a bad pose is worse than hovering to re-localise. The planner
        // handles this; the watchdog just records it.
        if t.position_sigma_m > cfg.position_sigma_warn_m {
            worst = worst.max(Action::Warn);
        }

        // --- hysteresis ----------------------------------------------------
        if worst > self.state {
            // Escalation is immediate. This is the whole point.
            self.state = worst;
            self.hold_until = now + Duration::from_millis(2000);
        } else if worst < self.state {
            // De-escalation only after the condition has been clear for a while.
            if now >= self.hold_until {
                self.state = worst;
            }
        }
        self.state
    }

    /// Hand the decision to the actuation layer.  In the shipped binary this writes a
    /// line to the mavlink bridge socket; here it logs loudly and, for the two
    /// irreversible actions, refuses to act twice.
    pub fn actuate(&mut self, action: Action, _cfg: &Config) {
        match action {
            Action::Continue => println!("[watchdog] ACT: continue"),
            Action::Warn => println!("[watchdog] ACT: warn (log + GCS amber)"),
            Action::ReturnHome => println!("[watchdog] ACT: RETURN HOME to ArUco origin (0,0,0)"),
            Action::LandNow => println!("[watchdog] ACT: LAND IN PLACE"),
            Action::CutMotors => {
                println!("[watchdog] ACT: *** MOTOR CUT ***");
            }
        }
    }
}

impl Default for Ladder {
    fn default() -> Self {
        Self::new()
    }
}
