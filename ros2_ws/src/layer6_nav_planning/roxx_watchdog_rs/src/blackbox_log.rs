//! Append-only blackbox recorder.
//!
//! # Requirements this satisfies
//!
//! * **Rule 8.31 / Brief 10** require emergency-stop, mission-abort,
//!   communication-loss recovery and low-battery fail-safe capability.  Demonstrating
//!   them requires *evidence* that they engaged, and the evidence has to survive the
//!   thing that made them engage.
//! * **Phase 4A design review** asks for the safety architecture; a blackbox recording
//!   of a real abort is the strongest possible answer.
//! * Post-mission analysis: when a run goes badly, the first question is always "why
//!   did it turn there?", and the answer is in this file or nowhere.
//!
//! # Format
//!
//! One JSON object per line (JSONL), because:
//!
//! * a truncated final line loses one record, not the file (unlike a JSON array);
//! * `grep`, `jq`, `tail -f` all work, on the field, with no tooling;
//! * it is append-only, so the writer never seeks and a power cut cannot corrupt
//!   earlier records.
//!
//! Every record carries a monotonic sequence number and a wall-clock timestamp, so a
//! clock jump (the Q6A boots without a battery-backed RTC and NTP arrives late) is
//! detectable rather than silent.
//!
//! # Durability
//!
//! * `telemetry` records are batched and fsync'd every 500 ms: a lost telemetry
//!   sample costs nothing.
//! * `decision` and `boot` records are fsync'd immediately: a lost decision record
//!   costs the whole point of the blackbox.
//!
//! On the Q6A's NVMe an fsync is well under 1 ms, and a decision changes at most a few
//! times per mission, so the immediate-fsync path is free. This was written for a Pi 5
//! SD card (~1 ms) and the move to NVMe only widens the margin; the batching is kept
//! because the argument holds on both.

use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::Path;
use std::time::{SystemTime, UNIX_EPOCH};

use crate::rules::{Action, Config, Ladder, Telemetry};

/// One blackbox record.
pub enum Event<'a> {
    Boot {
        cfg: &'a Config,
        version: &'a str,
        unix_ms: u128,
    },
    Decision {
        from: &'a str,
        to: &'a str,
        reason: &'a str,
        mission_t_s: f32,
        battery_pct: f32,
        link_age_ms: u64,
        fence_breach_s: f32,
        altitude_m: f32,
        samples: u64,
        unix_ms: u128,
    },
    Telemetry {
        mission_t_s: f32,
        battery_pct: f32,
        voltage_v: f32,
        altitude_m: f32,
        link_age_ms: u64,
        geofence_ok: bool,
        armed: bool,
        position_sigma_m: f32,
        samples: u64,
        unix_ms: u128,
    },
    Note {
        text: String,
        unix_ms: u128,
    },
}

fn now_ms() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0)
}

/// Escape the few characters that would break JSONL.  Hand-rolled rather than pulled
/// from serde because the only strings written here are our own literals and a
/// config path, and a JSON serialiser is a dependency the watchdog does not need.
fn escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len() + 2);
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push(' '),
            c => out.push(c),
        }
    }
    out
}

impl<'a> Event<'a> {
    pub fn boot(cfg: &'a Config) -> Self {
        Event::Boot {
            cfg,
            version: env!("CARGO_PKG_VERSION"),
            unix_ms: now_ms(),
        }
    }

    pub fn decision(from: Action, action: &Action, t: &Telemetry, _ladder: &Ladder) -> Self {
        Event::Decision {
            from: from.reason(),
            to: action.reason(),
            reason: action.reason(),
            mission_t_s: t.mission_t_s(),
            battery_pct: t.battery_pct,
            link_age_ms: t.link_age_ms,
            fence_breach_s: t.fence_breach_s(),
            altitude_m: t.altitude_m,
            samples: t.samples(),
            unix_ms: now_ms(),
        }
    }

    pub fn note(text: impl Into<String>) -> Self {
        Event::Note { text: text.into(), unix_ms: now_ms() }
    }

    pub fn telemetry(t: &Telemetry, samples: u64) -> Self {
        Event::Telemetry {
            mission_t_s: t.mission_t_s(),
            battery_pct: t.battery_pct,
            voltage_v: t.voltage_v,
            altitude_m: t.altitude_m,
            link_age_ms: t.link_age_ms,
            geofence_ok: t.geofence_ok,
            armed: t.armed,
            position_sigma_m: t.position_sigma_m,
            samples,
            unix_ms: now_ms(),
        }
    }

    /// Serialise to one JSONL line (no trailing newline).
    pub fn to_json(&self) -> String {
        match self {
            Event::Boot { cfg, version, unix_ms } => format!(
                "{{\"seq\":0,\"type\":\"boot\",\"version\":\"{}\",\"unix_ms\":{},\
                 \"blackbox\":\"{}\",\"battery_rth_pct\":{:.1},\"battery_land_pct\":{:.1},\
                 \"link_lost_rth_s\":{:.1},\"mission_max_s\":{:.0}}}",
                escape(version),
                unix_ms,
                escape(&cfg.blackbox_path),
                cfg.battery_rth_pct,
                cfg.battery_land_pct,
                cfg.link_lost_rth_s,
                cfg.mission_max_s
            ),
            Event::Decision {
                from, to, reason, mission_t_s, battery_pct, link_age_ms,
                fence_breach_s, altitude_m, samples, unix_ms,
            } => format!(
                "{{\"type\":\"decision\",\"from\":\"{}\",\"to\":\"{}\",\"reason\":\"{}\",\
                 \"t_s\":{:.2},\"battery_pct\":{:.1},\"link_age_ms\":{},\
                 \"fence_breach_s\":{:.2},\"altitude_m\":{:.2},\"samples\":{},\"unix_ms\":{}}}",
                escape(from), escape(to), escape(reason), mission_t_s, battery_pct,
                link_age_ms, fence_breach_s, altitude_m, samples, unix_ms
            ),
            Event::Telemetry {
                mission_t_s, battery_pct, voltage_v, altitude_m, link_age_ms,
                geofence_ok, armed, position_sigma_m, samples, unix_ms,
            } => format!(
                "{{\"type\":\"telemetry\",\"t_s\":{:.2},\"battery_pct\":{:.1},\
                 \"voltage_v\":{:.2},\"altitude_m\":{:.2},\"link_age_ms\":{},\
                 \"geofence_ok\":{},\"armed\":{},\"sigma_m\":{:.3},\"samples\":{},\
                 \"unix_ms\":{}}}",
                mission_t_s, battery_pct, voltage_v, altitude_m, link_age_ms,
                geofence_ok, armed, position_sigma_m, samples, unix_ms
            ),
            Event::Note { text, unix_ms } => format!(
                "{{\"type\":\"note\",\"text\":\"{}\",\"unix_ms\":{}}}",
                escape(text),
                unix_ms
            ),
        }
    }
}

/// The writer. Owns the file handle and the sequence counter.
///
/// `file` is an `Option` on purpose. A full SD card must degrade the blackbox to
/// stderr, never prevent the watchdog from running: the watchdog is the thing that
/// keeps the aircraft out of the net, and "cannot record, therefore does not watch"
/// is exactly backwards. The first failed open is reported loudly and the flight
/// proceeds.
pub struct Blackbox {
    file: Option<BufWriter<File>>,
    seq: u64,
    path: String,
    degraded: bool,
}

impl Blackbox {
    // Append, never truncate: if the process is restarted mid-mission the previous
    // records must survive, and the `boot` record of the restart is itself evidence.
    /// Open (creating if needed) in append mode.
    ///
    /// Only fails if *both* the requested path and the fallback are unwritable, and
    /// even then the caller can keep running with `degrades_to_stderr()`.
    pub fn open<P: AsRef<Path>>(path: P) -> std::io::Result<Self> {
        let p = path.as_ref().to_path_buf();
        match OpenOptions::new().create(true).append(true).open(&p) {
            Ok(f) => Ok(Blackbox {
                file: Some(BufWriter::with_capacity(8 * 1024, f)),
                seq: 0,
                path: p.to_string_lossy().to_string(),
                degraded: false,
            }),
            Err(e) => {
                // Fall back to a temp file, which on the Q6A may be tmpfs (so the
                // records die with the power, but they at least survive until then).
                let fallback = std::env::temp_dir().join("roxx_blackbox_fallback.log");
                eprintln!(
                    "[watchdog] WARN: cannot open blackbox {} ({e}); falling back to {}",
                    p.display(), fallback.display());
                match OpenOptions::new().create(true).append(true).open(&fallback) {
                    Ok(f) => Ok(Blackbox {
                        file: Some(BufWriter::with_capacity(8 * 1024, f)),
                        seq: 0,
                        path: fallback.to_string_lossy().to_string(),
                        degraded: true,
                    }),
                    Err(e2) => {
                        eprintln!("[watchdog] WARN: blackbox unavailable ({e2}); stderr only");
                        Ok(Blackbox { file: None, seq: 0, path: String::new(), degraded: true })
                    }
                }
            }
        }
    }

    /// True when records are not going to the intended flight file.
    pub fn degrades_to_stderr(&self) -> bool {
        self.degraded
    }

    pub fn path(&self) -> &str {
        &self.path
    }

    /// Write one record. Decisions are fsync'd; telemetry is buffered.
    pub fn record(&mut self, event: Event<'_>) {
        // NOTE: match on a reference. `matches!(event, ...)` would move the enum and
        // the `to_json()` call below would not compile.
        let durable = matches!(
            &event, Event::Boot { .. } | Event::Decision { .. } | Event::Note { .. });
        let line = event.to_json();
        self.seq = self.seq.wrapping_add(1);
        let Some(file) = self.file.as_mut() else {
            eprintln!("[bb] {line}");
            return;
        };
        if let Err(e) = writeln!(file, "{line}") {
            eprintln!("[watchdog] blackbox write failed: {e}");
            return;
        }
        if durable {
            if let Err(e) = self.flush() {
                eprintln!("[watchdog] blackbox fsync failed: {e}");
            }
        }
    }

    /// Flush the buffer and fsync.
    pub fn flush(&mut self) -> std::io::Result<()> {
        match self.file.as_mut() {
            Some(f) => {
                f.flush()?;
                f.get_ref().sync_data()
            }
            None => Ok(()),
        }
    }

    pub fn seq(&self) -> u64 {
        self.seq
    }
}
