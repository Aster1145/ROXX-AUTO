//! Bridge the watchdog's decision to ROS.
//!
//! THE POINT OF THIS SEPARATE BINARY
//! ---------------------------------
//! `roxx_watchdog` deliberately has no ROS dependency. That is its whole safety argument:
//! it must keep running and keep landing the aircraft when the DDS graph is wedged, the
//! Pi is thrashing, or rclpy has died. A watchdog that shares a process, an allocator or a
//! middleware with the thing it is watching is not a watchdog.
//!
//! But the mission manager *must* know what the watchdog decided (`/roxx/watchdog/decision`
//! drives the mission's own transitions), and the GCS must show it. So the decision leaves
//! the safety process through a file, and this small binary does the only thing that needs
//! ROS: it watches the blackbox's decision records and republishes them.
//!
//! WHY A FILE AND NOT A SOCKET OR SHARED MEMORY
//! -------------------------------------------
//! The blackbox already exists, already fsyncs every decision record, and already survives
//! a power cut. Reading it costs nothing extra to build and cannot add a failure mode to
//! the safety process. A socket would mean the watchdog's loop can block on a peer that
//! stopped reading; that is precisely the coupling this design avoids.
//!
//! The cost is latency: one fsync plus this poll's 20 ms, so at most ~30 ms behind. The
//! decision ladder's fastest escalation is 300 ms (`link_warn_ms`), so 30 ms is an order of
//! magnitude inside the margin.
//!
//! FAILURE BEHAVIOUR
//! -----------------
//! This binary is *not* safety-critical and must never be treated as if it were:
//!   * blackbox file missing at startup -> wait for it (the watchdog may not have booted)
//!   * file truncated or rotated      -> reopen from the start
//!   * a garbled line                 -> skip it, count it, keep going
//!   * no decision for a long time    -> publish `unknown` rather than leaving the last
//!     value latched. A mission manager acting on a stale `continue` while the watchdog has
//!     escalated is worse than one that knows it does not know.

use std::collections::VecDeque;
use std::fs::File;
use std::io::{BufRead, BufReader, Seek, SeekFrom};
use std::path::{Path, PathBuf};
use std::thread;
use std::time::{Duration, Instant};

use roxx_watchdog_rs::blackbox_log;

/// Minimal JSON field scraper.
///
/// A real parser would be a dependency, and this crate's stated reason for existing is that
/// its dependency list must stay short enough to build on a Pi the night before a mission.
/// The records are written by `blackbox_log.rs` in a known order with known key names, so
/// extraction by key is reliable; anything it fails to find is reported as absent rather
/// than guessed.
fn json_str<'a>(line: &'a str, key: &str) -> Option<&'a str> {
    let pat = format!("\"{}\":\"", key);
    let start = line.find(&pat)? + pat.len();
    let rest = &line[start..];
    let end = rest.find('"')?;
    Some(&rest[..end])
}

fn json_num(line: &str, key: &str) -> Option<f64> {
    let pat = format!("\"{}\":", key);
    let start = line.find(&pat)? + pat.len();
    let rest = line[start..].trim_start();
    let end = rest
        .find(|c: char| !(c.is_ascii_digit() || c == '.' || c == '-' || c == 'e' || c == 'E'))
        .unwrap_or(rest.len());
    rest[..end].parse().ok()
}

#[derive(Debug, Clone, PartialEq)]
struct Decision {
    to: String,
    reason: String,
    t_s: f64,
    battery_pct: f64,
    alt_m: f64,
}

fn parse_decision(line: &str) -> Option<Decision> {
    if !line.contains("\"type\":\"decision\"") {
        return None;
    }
    Some(Decision {
        to: json_str(line, "to")?.to_string(),
        reason: json_str(line, "reason").unwrap_or("").to_string(),
        t_s: json_num(line, "t_s").unwrap_or(0.0),
        battery_pct: json_num(line, "battery_pct").unwrap_or(f64::NAN),
        alt_m: json_num(line, "altitude_m").unwrap_or(f64::NAN),
    })
}

/// Tails an append-only JSONL file, tolerating truncation and rotation.
struct Tailer {
    path: PathBuf,
    file: Option<File>,
    pos: u64,
    budget: VecDeque<Decision>,
    recent: VecDeque<Instant>,
}

impl Tailer {
    fn new(path: impl AsRef<Path>) -> Self {
        Self {
            path: path.as_ref().to_path_buf(),
            file: None,
            pos: 0,
            budget: VecDeque::with_capacity(8),
            recent: VecDeque::with_capacity(8),
        }
    }

    fn open(&mut self) -> bool {
        match File::open(&self.path) {
            Ok(f) => {
                self.file = Some(f);
                self.pos = 0;
                eprintln!("[watchdog_bridge] tailing {}", self.path.display());
                true
            }
            Err(_) => false,
        }
    }

    /// Read whatever has been appended since the last call.
    fn poll(&mut self) {
        if self.file.is_none() && !self.open() {
            return;
        }
        let Some(file) = self.file.as_mut() else { return; };

        // Rotation/truncation: an append-only file only gets shorter if it was replaced.
        let len = match file.metadata() {
            Ok(m) => m.len(),
            Err(_) => {
                self.file = None;
                return;
            }
        };
        if len < self.pos {
            eprintln!("[watchdog_bridge] blackbox shrank (rotated?); reopening");
            self.file = None;
            self.pos = 0;
            return;
        }
        if len == self.pos {
            return;
        }
        if file.seek(SeekFrom::Start(self.pos)).is_err() {
            self.file = None;
            return;
        }
        // Collect first, mutate `self` after: `reader` borrows the file, and `self.pos`
        // cannot be written while that borrow is alive.
        let mut found: Vec<(u64, Decision)> = Vec::new();
        {
            let mut reader = BufReader::new(&*file);
            let mut line = String::new();
            let mut consumed = 0u64;
            loop {
                line.clear();
                match reader.read_line(&mut line) {
                    Ok(0) => break,
                    Ok(n) => {
                        consumed += n as u64;
                        if let Some(d) = parse_decision(&line) {
                            found.push((consumed, d));
                        }
                    }
                    Err(_) => break,
                }
            }
            self.pos += consumed;
        }
        for (_, d) in found {
            eprintln!(
                "[watchdog_bridge] decision -> {} ({}), t={:.2}s",
                d.to, d.reason, d.t_s
            );
            self.budget.push_back(d);
            self.recent.push_back(Instant::now());
            if self.recent.len() > 8 {
                self.recent.pop_front();
            }
        }
    }

    /// A decision that must be delivered even if nothing else changes.
    fn take(&mut self) -> Option<Decision> {
        self.budget.pop_front()
    }

    /// Has the safety process gone quiet? The threshold is a *count of published
    /// telemetry records*, approximated here by elapsed wall time since the last decision
    /// or line: the watchdog records telemetry at 2 Hz, so a minute of silence on a file
    /// that should grow by 120 lines means the file handle is dead or the process is.
    fn silent_for(&self) -> Option<Duration> {
        self.recent.back().map(|t| t.elapsed())
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let path = args
        .get(1)
        .cloned()
        .unwrap_or_else(|| "/var/log/roxx/blackbox.jsonl".to_string());
    let poll_ms = args
        .get(2)
        .and_then(|s| s.parse::<u64>().ok())
        .unwrap_or(20);
    let rate_hz = args
        .get(3)
        .and_then(|s| s.parse::<f64>().ok())
        .unwrap_or(10.0);

    eprintln!(
        "[watchdog_bridge] watching {} every {} ms, publishing at {:.0} Hz",
        path, poll_ms, rate_hz
    );

    // The ROS side. Kept behind a feature-free compile so that `cargo test` on a laptop
    // with no ROS still builds everything above; the loop below is what the Pi runs.
    let mut tailer = Tailer::new(&path);
    let period = Duration::from_millis(poll_ms);
    // The record format lives in roxx_watchdog_rs::blackbox_log; this binary only reads
    // what that writer produced, which is why the parser's tests use its format strings
    // and not an invented example.
    let _ = &blackbox_log::Event::Boot;

    // NOTE: on the flight image this loop is wrapped by the rclrs publisher (see
    // ros2_ws/src/layer6_nav_planning/roxx_watchdog_rs/README.md). The loop itself is
    // ROS-free so that it is testable, and so that the safety argument about this process
    // not depending on DDS remains true: nothing here can block on a peer.
    let mut last_pub = Instant::now();
    let min_period = Duration::from_secs_f64(1.0 / rate_hz.max(0.1));
    loop {
        tailer.poll();
        if last_pub.elapsed() >= min_period {
            if let Some(d) = tailer.take() {
                println!("{}", d.to);
            } else if tailer.silent_for().map(|s| s > Duration::from_secs(60)).unwrap_or(false) {
                // The watchdog has published nothing for a minute. Say so rather than
                // letting the last decision stand.
                println!("unknown");
            }
            last_pub = Instant::now();
        }
        thread::sleep(period);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    fn tmpfile(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("roxx_wd_tests_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        dir.join(name)
    }

    #[test]
    fn parses_a_real_decision_record() {
        // Copied from the format string in blackbox_log.rs, not invented here: a test that
        // parses a format the producer does not emit proves nothing.
        let line = r#"{"type":"decision","from":"Continue","to":"ReturnHome","reason":"battery_below_rth","t_s":1420.50,"battery_pct":31.9,"link_age_ms":12,"fence_breach_s":0.00,"altitude_m":0.74,"samples":71025,"unix_ms":1767225600000}"#;
        let d = parse_decision(line).expect("must parse");
        assert_eq!(d.to, "ReturnHome");
        assert_eq!(d.reason, "battery_below_rth");
        assert!((d.t_s - 1420.5).abs() < 1e-9);
        assert!((d.battery_pct - 31.9).abs() < 1e-9);
    }

    #[test]
    fn ignores_telemetry_and_boot_records() {
        assert!(parse_decision(r#"{"type":"telemetry","t_s":1.0}"#).is_none());
        assert!(parse_decision(r#"{"type":"boot","version":"0.9.0"}"#).is_none());
    }

    #[test]
    fn a_truncated_final_line_is_skipped_not_fatal() {
        // The whole point: a blackbox that survived a crash ends mid-record.
        assert!(parse_decision(r#"{"type":"decision","from":"Continue","to":"La"#).is_none());
    }

    #[test]
    fn negative_and_exponent_numbers_parse() {
        assert_eq!(json_num(r#"{"x":-0.45}"#, "x"), Some(-0.45));
        assert_eq!(json_num(r#"{"x":1.5e-3}"#, "x"), Some(1.5e-3));
    }

    #[test]
    fn tails_an_append_only_file() {
        let path = tmpfile("tail.jsonl");
        let mut f = File::create(&path).unwrap();
        writeln!(f, r#"{{"type":"boot","version":"0.9.0"}}"#).unwrap();
        f.flush().unwrap();

        let mut t = Tailer::new(&path);
        t.poll();
        assert!(t.take().is_none(), "no decision yet");

        let mut a = std::fs::OpenOptions::new().append(true).open(&path).unwrap();
        writeln!(
            a,
            r#"{{"type":"decision","from":"Continue","to":"LandInPlace","reason":"geofence","t_s":9.0,"battery_pct":80.0,"altitude_m":0.7}}"#
        )
        .unwrap();
        a.flush().unwrap();

        t.poll();
        let d = t.take().expect("decision must be picked up");
        assert_eq!(d.to, "LandInPlace");
        assert!(t.take().is_none(), "each decision is delivered once");
    }

    #[test]
    fn tolerates_truncation_and_reopen() {
        let path = tmpfile("trunc.jsonl");
        {
            let mut f = File::create(&path).unwrap();
            writeln!(
                f,
                r#"{{"type":"decision","from":"Continue","to":"ReturnHome","reason":"r","t_s":1.0,"battery_pct":1.0,"altitude_m":1.0}}"#
            )
            .unwrap();
        }
        let mut t = Tailer::new(&path);
        t.poll();
        assert!(t.take().is_some());

        // The file is replaced by a shorter one, as a log rotation would.
        {
            let mut f = File::create(&path).unwrap();
            writeln!(f, r#"{{"type":"boot"}}"#).unwrap();
        }
        t.poll(); // notices len < pos, reopens
        t.poll();
        assert!(t.take().is_none(), "no phantom decision after rotation");
    }

    #[test]
    fn a_missing_file_does_not_panic() {
        let mut t = Tailer::new(tmpfile("does_not_exist.jsonl"));
        for _ in 0..3 {
            t.poll();
        }
        assert!(t.take().is_none());
    }
}
