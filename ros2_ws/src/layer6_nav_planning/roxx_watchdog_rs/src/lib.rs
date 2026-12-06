//! Library surface of the ROXX watchdog, exposed so `tests/` can exercise the rules
//! and the blackbox without spawning the process.
//!
//! The binary (`src/main.rs`) is a thin loop over these modules; keeping the logic in
//! a library is what makes the safety rules testable, and a safety rule that is not
//! tested is a safety rule that does not exist.

pub mod blackbox_log;
pub mod rules;
