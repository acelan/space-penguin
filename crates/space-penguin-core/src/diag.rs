//! Lightweight runtime diagnostics and bounded in-memory log buffer.
//!
//! Logging is off by default and enabled either via environment variables
//! (`SPACE_PENGUIN_DEBUG`, `SPACE_PENGUIN_VERBOSE`, `SPACE_PENGUIN_TRACE`, or
//! `VADER4_TRACE`) or at runtime via [`set_enabled`].

use std::collections::VecDeque;
use std::fmt::Write as _;
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

const MAX_ENTRIES: usize = 1000;

/// Override state for [`is_enabled`]:
/// `0` = inherit from environment, `1` = forced off, `2` = forced on.
static OVERRIDE_ENABLED: AtomicU8 = AtomicU8::new(0);
static START_TIME: OnceLock<Instant> = OnceLock::new();
static LOG_STATE: OnceLock<Mutex<LogState>> = OnceLock::new();

/// A single timestamped diagnostic log entry.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LogEntry {
    pub seq: u64,
    pub elapsed_ms: u64,
    pub target: &'static str,
    pub message: String,
}

impl LogEntry {
    /// Formats this entry as `[+S.MMMs] [target] message`.
    pub fn format_line(&self) -> String {
        format!(
            "[+{}.{:03}s] [{}] {}",
            self.elapsed_ms / 1000,
            self.elapsed_ms % 1000,
            self.target,
            self.message
        )
    }
}

struct LogState {
    next_seq: u64,
    entries: VecDeque<LogEntry>,
    max_entries: usize,
}

impl LogState {
    fn new(max_entries: usize) -> Self {
        Self {
            next_seq: 1,
            entries: VecDeque::new(),
            max_entries,
        }
    }

    fn push(&mut self, elapsed_ms: u64, target: &'static str, message: String) -> LogEntry {
        let entry = LogEntry {
            seq: self.next_seq,
            elapsed_ms,
            target,
            message,
        };
        self.next_seq = self.next_seq.wrapping_add(1);
        if self.entries.len() >= self.max_entries {
            self.entries.pop_front();
        }
        self.entries.push_back(entry.clone());
        entry
    }

    fn snapshot(&self) -> Vec<LogEntry> {
        self.entries.iter().cloned().collect()
    }

    fn clear(&mut self) {
        self.entries.clear();
    }
}

fn log_state() -> &'static Mutex<LogState> {
    LOG_STATE.get_or_init(|| Mutex::new(LogState::new(MAX_ENTRIES)))
}

fn start_time() -> Instant {
    *START_TIME.get_or_init(Instant::now)
}

fn is_truthy_env(val: &std::ffi::OsStr) -> bool {
    let Some(s) = val.to_str() else {
        return !val.is_empty();
    };
    let trimmed = s.trim();
    !trimmed.is_empty() && trimmed != "0" && !trimmed.eq_ignore_ascii_case("false")
}

fn env_enabled() -> bool {
    const VARS: [&str; 4] = [
        "SPACE_PENGUIN_DEBUG",
        "SPACE_PENGUIN_VERBOSE",
        "SPACE_PENGUIN_TRACE",
        "VADER4_TRACE",
    ];
    VARS.iter()
        .any(|name| std::env::var_os(name).is_some_and(|v| is_truthy_env(&v)))
}

/// Returns `true` if diagnostic logging is currently enabled.
pub fn is_enabled() -> bool {
    match OVERRIDE_ENABLED.load(Ordering::Relaxed) {
        1 => false,
        2 => true,
        _ => env_enabled(),
    }
}

/// Forces diagnostic logging on or off at runtime, overriding environment variables.
pub fn set_enabled(enabled: bool) {
    OVERRIDE_ENABLED.store(if enabled { 2 } else { 1 }, Ordering::Relaxed);
}

/// Emits a diagnostic log entry to stderr and the in-memory ring buffer when enabled.
///
/// The `msg` closure is not evaluated when logging is disabled.
pub fn log(target: &'static str, msg: impl FnOnce() -> String) {
    if !is_enabled() {
        return;
    }
    record(target, msg());
}

/// Always records an entry in the in-memory ring buffer (for live UI monitors such as
/// button events), and mirrors it to stderr when diagnostic logging is enabled.
pub fn record(target: &'static str, message: String) {
    let elapsed_ms = start_time().elapsed().as_millis() as u64;
    let entry = {
        let mut state = log_state().lock().unwrap_or_else(|e| e.into_inner());
        state.push(elapsed_ms, target, message)
    };
    if is_enabled() {
        eprintln!("{}", entry.format_line());
    }
}

/// Returns a snapshot of all buffered diagnostic log entries in chronological order.
pub fn entries() -> Vec<LogEntry> {
    let state = log_state().lock().unwrap_or_else(|e| e.into_inner());
    state.snapshot()
}

/// Returns the number of entries currently stored in the diagnostic buffer.
pub fn len() -> usize {
    let state = log_state().lock().unwrap_or_else(|e| e.into_inner());
    state.entries.len()
}

/// Returns `true` if the diagnostic buffer contains no entries.
pub fn is_empty() -> bool {
    len() == 0
}

/// Clears all buffered diagnostic log entries.
pub fn clear() {
    let mut state = log_state().lock().unwrap_or_else(|e| e.into_inner());
    state.clear();
}

/// Formats bytes as lowercase space-separated hexadecimal (e.g. `"05 50 06 5b"`).
pub fn format_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len().saturating_mul(3));
    for (i, b) in bytes.iter().enumerate() {
        if i > 0 {
            out.push(' ');
        }
        let _ = write!(&mut out, "{b:02x}");
    }
    out
}

#[cfg(test)]
mod tests {
    use std::ffi::OsStr;

    use super::*;

    #[test]
    fn formats_hex_bytes() {
        assert_eq!(format_hex(&[]), "");
        assert_eq!(format_hex(&[0x05, 0x50, 0x06, 0x5B]), "05 50 06 5b");
        assert_eq!(format_hex(&[0x00, 0xFF]), "00 ff");
    }

    #[test]
    fn formats_log_line_with_timestamp_and_target() {
        let entry = LogEntry {
            seq: 1,
            elapsed_ms: 1234,
            target: "dinput",
            message: "hello".into(),
        };
        assert_eq!(entry.format_line(), "[+1.234s] [dinput] hello");

        let subsec = LogEntry {
            seq: 2,
            elapsed_ms: 42,
            target: "gui",
            message: "ready".into(),
        };
        assert_eq!(subsec.format_line(), "[+0.042s] [gui] ready");
    }

    #[test]
    fn parses_truthy_env_values() {
        assert!(!is_truthy_env(OsStr::new("")));
        assert!(!is_truthy_env(OsStr::new("   ")));
        assert!(!is_truthy_env(OsStr::new("0")));
        assert!(!is_truthy_env(OsStr::new("false")));
        assert!(!is_truthy_env(OsStr::new("FALSE")));
        assert!(is_truthy_env(OsStr::new("1")));
        assert!(is_truthy_env(OsStr::new("true")));
        assert!(is_truthy_env(OsStr::new("debug")));
    }

    #[test]
    fn ring_buffer_caps_and_clears_entries() {
        let mut state = LogState::new(3);
        state.push(1, "t", "a".into());
        state.push(2, "t", "b".into());
        state.push(3, "t", "c".into());
        state.push(4, "t", "d".into());

        let snap = state.snapshot();
        assert_eq!(snap.len(), 3);
        assert_eq!(snap[0].message, "b");
        assert_eq!(snap[1].message, "c");
        assert_eq!(snap[2].message, "d");
        assert_eq!(snap[0].seq, 2);
        assert_eq!(snap[2].seq, 4);

        state.clear();
        assert!(state.snapshot().is_empty());
    }

    static TEST_LOCK: Mutex<()> = Mutex::new(());

    #[test]
    fn global_toggle_captures_and_clears_entries() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_enabled(true);
        assert!(is_enabled());
        clear();
        let marker = "diag-unit-test-marker";
        log("test", || marker.to_string());
        assert!(entries().iter().any(|e| e.target == "test" && e.message == marker));
        assert!(!is_empty());

        let mut called = false;
        set_enabled(false);
        assert!(!is_enabled());
        log("test", || {
            called = true;
            "should-not-run".to_string()
        });
        assert!(!called);
        clear();
        assert!(is_empty());
        // Restore env-inherit mode.
        OVERRIDE_ENABLED.store(0, Ordering::Relaxed);
    }

    #[test]
    fn record_captures_even_when_verbose_disabled() {
        let _guard = TEST_LOCK.lock().unwrap_or_else(|e| e.into_inner());
        set_enabled(false);
        clear();
        let marker = "diag-record-when-disabled";
        record("input", marker.to_string());
        assert!(entries().iter().any(|e| e.target == "input" && e.message == marker));
        clear();
        OVERRIDE_ENABLED.store(0, Ordering::Relaxed);
    }
}
