//! Background gamepad button-event monitor that feeds live `PRESS` / `RELEASE`
//! events with kernel millisecond deltas into the Debug Log drawer.

use std::sync::{Arc, Mutex};
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread::JoinHandle;

use eframe::egui;

pub struct InputMonitor {
    stop: Arc<AtomicBool>,
    status: Arc<Mutex<String>>,
    handle: Option<JoinHandle<()>>,
}

impl InputMonitor {
    pub fn start(ctx: egui::Context) -> Self {
        let stop = Arc::new(AtomicBool::new(false));
        let status = Arc::new(Mutex::new("waiting for gamepad…".to_string()));
        #[cfg(target_os = "linux")]
        let handle = {
            let stop_flag = Arc::clone(&stop);
            let status_ref = Arc::clone(&status);
            Some(std::thread::spawn(move || {
                linux::run(stop_flag, status_ref, ctx);
            }))
        };
        #[cfg(not(target_os = "linux"))]
        let handle = {
            let _ = ctx;
            *status.lock().unwrap_or_else(|e| e.into_inner()) = "Linux only".to_string();
            None
        };
        Self {
            stop,
            status,
            handle,
        }
    }

    pub fn status(&self) -> String {
        self.status
            .lock()
            .unwrap_or_else(|e| e.into_inner())
            .clone()
    }
}

impl Drop for InputMonitor {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(handle) = self.handle.take() {
            let _ = handle.join();
        }
    }
}

#[allow(dead_code)]
fn score_device_name(name: &str) -> Option<u8> {
    let lower = name.to_ascii_lowercase();
    if ["mouse", "motion", "imu", "accel", "keyboard"]
        .iter()
        .any(|bad| lower.contains(bad))
    {
        return None;
    }
    if ["flydigi", "vader", "apex", "direwolf"]
        .iter()
        .any(|good| lower.contains(good))
    {
        return Some(3);
    }
    if ["xbox", "x-box", "360", "gamepad", "controller"]
        .iter()
        .any(|good| lower.contains(good))
    {
        return Some(2);
    }
    Some(1)
}

#[allow(dead_code)]
fn evdev_button_name(code: u16, fallback_num: u8) -> String {
    let name = match code {
        0x130 => "A",
        0x131 => "B",
        0x132 => "C",
        0x133 => "X",
        0x134 => "Y",
        0x135 => "Z",
        0x136 => "LB",
        0x137 => "RB",
        0x138 => "LT",
        0x139 => "RT",
        0x13a => "Select",
        0x13b => "Start",
        0x13c => "Home",
        0x13d => "LS",
        0x13e => "RS",
        0x220 => "D-Up",
        0x221 => "D-Down",
        0x222 => "D-Left",
        0x223 => "D-Right",
        0x2c0 => "M1",
        0x2c1 => "M2",
        0x2c2 => "M3",
        0x2c3 => "M4",
        0x2c4 => "M5",
        0x2c5 => "M6",
        _ => return format!("Btn{fallback_num}"),
    };
    name.to_string()
}

#[allow(dead_code)]
fn format_button_event(
    name: &str,
    num: u8,
    pressed: bool,
    dt_any: Option<u32>,
    dt_same: Option<u32>,
) -> String {
    let action = if pressed { "PRESS" } else { "RELEASE" };
    match (dt_any, dt_same) {
        (Some(any), Some(same)) if same != any => {
            format!("{name} (btn {num}) {action} (+{any}ms | {name} +{same}ms)")
        }
        (Some(any), _) => format!("{name} (btn {num}) {action} (+{any}ms)"),
        (None, _) => format!("{name} (btn {num}) {action}"),
    }
}

#[cfg(target_os = "linux")]
mod linux {
    use std::collections::HashMap;
    use std::fs::{self, File, OpenOptions};
    use std::io::{self, Read};
    use std::os::unix::fs::OpenOptionsExt;
    use std::os::unix::io::AsRawFd;
    use std::path::PathBuf;
    use std::sync::atomic::{AtomicBool, Ordering};
    use std::sync::{Arc, Mutex};
    use std::time::Duration;

    use eframe::egui;
    use space_penguin_core::diag;

    use super::{evdev_button_name, format_button_event, score_device_name};

    const O_NONBLOCK: i32 = 0x800;
    const JS_EVENT_BUTTON: u8 = 0x01;
    const JS_EVENT_INIT: u8 = 0x80;
    const JSIOCGBUTTONS: std::ffi::c_ulong = 0x8001_6a12;
    const JSIOCGBTNMAP: std::ffi::c_ulong = 0x8400_6a34;
    const RESCAN_INTERVAL: Duration = Duration::from_millis(500);
    const POLL_SLEEP: Duration = Duration::from_millis(10);

    extern "C" {
        fn ioctl(fd: std::ffi::c_int, request: std::ffi::c_ulong, ...) -> std::ffi::c_int;
    }

    struct JsCandidate {
        path: PathBuf,
        short: String,
        name: String,
        score: u8,
    }

    fn set_status(status: &Arc<Mutex<String>>, ctx: &egui::Context, text: String) {
        *status.lock().unwrap_or_else(|e| e.into_inner()) = text;
        ctx.request_repaint();
    }

    fn find_best_gamepad() -> Option<JsCandidate> {
        let entries = fs::read_dir("/dev/input").ok()?;
        let mut best: Option<JsCandidate> = None;

        for entry in entries.flatten() {
            let file_name = entry.file_name();
            let Some(short) = file_name.to_str() else {
                continue;
            };
            if !short.starts_with("js") || !short[2..].chars().all(|c| c.is_ascii_digit()) {
                continue;
            }
            let path = entry.path();
            let sys_name_path = format!("/sys/class/input/{short}/device/name");
            let name = fs::read_to_string(&sys_name_path)
                .map(|s| s.trim().to_string())
                .unwrap_or_else(|_| short.to_string());
            let Some(score) = score_device_name(&name) else {
                continue;
            };
            // Verify readability before selecting this device.
            if OpenOptions::new()
                .read(true)
                .custom_flags(O_NONBLOCK)
                .open(&path)
                .is_err()
            {
                continue;
            }
            let replace = match &best {
                None => true,
                Some(cur) => score > cur.score || (score == cur.score && short < cur.short.as_str()),
            };
            if replace {
                best = Some(JsCandidate {
                    path,
                    short: short.to_string(),
                    name,
                    score,
                });
            }
        }
        best
    }

    fn read_button_map(file: &File) -> HashMap<u8, String> {
        let mut map = HashMap::new();
        let fd = file.as_raw_fd();
        let mut count: u8 = 0;
        let rc = unsafe { ioctl(fd, JSIOCGBUTTONS, &mut count as *mut u8) };
        if rc < 0 || count == 0 {
            return map;
        }
        let mut raw_codes = [0u16; 512];
        let rc = unsafe { ioctl(fd, JSIOCGBTNMAP, raw_codes.as_mut_ptr()) };
        if rc < 0 {
            return map;
        }
        for idx in 0..usize::from(count).min(raw_codes.len()) {
            let num = idx as u8;
            map.insert(num, evdev_button_name(raw_codes[idx], num));
        }
        map
    }

    pub fn run(stop: Arc<AtomicBool>, status: Arc<Mutex<String>>, ctx: egui::Context) {
        let mut hinted_none = false;

        while !stop.load(Ordering::Relaxed) {
            let Some(cand) = find_best_gamepad() else {
                if !hinted_none {
                    hinted_none = true;
                    set_status(&status, &ctx, "waiting for gamepad…".to_string());
                    diag::record(
                        "input",
                        "no readable /dev/input/js* gamepad found (in XInput/dongle mode, click 'Use Mock' to release USB so Linux xpad can expose it)".to_string(),
                    );
                    ctx.request_repaint();
                }
                sleep_interruptible(&stop, RESCAN_INTERVAL);
                continue;
            };

            let Ok(mut file) = OpenOptions::new()
                .read(true)
                .custom_flags(O_NONBLOCK)
                .open(&cand.path)
            else {
                sleep_interruptible(&stop, RESCAN_INTERVAL);
                continue;
            };

            hinted_none = false;
            let btn_map = read_button_map(&file);
            let label = format!("{}: {}", cand.short, cand.name);
            set_status(&status, &ctx, label.clone());
            diag::record("input", format!("monitoring {label}"));
            ctx.request_repaint();

            let mut buf = [0u8; 8];
            let mut last_any_ms: Option<u32> = None;
            let mut last_btn_ms: HashMap<u8, u32> = HashMap::new();

            while !stop.load(Ordering::Relaxed) {
                match file.read(&mut buf) {
                    Ok(8) => {
                        let time_ms = u32::from_le_bytes([buf[0], buf[1], buf[2], buf[3]]);
                        let value = i16::from_le_bytes([buf[4], buf[5]]);
                        let ev_type = buf[6];
                        let number = buf[7];

                        if (ev_type & JS_EVENT_INIT) != 0 {
                            continue;
                        }
                        if ev_type != JS_EVENT_BUTTON {
                            continue;
                        }
                        let pressed = value != 0;
                        let dt_any = last_any_ms.map(|prev| time_ms.wrapping_sub(prev));
                        let dt_same = last_btn_ms
                            .get(&number)
                            .map(|prev| time_ms.wrapping_sub(*prev));
                        last_any_ms = Some(time_ms);
                        last_btn_ms.insert(number, time_ms);

                        let btn_name = btn_map
                            .get(&number)
                            .map(String::as_str)
                            .unwrap_or("Btn");
                        let fallback_name;
                        let display = if btn_map.contains_key(&number) {
                            btn_name
                        } else {
                            fallback_name = format!("Btn{number}");
                            &fallback_name
                        };
                        diag::record(
                            "input",
                            format_button_event(display, number, pressed, dt_any, dt_same),
                        );
                        ctx.request_repaint();
                    }
                    Ok(0) => {
                        diag::record("input", format!("disconnected {label}"));
                        set_status(&status, &ctx, "waiting for gamepad…".to_string());
                        break;
                    }
                    Ok(_) => continue,
                    Err(e) if e.kind() == io::ErrorKind::WouldBlock => {
                        std::thread::sleep(POLL_SLEEP);
                    }
                    Err(e) => {
                        diag::record("input", format!("stopped {label}: {e}"));
                        set_status(&status, &ctx, "waiting for gamepad…".to_string());
                        break;
                    }
                }
            }
        }
    }

    fn sleep_interruptible(stop: &AtomicBool, total: Duration) {
        let step = Duration::from_millis(50);
        let mut elapsed = Duration::ZERO;
        while elapsed < total && !stop.load(Ordering::Relaxed) {
            std::thread::sleep(step);
            elapsed += step;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scores_and_filters_input_devices() {
        assert_eq!(score_device_name("mouce-library-fake-mouse"), None);
        assert_eq!(score_device_name("Flydigi Vader 4 Pro Motion"), None);
        assert_eq!(score_device_name("Logitech Keyboard"), None);
        assert_eq!(score_device_name("Flydigi Vader 4 Pro"), Some(3));
        assert_eq!(score_device_name("Microsoft X-Box 360 pad"), Some(2));
        assert_eq!(score_device_name("Generic USB Pad"), Some(1));
    }

    #[test]
    fn maps_evdev_codes_to_controller_button_names() {
        assert_eq!(evdev_button_name(0x130, 0), "A");
        assert_eq!(evdev_button_name(0x136, 6), "LB");
        assert_eq!(evdev_button_name(0x2c0, 13), "M1");
        assert_eq!(evdev_button_name(0x2c1, 14), "M2");
        assert_eq!(evdev_button_name(0x123, 9), "Btn9");
    }

    #[test]
    fn formats_button_events_with_deltas() {
        assert_eq!(
            format_button_event("LB", 6, true, None, None),
            "LB (btn 6) PRESS"
        );
        assert_eq!(
            format_button_event("LB", 6, false, Some(150), Some(150)),
            "LB (btn 6) RELEASE (+150ms)"
        );
        assert_eq!(
            format_button_event("B", 1, true, Some(50), Some(300)),
            "B (btn 1) PRESS (+50ms | B +300ms)"
        );
    }
}
