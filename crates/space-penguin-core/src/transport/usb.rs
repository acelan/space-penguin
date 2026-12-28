use std::collections::BTreeMap;
use std::time::{Duration, Instant};

use hidapi::HidApi;
use hidapi::HidDevice;

#[cfg(target_os = "linux")]
use super::xinput::XInputSession;
use super::{ControllerTransport, encode_global_setting_codes, reassemble_chunks};
use crate::model::{ConnectionMode, ControllerModel, DeviceInfo, Slot};
use crate::protocol::frame::{self, dinput};
use crate::protocol::{
    Apex4Settings,
    CHUNK_DATA_LEN, DINPUT_RESP_REPORT_ID, DINPUT_VENDOR_INTERFACE_INDEX, GlobalSettings,
    NEW_LED_LEN, NEW_LED_PACKAGES, PID_XINPUT, RESPONSE_LEN, RawFlashBlob, V31_CONFIG_READ_LEN,
    V31_CONFIG_WRITE_LEN, V31_READ_PACKAGES, V31_WRITE_PACKAGES, VID_XINPUT, is_apex4_device_id,
    is_direwolf4_device_id, is_dinput_vid_pid, is_vader4_device_id,
};
use crate::{diag, Error, Result};

const READ_TIMEOUT_MS: i32 = 100;
const QUERY_TIMEOUT: Duration = Duration::from_millis(1200);
const TRANSFER_TIMEOUT: Duration = Duration::from_millis(3000);
const CHUNK_ACK_TIMEOUT: Duration = Duration::from_millis(400);

enum WiredUsbBackend {
    DInput(Box<DInputHidTransport>),
    #[cfg(target_os = "linux")]
    XInput(Box<XInputSession<super::xinput::RusbXInputPipe>>),
}

/// Wired USB transport automatically selecting Wired DInput HID or Linux Wired XInput libusb.
pub struct WiredUsbTransport {
    backend: WiredUsbBackend,
}

impl WiredUsbTransport {
    /// Discovers and opens a supported Flydigi controller (DInput HID `MI_02`, or Linux XInput/dongle libusb).
    pub fn open() -> Result<Self> {
        let api = HidApi::new().map_err(|e| Error::Transport(e.to_string()))?;
        let candidate = api.device_list().find_map(|d| {
            let vid = d.vendor_id();
            let pid = d.product_id();
            let iface = d.interface_number();
            let path = d.path().to_string_lossy();
            let mode = classify_device_fields(vid, pid, iface, &path);
            if is_dinput_vid_pid(vid, pid) || (vid == VID_XINPUT && pid == PID_XINPUT) {
                let reason = match mode {
                    Some(m) => format!("selected ({m})"),
                    None if vid == VID_XINPUT && pid == PID_XINPUT => {
                        "skipped HID (XInput uses libusb)".to_string()
                    }
                    None if iface != DINPUT_VENDOR_INTERFACE_INDEX => {
                        format!("skipped (iface {iface} != {DINPUT_VENDOR_INTERFACE_INDEX})")
                    }
                    None => "skipped (col02 collection)".to_string(),
                };
                diag::log("usb", || {
                    format!("HID {vid:04x}:{pid:04x} iface={iface} path={path}: {reason}")
                });
            }
            mode.map(|m| (d, m))
        });

        if let Some((hid_info, mode)) = candidate {
            let device = hid_info
                .open_device(&api)
                .map_err(|e| Error::Transport(e.to_string()))?;
            diag::log("usb", || {
                format!(
                    "opened DInput HID {:04x}:{:04x} iface={}",
                    hid_info.vendor_id(),
                    hid_info.product_id(),
                    hid_info.interface_number()
                )
            });
            let mut dinput = DInputHidTransport {
                device,
                info: DeviceInfo {
                    model: "Flydigi Vader 4 Pro".to_string(),
                    controller_model: ControllerModel::Vader4Pro,
                    firmware_version: "unknown".to_string(),
                    active_slot: Slot::Slot1,
                    mode,
                    serial: hid_info.serial_number().map(ToString::to_string),
                    vid: hid_info.vendor_id(),
                    pid: hid_info.product_id(),
                },
                last_written_slot: Slot::Slot1,
            };
            dinput.query_device_metadata();
            return Ok(Self {
                backend: WiredUsbBackend::DInput(Box::new(dinput)),
            });
        }

        #[cfg(target_os = "linux")]
        match super::xinput::RusbXInputPipe::open() {
            Ok((pipe, serial)) => {
                diag::log("usb", || {
                    format!("selected XInput libusb backend (serial={serial:?})")
                });
                return Ok(Self {
                    backend: WiredUsbBackend::XInput(Box::new(XInputSession::new(pipe, serial))),
                });
            }
            Err(Error::DeviceNotFound) => {
                diag::log("usb", || "no matching XInput libusb device found".to_string());
            }
            Err(err) => {
                diag::log("usb", || format!("XInput libusb open error: {err}"));
                return Err(err);
            }
        }

        if has_xinput_controller(&api) {
            return Err(Error::Transport(
                "Flydigi controller detected in Wired XInput mode (045E:028E), which does not expose a generic HID MI_02 interface on Windows; switch the wired controller to DInput mode for HID access"
                    .into(),
            ));
        }

        Err(Error::DeviceNotFound)
    }
}

impl ControllerTransport for WiredUsbTransport {
    fn device_info(&self) -> Result<DeviceInfo> {
        match &self.backend {
            WiredUsbBackend::DInput(t) => t.device_info(),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.device_info(),
        }
    }

    fn read_raw_slot(&mut self, slot: Slot) -> Result<RawFlashBlob> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.read_raw_slot(slot),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.read_raw_slot(slot),
        }
    }

    fn write_raw_slot(&mut self, slot: Slot, blob: &RawFlashBlob) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.write_raw_slot(slot, blob),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.write_raw_slot(slot, blob),
        }
    }

    fn save_flash(&mut self) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.save_flash(),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.save_flash(),
        }
    }

    fn set_active_slot(&mut self, slot: Slot) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.set_active_slot(slot),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.set_active_slot(slot),
        }
    }

    fn read_global_settings(&mut self) -> Result<Option<GlobalSettings>> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.read_global_settings(),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.read_global_settings(),
        }
    }

    fn write_global_settings(&mut self, settings: &GlobalSettings) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.write_global_settings(settings),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.write_global_settings(settings),
        }
    }

    fn set_trigger_effect(
        &mut self,
        side: crate::model::TriggerSide,
        effect: &crate::model::LiveTriggerEffect,
    ) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.set_trigger_effect(side, effect),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.set_trigger_effect(side, effect),
        }
    }

    fn allow_wireless_writes(&mut self, allow: bool) {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.allow_wireless_writes(allow),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.allow_wireless_writes(allow),
        }
    }

    fn upload_screen_frames(
        &mut self,
        frames: &[Vec<u8>],
        interval_ms: u32,
        progress: &mut dyn FnMut(usize, usize),
    ) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.upload_screen_frames(frames, interval_ms, progress),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.upload_screen_frames(frames, interval_ms, progress),
        }
    }

    fn read_apex4_settings(&mut self) -> Result<Option<Apex4Settings>> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.read_apex4_settings(),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.read_apex4_settings(),
        }
    }

    fn write_apex4_settings(&mut self, settings: &Apex4Settings) -> Result<()> {
        match &mut self.backend {
            WiredUsbBackend::DInput(t) => t.write_apex4_settings(settings),
            #[cfg(target_os = "linux")]
            WiredUsbBackend::XInput(t) => t.write_apex4_settings(settings),
        }
    }
}

struct DInputHidTransport {
    device: HidDevice,
    info: DeviceInfo,
    last_written_slot: Slot,
}

impl DInputHidTransport {

    fn query_device_metadata(&mut self) {
        if let Err(err) = self.send_safe(&dinput::cmd_gamepad_info()) {
            diag::log("dinput", || format!("failed sending GamePadInfo query: {err}"));
            return;
        }
        let deadline = Instant::now() + QUERY_TIMEOUT;
        while Instant::now() < deadline {
            if let Ok(Some(resp)) = self.read_dinput_packet() {
                if let dinput::DInputResponse::GamePadInfo {
                    device_id,
                    active_slot_idx,
                    firmware_version,
                    battery,
                    ..
                } = resp
                {
                    self.info.firmware_version = firmware_version;
                    if is_apex4_device_id(device_id) {
                        self.info.controller_model = ControllerModel::Apex4;
                        self.info.model = format!("Flydigi Apex 4 (DeviceId {device_id})");
                    } else if is_direwolf4_device_id(device_id) {
                        self.info.controller_model = ControllerModel::Direwolf4;
                        self.info.model = format!("Flydigi Direwolf 4 (DeviceId {device_id})");
                    } else if is_vader4_device_id(device_id) {
                        self.info.controller_model = ControllerModel::Vader4Pro;
                    } else {
                        self.info.controller_model = ControllerModel::Unknown;
                        self.info.model = format!("Flydigi Controller (DeviceId {device_id})");
                    }
                    if let Ok(slot) = Slot::try_from(active_slot_idx.saturating_add(1)) {
                        self.info.active_slot = slot;
                        self.last_written_slot = slot;
                    }
                    diag::log("dinput", || {
                        format!(
                            "GamePadInfo: device_id={device_id} model='{}' fw={} slot={} battery={battery}",
                            self.info.model, self.info.firmware_version, self.info.active_slot
                        )
                    });
                    return;
                }
            }
        }
        diag::log("dinput", || "timed out waiting for GamePadInfo".to_string());
    }

    fn send_safe(&self, packet: &[u8]) -> Result<()> {
        frame::validate_safe_command(packet)?;
        diag::log("dinput", || {
            format!("TX ({}B): {}", packet.len(), diag::format_hex(packet))
        });
        let written = self
            .device
            .write(packet)
            .map_err(|e| Error::Transport(e.to_string()))?;
        if written == 0 {
            return Err(Error::Transport("zero bytes written to HID device".into()));
        }
        Ok(())
    }

    fn read_dinput_packet_raw(
        &self,
    ) -> Result<Option<([u8; RESPONSE_LEN], Option<dinput::DInputResponse>)>> {
        let mut buf = [0u8; RESPONSE_LEN];
        let n = self
            .device
            .read_timeout(&mut buf, READ_TIMEOUT_MS)
            .map_err(|e| Error::Transport(e.to_string()))?;
        if n < RESPONSE_LEN {
            return Ok(None);
        }
        let parsed = dinput::parse_response(&buf);
        if parsed.is_none() && (buf[0] != DINPUT_RESP_REPORT_ID || buf[1] != 0xFE) {
            diag::log("dinput", || {
                format!(
                    "unrecognized RX (b0=0x{:02x} b3={} b4={} b15={}): {}",
                    buf[0],
                    buf[3],
                    buf[4],
                    buf[15],
                    diag::format_hex(&buf[..16])
                )
            });
        }
        Ok(Some((buf, parsed)))
    }

    fn read_dinput_packet(&self) -> Result<Option<dinput::DInputResponse>> {
        Ok(self.read_dinput_packet_raw()?.and_then(|(_, r)| r))
    }

    fn await_ack<F>(
        &self,
        label: &str,
        timeout: Duration,
        log_match: bool,
        mut pred: F,
    ) -> Result<()>
    where
        F: FnMut(&dinput::DInputResponse) -> bool,
    {
        let started = Instant::now();
        let deadline = started + timeout;
        let mut vendor_pkts = 0usize;
        let mut idle_pkts = 0usize;
        let mut last_ignored_head: Option<[u8; 16]> = None;
        while Instant::now() < deadline {
            if let Some((buf, parsed)) = self.read_dinput_packet_raw()? {
                if buf[0] == DINPUT_RESP_REPORT_ID && buf[1] == 0xFE {
                    idle_pkts += 1;
                } else {
                    vendor_pkts += 1;
                }
                if let Some(resp) = parsed {
                    if pred(&resp) {
                        if log_match {
                            diag::log("dinput", || {
                                format!(
                                    "RX ack ({label}): {resp:?} raw={}",
                                    diag::format_hex(&buf[..16])
                                )
                            });
                        }
                        return Ok(());
                    }
                    let mut head = [0u8; 16];
                    head.copy_from_slice(&buf[..16]);
                    if last_ignored_head != Some(head) {
                        last_ignored_head = Some(head);
                        diag::log("dinput", || {
                            format!(
                                "RX non-matching ({label}): {resp:?} raw={}",
                                diag::format_hex(&head)
                            )
                        });
                    }
                }
            }
        }
        let elapsed_ms = started.elapsed().as_millis();
        diag::log("dinput", || {
            format!(
                "await_ack({label}) timed out after {elapsed_ms}ms (vendor_pkts={vendor_pkts}, idle_pkts={idle_pkts})"
            )
        });
        Err(Error::Transport(
            "timed out waiting for controller acknowledgment".into(),
        ))
    }

    fn send_chunk_with_retry<P>(&self, label: &str, pkg_idx: u8, packet: &[u8], mut is_ack: P) -> Result<()>
    where
        P: FnMut(&dinput::DInputResponse) -> bool,
    {
        let attempt_label = format!("{label} chunk {pkg_idx}");
        for retry in 0..3 {
            self.send_safe(packet)?;
            let log_match = pkg_idx == 0 || retry > 0;
            if self
                .await_ack(&attempt_label, CHUNK_ACK_TIMEOUT, log_match, &mut is_ack)
                .is_ok()
            {
                if retry > 0 {
                    diag::log("dinput", || {
                        format!("{attempt_label} acked after {retry} retry(s)")
                    });
                }
                return Ok(());
            }
        }
        diag::log("dinput", || format!("{attempt_label} NOT acked after 3 attempts"));
        Err(Error::Transport(format!(
            "failed writing {attempt_label}"
        )))
    }
}

fn has_xinput_controller(api: &HidApi) -> bool {
    api.device_list().any(|d| {
        d.vendor_id() == VID_XINPUT && d.product_id() == PID_XINPUT
    })
}

/// Pure device classification helper used by HID enumeration and unit tests.
pub(crate) fn classify_device_fields(
    vid: u16,
    pid: u16,
    interface_number: i32,
    path: &str,
) -> Option<ConnectionMode> {
    if is_dinput_vid_pid(vid, pid)
        && interface_number == DINPUT_VENDOR_INTERFACE_INDEX
        && !path.to_ascii_lowercase().contains("col02")
    {
        return Some(ConnectionMode::WiredDInput);
    }
    None
}

impl ControllerTransport for DInputHidTransport {
    fn device_info(&self) -> Result<DeviceInfo> {
        Ok(self.info.clone())
    }

    fn read_raw_slot(&mut self, slot: Slot) -> Result<RawFlashBlob> {
        let slot_idx = slot.as_u8() - 1;
        let started = Instant::now();
        self.send_safe(&dinput::cmd_read_config(slot_idx))?;

        let mut cfg_chunks: BTreeMap<u8, [u8; CHUNK_DATA_LEN]> = BTreeMap::new();
        let deadline = Instant::now() + TRANSFER_TIMEOUT;
        let mut last_rx = Instant::now();
        while Instant::now() < deadline {
            if let Some(dinput::DInputResponse::ConfigChunk { pkg_idx, data }) =
                self.read_dinput_packet()?
            {
                cfg_chunks.insert(pkg_idx, data);
                last_rx = Instant::now();
                if cfg_chunks.len() >= V31_READ_PACKAGES {
                    break;
                }
            } else if cfg_chunks.len() >= V31_WRITE_PACKAGES
                && last_rx.elapsed() >= Duration::from_millis(250)
            {
                break;
            }
        }
        let cfg_elapsed = started.elapsed().as_millis();
        if cfg_chunks.len() < V31_READ_PACKAGES {
            let missing: Vec<usize> = (0..V31_READ_PACKAGES)
                .filter(|i| !cfg_chunks.contains_key(&(*i as u8)))
                .collect();
            diag::log("dinput", || {
                format!(
                    "{slot} config chunks: {}/{V31_READ_PACKAGES} in {cfg_elapsed}ms (missing={missing:?})",
                    cfg_chunks.len()
                )
            });
        } else {
            diag::log("dinput", || {
                format!(
                    "{slot} config chunks: {}/{V31_READ_PACKAGES} in {cfg_elapsed}ms",
                    cfg_chunks.len()
                )
            });
        }
        let config_bytes = reassemble_chunks(&cfg_chunks, V31_WRITE_PACKAGES, "config")?;

        if !self.info.capabilities().has_rgb_lighting {
            return Ok(RawFlashBlob::new(config_bytes));
        }

        let led_started = Instant::now();
        self.send_safe(&dinput::cmd_read_led(slot_idx))?;
        let mut led_chunks: BTreeMap<u8, [u8; CHUNK_DATA_LEN]> = BTreeMap::new();
        let led_deadline = Instant::now() + TRANSFER_TIMEOUT;
        while Instant::now() < led_deadline {
            if let Some(dinput::DInputResponse::LedChunk { pkg_idx, data }) =
                self.read_dinput_packet()?
            {
                led_chunks.insert(pkg_idx, data);
                if led_chunks.len() >= NEW_LED_PACKAGES {
                    break;
                }
            }
        }
        let led_elapsed = led_started.elapsed().as_millis();
        if led_chunks.len() < NEW_LED_PACKAGES {
            let missing: Vec<usize> = (0..NEW_LED_PACKAGES)
                .filter(|i| !led_chunks.contains_key(&(*i as u8)))
                .collect();
            diag::log("dinput", || {
                format!(
                    "{slot} LED chunks: {}/{NEW_LED_PACKAGES} in {led_elapsed}ms (missing={missing:?})",
                    led_chunks.len()
                )
            });
        } else {
            diag::log("dinput", || {
                format!(
                    "{slot} LED chunks: {}/{NEW_LED_PACKAGES} in {led_elapsed}ms",
                    led_chunks.len()
                )
            });
        }

        if led_chunks.len() >= NEW_LED_PACKAGES {
            let led_bytes = reassemble_chunks(&led_chunks, NEW_LED_PACKAGES, "LED")?;
            Ok(RawFlashBlob::with_led(config_bytes, led_bytes))
        } else {
            diag::log("dinput", || {
                format!("{slot} returned incomplete LED block; continuing without LED")
            });
            Ok(RawFlashBlob::new(config_bytes))
        }
    }

    fn write_raw_slot(&mut self, slot: Slot, blob: &RawFlashBlob) -> Result<()> {
        if blob.bytes.len() < V31_CONFIG_WRITE_LEN {
            return Err(Error::Protocol(format!(
                "cannot write {} config bytes; expected at least {V31_CONFIG_WRITE_LEN}",
                blob.bytes.len()
            )));
        }

        let write_len = if blob.bytes.len() >= V31_CONFIG_READ_LEN {
            V31_CONFIG_READ_LEN
        } else {
            V31_CONFIG_WRITE_LEN
        };
        let pkg_count = (write_len / CHUNK_DATA_LEN) as u8;
        let slot_idx = slot.as_u8() - 1;
        diag::log("dinput", || {
            format!("write_raw_slot({slot}): start config write ({pkg_count} chunks)")
        });
        self.send_safe(&dinput::cmd_start_write_config(pkg_count, slot_idx))?;
        self.await_ack("start config write", QUERY_TIMEOUT, true, |r| {
            matches!(r, dinput::DInputResponse::StartWriteConfigAck)
        })?;

        for (idx, slice) in blob.bytes[..write_len]
            .chunks_exact(CHUNK_DATA_LEN)
            .enumerate()
        {
            let mut chunk = [0u8; CHUNK_DATA_LEN];
            chunk.copy_from_slice(slice);
            let pkg_idx = idx as u8;
            let expected_ack = pkg_idx.saturating_add(1);
            let pkt = dinput::cmd_write_config_chunk(pkg_idx, &chunk);
            self.send_chunk_with_retry("config", pkg_idx, &pkt, |r| {
                matches!(r, dinput::DInputResponse::WriteConfigChunkAck { pkg_idx: p } if *p == expected_ack)
            })?;
        }

        std::thread::sleep(Duration::from_millis(500));

        if self.info.capabilities().has_rgb_lighting {
            if let Some(led) = &blob.led_bytes {
                if led.len() == NEW_LED_LEN {
                    diag::log("dinput", || {
                        format!("write_raw_slot({slot}): start LED write ({NEW_LED_PACKAGES} chunks)")
                    });
                    self.send_safe(&dinput::cmd_start_write_led(
                        slot_idx,
                        NEW_LED_PACKAGES as u8,
                    ))?;
                    self.await_ack("start LED write", QUERY_TIMEOUT, true, |r| {
                        matches!(r, dinput::DInputResponse::StartWriteLedAck)
                    })?;

                    for (idx, slice) in led.chunks_exact(CHUNK_DATA_LEN).enumerate() {
                        let mut chunk = [0u8; CHUNK_DATA_LEN];
                        chunk.copy_from_slice(slice);
                        let pkg_idx = idx as u8;
                        let expected_ack = pkg_idx.saturating_add(1);
                        let pkt = dinput::cmd_write_led_chunk(pkg_idx, &chunk);
                        self.send_chunk_with_retry("LED", pkg_idx, &pkt, |r| {
                            matches!(r, dinput::DInputResponse::WriteLedChunkAck { pkg_idx: p } if *p == expected_ack)
                        })?;
                    }
                }
            }
        }

        diag::log("dinput", || format!("write_raw_slot({slot}): complete"));
        self.last_written_slot = slot;
        Ok(())
    }

    fn save_flash(&mut self) -> Result<()> {
        let slot_idx = self.last_written_slot.as_u8() - 1;
        diag::log("dinput", || {
            format!("save_flash: reading random ID for slot index {slot_idx}")
        });
        self.send_safe(&dinput::cmd_read_random_info(slot_idx))?;

        let mut rand_id: Option<u16> = None;
        let deadline = Instant::now() + QUERY_TIMEOUT;
        let mut last_ignored_head: Option<[u8; 16]> = None;
        while Instant::now() < deadline {
            if let Some((buf, Some(resp))) = self.read_dinput_packet_raw()? {
                if let dinput::DInputResponse::ReadRandomAck { rand_id: r, .. } = resp {
                    diag::log("dinput", || {
                        format!(
                            "RX ack (read random ID): {resp:?} raw={}",
                            diag::format_hex(&buf[..16])
                        )
                    });
                    rand_id = Some(r);
                    break;
                }
                let mut head = [0u8; 16];
                head.copy_from_slice(&buf[..16]);
                if last_ignored_head != Some(head) {
                    last_ignored_head = Some(head);
                    diag::log("dinput", || {
                        format!(
                            "RX non-matching (read random ID): {resp:?} raw={}",
                            diag::format_hex(&head)
                        )
                    });
                }
            }
        }
        let current_rand = rand_id.ok_or_else(|| {
            diag::log("dinput", || "save_flash: timed out reading random ID".to_string());
            Error::Transport("timed out reading config random ID before flash save".into())
        })?;
        let next_rand = current_rand.wrapping_add(1).max(1);
        diag::log("dinput", || {
            format!("save_flash: committing rand_id=0x{current_rand:04x} -> 0x{next_rand:04x}")
        });

        self.send_safe(&dinput::cmd_save_flash_config(next_rand))?;
        let save_deadline = Instant::now() + QUERY_TIMEOUT;
        let mut last_ignored_head: Option<[u8; 16]> = None;
        while Instant::now() < save_deadline {
            if let Some((buf, Some(resp))) = self.read_dinput_packet_raw()? {
                if let dinput::DInputResponse::SaveFlashAck { ok } = resp {
                    diag::log("dinput", || {
                        format!(
                            "RX ack (save flash): {resp:?} raw={}",
                            diag::format_hex(&buf[..16])
                        )
                    });
                    return if ok {
                        Ok(())
                    } else {
                        Err(Error::Transport("controller rejected flash save commit".into()))
                    };
                }
                let mut head = [0u8; 16];
                head.copy_from_slice(&buf[..16]);
                if last_ignored_head != Some(head) {
                    last_ignored_head = Some(head);
                    diag::log("dinput", || {
                        format!(
                            "RX non-matching (save flash): {resp:?} raw={}",
                            diag::format_hex(&head)
                        )
                    });
                }
            }
        }
        diag::log("dinput", || "save_flash: timed out waiting for SaveFlashAck".to_string());
        Err(Error::Transport(
            "timed out waiting for flash save confirmation".into(),
        ))
    }

    fn set_active_slot(&mut self, slot: Slot) -> Result<()> {
        let slot_idx = slot.as_u8() - 1;
        diag::log("dinput", || format!("set_active_slot({slot})"));
        self.send_safe(&dinput::cmd_switch_config(slot_idx))?;
        let deadline = Instant::now() + QUERY_TIMEOUT;
        while Instant::now() < deadline {
            if let Some(dinput::DInputResponse::SwitchConfigAck { ok }) =
                self.read_dinput_packet()?
            {
                diag::log("dinput", || format!("set_active_slot({slot}): ack ok={ok}"));
                return if ok {
                    self.info.active_slot = slot;
                    Ok(())
                } else {
                    Err(Error::Transport(format!(
                        "controller rejected switching to {slot}"
                    )))
                };
            }
        }
        diag::log("dinput", || format!("set_active_slot({slot}): timed out"));
        Err(Error::Transport(format!(
            "timed out switching to {slot}"
        )))
    }

    fn read_global_settings(&mut self) -> Result<Option<GlobalSettings>> {
        self.send_safe(&dinput::cmd_get_func_config())?;
        let deadline = Instant::now() + QUERY_TIMEOUT;
        while Instant::now() < deadline {
            if let Some(dinput::DInputResponse::FuncSettings { raw }) =
                self.read_dinput_packet()?
            {
                let gs = GlobalSettings::from_bytes(&raw);
                diag::log("dinput", || {
                    format!(
                        "FuncSettings raw=[{}] -> {}Hz {}bit sleep={}m",
                        diag::format_hex(&raw),
                        gs.polling_rate_hz,
                        gs.stick_resolution_bits,
                        gs.sleep_timeout_min
                    )
                });
                return Ok(Some(gs));
            }
        }
        diag::log("dinput", || "timed out reading FuncSettings".to_string());
        Ok(None)
    }

    fn write_global_settings(&mut self, settings: &GlobalSettings) -> Result<()> {
        let (rate_wire, res_wire) = encode_global_setting_codes(settings)?;
        diag::log("dinput", || {
            format!(
                "write_global_settings: {}Hz {}bit sleep={}m sens={} round={}",
                settings.polling_rate_hz,
                settings.stick_resolution_bits,
                settings.sleep_timeout_min,
                settings.stick_center_sensitivity,
                settings.round_type
            )
        });

        let cmds: Vec<[u8; 5]> = vec![
            dinput::cmd_set_func_config(7, u8::from(!settings.trigger_anti_jitter)),
            dinput::cmd_set_func_config(8, u8::from(!settings.stick_auto_correct)),
            dinput::cmd_set_func_config(9, rate_wire),
            dinput::cmd_set_func_config(10, res_wire),
            dinput::cmd_set_func_config(12, settings.stick_center_sensitivity),
            dinput::cmd_set_func_config(13, u8::from(!settings.stick_rebounce_algorithm)),
            dinput::cmd_set_func_config(16, settings.round_type),
            dinput::cmd_set_sleep_time(settings.sleep_timeout_min),
        ];
        for cmd in cmds {
            self.send_safe(&cmd)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::protocol::DINPUT_VID_PIDS;

    #[test]
    fn classifies_all_dinput_vid_pids_on_mi_02_and_filters_col02() {
        for &(vid, pid) in DINPUT_VID_PIDS {
            let ok_path = format!(
                r"\\?\hid#vid_{vid:04x}&pid_{pid:04x}&mi_02#8&1234#{{4d1e55b2}}"
            );
            assert_eq!(
                classify_device_fields(vid, pid, 2, &ok_path),
                Some(ConnectionMode::WiredDInput)
            );

            let col02_path = format!(
                r"\\?\hid#vid_{vid:04x}&pid_{pid:04x}&mi_02&Col02#8&1234"
            );
            assert_eq!(classify_device_fields(vid, pid, 2, &col02_path), None);
            assert_eq!(classify_device_fields(vid, pid, 0, &ok_path), None);
        }

        // XInput VID:PID is NOT opened via HID MI_02
        assert_eq!(
            classify_device_fields(VID_XINPUT, PID_XINPUT, 2, r"\\?\hid#vid_045e&pid_028e&ig_00"),
            None
        );
    }

    #[test]
    fn reassembles_chunks_and_detects_missing_packages() {
        let mut map = BTreeMap::new();
        for idx in 0..3u8 {
            map.insert(idx, [idx; CHUNK_DATA_LEN]);
        }
        let bytes = reassemble_chunks(&map, 3, "test").expect("reassemble 3 chunks");
        assert_eq!(bytes.len(), 30);
        assert_eq!(&bytes[0..10], &[0; 10]);
        assert_eq!(&bytes[20..30], &[2; 10]);

        map.remove(&1);
        assert!(reassemble_chunks(&map, 2, "test").is_err());
    }
}
