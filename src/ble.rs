//! BLE GATT server module for motor and ST3215 bus servo control.
//!
//! Exposes a custom GATT service that a Swift app (CoreBluetooth) can
//! connect to. Provides characteristics for motor power levels, ST3215
//! commands, servo discovery, and WiFi configuration.

use alloc::{
    alloc::{Layout, dealloc},
    boxed::Box,
};
use core::sync::atomic::{AtomicBool, Ordering};

use crate::commands::{
    BATTERY_MV, BATTERY_PCT, Command, MOTOR_COUNT, request_battery_sample, send_command,
};
use crate::multiturn::{AxisStatus, MotionCmd, decideg_to_ticks, request_motion};
use crate::st3215::{MAX_SERVOS, SHARED_BUS, SHARED_LIST};
use crate::wifi_config::{MAX_PASSWORD_LEN, MAX_SSID_LEN};
use embassy_futures::select::select;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Timer};
use esp_println::println;
use esp_radio::ble::controller::BleConnector;
use static_cell::StaticCell;
use trouble_host::prelude::*;

/// Max number of BLE connections (1 is typical for a peripheral)
const CONNECTIONS_MAX: usize = 1;

/// Max number of L2CAP channels (Signal + ATT)
const L2CAP_CHANNELS_MAX: usize = 2;
const ST_MAX_WHEEL_SPEED: i16 = 4095;

/// WiFi credentials received via BLE (SSID, password as heapless strings)
pub type WifiCredentialsData = (
    heapless::String<MAX_SSID_LEN>,
    heapless::String<MAX_PASSWORD_LEN>,
);

/// Signal to pass WiFi credentials to main task for flash storage
pub static BLE_WIFI_CREDENTIALS: Signal<CriticalSectionRawMutex, WifiCredentialsData> =
    Signal::new();

static BLE_RUNNING: AtomicBool = AtomicBool::new(false);
static BLE_STOP_REQUESTED: AtomicBool = AtomicBool::new(false);
static BLE_STOP_REQUEST: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static BLE_STOPPED: Signal<CriticalSectionRawMutex, ()> = Signal::new();

pub fn ble_running() -> bool {
    BLE_RUNNING.load(Ordering::Relaxed)
}

pub fn request_ble_stop() {
    if BLE_RUNNING.load(Ordering::Relaxed) && !BLE_STOP_REQUESTED.swap(true, Ordering::Relaxed) {
        println!("[BLE] stop requested");
        BLE_STOP_REQUEST.signal(());
    }
}

pub async fn wait_ble_stopped() {
    if ble_running() || BLE_STOP_REQUESTED.load(Ordering::Relaxed) {
        BLE_STOPPED.wait().await;
    }
}

fn ble_deinit_for_switch() {
    println!("[BLE] host stopped; leaving BTDM controller idle for WiFi switch");
}

// Custom 128-bit UUIDs.
//
// Service UUID bumped after GATT layout changes so iOS / CoreBluetooth
// invalidates its cached GATT table and re-discovers the new layout.
//
// Service:     e3910040-4567-4321-abcd-abcdef012345
// Motors:      e3910003-4567-4321-abcd-abcdef012345
// WiFi Config: e3910004-4567-4321-abcd-abcdef012345
// Battery:     e3910006-4567-4321-abcd-abcdef012345
// ST list:    e3910011-4567-4321-abcd-abcdef012345 (read+notify, 16 IDs)
// ST cmd:     e3910012-4567-4321-abcd-abcdef012345 (write, 6 bytes)
// ST state:   e3910013-4567-4321-abcd-abcdef012345 (read, 8 bytes)
// ST telem:   e3910014-4567-4321-abcd-abcdef012345 (read+notify, 20 bytes)

/// GATT Server definition with our motor control service
#[gatt_server]
struct Server {
    motor_control: MotorControlService,
}

/// Custom motor + bus-servo control GATT service.
///
/// Keep the characteristic count small: every characteristic adds 2-3
/// attributes to the `AttributeTable` that `Server::new_with_config` builds
/// on the stack, and the ESP32 main-task stack is tight when the WiFi heap
/// is also active.
#[gatt_service(uuid = "e3910040-4567-4321-abcd-abcdef012345")]
struct MotorControlService {
    /// All motors (4 bytes; only the first MOTOR_COUNT are used).
    #[characteristic(uuid = "e3910003-4567-4321-abcd-abcdef012345", read, write, write_without_response, notify, value = [0, 0, 0, 0])]
    motors: [u8; 4],

    /// WiFi config (write-only): "SSID\0PASSWORD" (null-separated).
    /// 65 bytes = 32 SSID + null + 32 password (WPA2 max).
    #[characteristic(uuid = "e3910004-4567-4321-abcd-abcdef012345", write, value = [0u8; 65])]
    wifi_config: [u8; 65],

    /// Battery level [percentage, voltage_mv_hi, voltage_mv_lo].
    /// Read-only (no notify) to save one CCCD attribute slot.
    #[characteristic(uuid = "e3910006-4567-4321-abcd-abcdef012345", read, value = [0, 0, 0])]
    battery: [u8; 3],

    /// Discovered ST3215 servo IDs, zero-padded to 16 bytes.
    #[characteristic(uuid = "e3910011-4567-4321-abcd-abcdef012345", read, notify, value = [0u8; 16])]
    st_list: [u8; 16],

    /// Command channel for ST3215 servos (6 bytes, see opcodes below).
    ///   [0x01, id, pos_lo, pos_hi, speed_lo, speed_hi]  -> MOVE
    ///   [0x02, id, enable, 0, 0, 0]                     -> TORQUE
    ///   [0x03, current_id, new_id, 0, 0, 0]             -> SET_ID
    ///   [0x04, id, 0, 0, 0, 0]                          -> PING
    ///   [0x05, id, 0, 0, 0, 0]                          -> READ (refreshes st_state)
    ///   [0x06, from, to, 0, 0, 0]                       -> RESCAN
    ///   [0x07, pos_lo, pos_hi, speed_lo, speed_hi, acc] -> MOVE_DISCOVERED
    ///   [0x08, id, 0, 0, 0, 0]                          -> CALIBRATE_CENTER
    ///   [0x09, id, speed_lo, speed_hi, acc, 0]          -> WHEEL
    ///   [0x0A, id, 0, 0, 0, 0]                          -> SERVO_MODE
    ///   [0x0B, id, 0, 0, 0, 0]                          -> MT_TRACK
    ///   [0x0C, id, decideg: i32le]                      -> MT_JOG (relative)
    ///   [0x0D, id, min0_max1, 0, 0, 0]                  -> MT_MARK
    ///   [0x0F, id, pct_x10: u16le, speed: u16le]        -> MT_GOTO_PCT
    ///   [0x10, id, decideg: i32le]                      -> MT_GOTO_ANGLE
    ///   [0x11, id, 0, 0, 0, 0]                          -> MT_STOP
    ///   [0x12, id, dir: i8, speed: u16le, 0]            -> MT_JOG_RUN
    ///   [0x13, id, 0, 0, 0, 0]                          -> MT_STATUS (pushes 0x02 telemetry frame)
    ///   [0x14, id, pct_x10: u16le, max_load: u16le]     -> MT_GRIP (0 load = default)
    #[characteristic(uuid = "e3910012-4567-4321-abcd-abcdef012345", write, write_without_response, value = [0u8; 6])]
    st_cmd: [u8; 6],

    /// Last-read ST3215 state: [id, err, pos_lo, pos_hi, load_lo, load_hi, voltage, temp, torque].
    /// Torque is 0 (off), 1 (on), or 0xFF (unknown).
    /// Read-only (no notify); refresh on demand via st_cmd op 0x05 then read.
    #[characteristic(uuid = "e3910013-4567-4321-abcd-abcdef012345", read, value = [0, 0xFF, 0, 0, 0, 0, 0, 0, 0xFF])]
    st_state: [u8; 9],

    /// Telemetry push channel. Typed frames:
    ///   [0x01, count, (id, pos_lo, pos_hi) * count]  live positions (count <= 5)
    ///   [0x02, id, flags, cum: i32le, angle_decideg: i32le, pct_x10: i16le,
    ///    total_decideg: i32le, load: i16le]          multi-turn axis status
    /// flags: bit0 tracked, bit1 has_min, bit2 has_max, bit3 has_zero,
    ///        bit4 moving, bit5 grip contact, bit7 error.
    ///   [0x03, state: 9 bytes, padding: 10 bytes]    torque/state readback
    #[characteristic(uuid = "e3910014-4567-4321-abcd-abcdef012345", read, notify, value = [0u8; 20])]
    st_telemetry: [u8; 20],
}

/// Default move parameters for BLE commands that omit speed/acc.
const BLE_DEFAULT_ACC: u8 = 50;

/// Interval between live position polls pushed on the telemetry channel.
const TELEM_POLL_MS: u64 = 150;
/// Minimum tick change before a servo position is re-pushed.
const TELEM_POS_EPSILON: i32 = 4;
/// Positions per 0x01 frame: 2 header bytes + 5 * 3 = 17 <= 20.
const TELEM_MAX_PER_FRAME: usize = 5;
/// Push every position every N polls so late subscribers resync.
const TELEM_RESYNC_TICKS: u32 = 20;

/// Snapshot the shared servo list into a 16-byte buffer (zero-padded).
async fn snapshot_list() -> [u8; 16] {
    let mut out = [0u8; 16];
    if let Some(list) = SHARED_LIST.try_get() {
        let g = list.lock().await;
        for (i, id) in g.iter().take(MAX_SERVOS).enumerate() {
            out[i] = *id;
        }
    }
    out
}

/// Re-scan the ST3215 bus and return the fresh shared list snapshot.
async fn rescan_list(from: u8, to: u8) -> [u8; 16] {
    let Some(bus) = SHARED_BUS.try_get() else {
        return snapshot_list().await;
    };
    let Some(list) = SHARED_LIST.try_get() else {
        return snapshot_list().await;
    };

    let mut bus_guard = bus.lock().await;
    let mut list_guard = list.lock().await;
    bus_guard.scan(from, to, &mut list_guard).await;

    let mut out = [0u8; 16];
    for (i, id) in list_guard.iter().take(MAX_SERVOS).enumerate() {
        out[i] = *id;
    }
    out
}

/// Build a sync-write move for every currently discovered ST3215 servo.
async fn move_discovered(pos: u16, speed: u16, acc: u8) {
    let Some(list) = SHARED_LIST.try_get() else {
        return;
    };

    let list_guard = list.lock().await;
    let mut moves = [(0u8, 0u16); MAX_SERVOS];
    let mut count = 0u8;
    for id in list_guard.iter().take(MAX_SERVOS) {
        moves[count as usize] = (*id, pos);
        count += 1;
    }
    drop(list_guard);

    if count == 0 {
        println!("[BLE] st_cmd: no discovered servos to move");
        return;
    }

    send_command(Command::St3215MoveAll {
        count,
        moves,
        speed,
        acc,
    });
}

/// Run the BLE host stack background task
async fn ble_runner<C: Controller, P: PacketPool>(mut runner: Runner<'_, C, P>) {
    let _ = runner.run().await;
}

/// Read state and torque under the same bus lock. Unknown torque never means off.
async fn read_st_state(id: u8) -> [u8; 9] {
    let Some(bus) = SHARED_BUS.try_get() else {
        return [id, 0xFF, 0, 0, 0, 0, 0, 0, 0xFF];
    };
    let mut g = bus.lock().await;
    match g.read_state(id).await {
        Ok(st) => {
            let torque = g
                .read_torque_enabled(id)
                .await
                .map(u8::from)
                .unwrap_or(0xFF);
            let pos = st.pos as u16;
            let load = st.load as u16;
            [
                id,
                0,
                pos as u8,
                (pos >> 8) as u8,
                load as u8,
                (load >> 8) as u8,
                st.voltage,
                st.temp,
                torque,
            ]
        }
        Err(_) => [id, 0xFF, 0, 0, 0, 0, 0, 0, 0xFF],
    }
}

/// Read state of `id` from the bus and push it into the st_state characteristic.
async fn refresh_st_state<P: PacketPool>(
    server: &Server<'_>,
    _conn: &GattConnection<'_, '_, P>,
    id: u8,
) {
    let payload = read_st_state(id).await;
    let _ = server.motor_control.st_state.set(server, &payload);
}

/// Pack an axis status into a 0x02 telemetry frame.
fn pack_axis_status(st: &AxisStatus) -> [u8; 20] {
    let mut f = [0u8; 20];
    f[0] = 0x02;
    f[1] = st.id;
    let mut flags = 1u8;
    if st.min.is_some() {
        flags |= 1 << 1;
    }
    if st.max.is_some() {
        flags |= 1 << 2;
    }
    if st.zero.is_some() {
        flags |= 1 << 3;
    }
    if st.moving {
        flags |= 1 << 4;
    }
    if st.contact {
        flags |= 1 << 5;
    }
    f[2] = flags;
    f[3..7].copy_from_slice(&st.cumulative.to_le_bytes());
    f[7..11].copy_from_slice(&st.angle_decideg.unwrap_or(0).to_le_bytes());
    let pct = st.pct_x10.unwrap_or(0).clamp(i16::MIN as i32, i16::MAX as i32) as i16;
    f[11..13].copy_from_slice(&pct.to_le_bytes());
    f[13..17].copy_from_slice(&st.total_decideg.to_le_bytes());
    f[17..19].copy_from_slice(&st.load.to_le_bytes());
    f
}

/// Refresh multi-turn status for `id` and push it as a 0x02 telemetry frame.
async fn push_axis_status<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    id: u8,
) {
    let frame = match crate::multiturn::axis_status(id, true).await {
        Ok(st) => pack_axis_status(&st),
        Err(_) => {
            let mut f = [0u8; 20];
            f[0] = 0x02;
            f[1] = id;
            f[2] = 1 << 7;
            f
        }
    };
    let _ = server.motor_control.st_telemetry.notify(conn, &frame).await;
}

/// Poll discovered servo positions and push change-filtered 0x01 frames
/// while a connection is up. Runs selected against the GATT event loop.
async fn telemetry_task<P: PacketPool>(server: &Server<'_>, conn: &GattConnection<'_, '_, P>) {
    let mut last_sent: [(u8, u16); MAX_SERVOS] = [(0, 0); MAX_SERVOS];
    let mut last_torque: [(u8, u8, u8); MAX_SERVOS] = [(0, 0, 0); MAX_SERVOS];
    let mut last_list: Option<[u8; 16]> = None;
    let mut ticks: u32 = 0;
    loop {
        Timer::after(Duration::from_millis(TELEM_POLL_MS)).await;
        ticks = ticks.wrapping_add(1);
        let force = ticks % TELEM_RESYNC_TICKS == 0;

        let ids = snapshot_list().await;
        if force || last_list != Some(ids) {
            let _ = server.motor_control.st_list.set(server, &ids);
            if server.motor_control.st_list.notify(conn, &ids).await.is_ok() {
                last_list = Some(ids);
            }
        }
        let mut changed: heapless::Vec<(u8, u16), MAX_SERVOS> = heapless::Vec::new();
        for &id in ids.iter().filter(|&&id| id != 0) {
            let state = read_st_state(id).await;
            let torque_changed = !last_torque.contains(&(id, state[1], state[8]));
            if force || torque_changed {
                let mut frame = [0u8; 20];
                frame[0] = 0x03;
                frame[1..10].copy_from_slice(&state);
                if server
                    .motor_control
                    .st_telemetry
                    .notify(conn, &frame)
                    .await
                    .is_ok()
                {
                    if let Some(slot) = last_torque.iter_mut().find(|s| s.0 == id || s.0 == 0) {
                        *slot = (id, state[1], state[8]);
                    }
                }
            }
            if state[1] == 0xFF {
                continue;
            }
            let pos = i16::from_le_bytes([state[2], state[3]]).max(0) as u16;
            let moved = match last_sent.iter().find(|s| s.0 == id) {
                Some(s) => (pos as i32 - s.1 as i32).abs() >= TELEM_POS_EPSILON,
                None => true,
            };
            if force || moved {
                let _ = changed.push((id, pos));
                if let Some(s) = last_sent.iter_mut().find(|s| s.0 == id) {
                    s.1 = pos;
                } else if let Some(free) = last_sent.iter_mut().find(|s| s.0 == 0) {
                    *free = (id, pos);
                }
            }
        }

        for chunk in changed.chunks(TELEM_MAX_PER_FRAME) {
            let mut frame = [0u8; 20];
            frame[0] = 0x01;
            frame[1] = chunk.len() as u8;
            for (i, (id, pos)) in chunk.iter().enumerate() {
                let o = 2 + i * 3;
                frame[o] = *id;
                frame[o + 1] = *pos as u8;
                frame[o + 2] = (*pos >> 8) as u8;
            }
            // Fails until the client subscribes; the resync push covers that.
            let _ = server.motor_control.st_telemetry.notify(conn, &frame).await;
        }
    }
}

/// Handle GATT events (reads/writes) for a single connection
async fn gatt_events_task<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
) -> Result<(), Error> {
    let reason = loop {
        match conn.next().await {
            GattConnectionEvent::Disconnected { reason } => break reason,
            GattConnectionEvent::ConnectionParamsUpdated {
                conn_interval,
                peripheral_latency,
                supervision_timeout,
            } => {
                println!(
                    "[BLE] connection params updated: interval={:?} latency={} timeout={:?}",
                    conn_interval, peripheral_latency, supervision_timeout
                );
            }
            GattConnectionEvent::Gatt { event } => {
                match &event {
                    GattEvent::Write(write_event) => {
                        let handle = write_event.handle();
                        let data = write_event.data();
                        println!("[BLE] Write: handle={:?}, {} bytes", handle, data.len());

                        if handle == server.motor_control.motors.handle {
                            if data.len() >= MOTOR_COUNT {
                                let mut powers = [0i8; MOTOR_COUNT];
                                for i in 0..MOTOR_COUNT {
                                    powers[i] = data[i] as i8;
                                }
                                send_command(Command::MotorsAll(powers));
                            }
                        } else if handle == server.motor_control.wifi_config.handle {
                            if let Some(null_pos) = data.iter().position(|&b| b == 0) {
                                let ssid_bytes = &data[..null_pos];
                                let pass_bytes = &data[null_pos + 1..];
                                if let (Ok(ssid_str), Ok(pass_str)) = (
                                    core::str::from_utf8(ssid_bytes),
                                    core::str::from_utf8(pass_bytes),
                                ) {
                                    if !ssid_str.is_empty()
                                        && ssid_str.len() <= MAX_SSID_LEN
                                        && pass_str.len() <= MAX_PASSWORD_LEN
                                    {
                                        if let (Ok(ssid), Ok(password)) = (
                                            heapless::String::try_from(ssid_str),
                                            heapless::String::try_from(pass_str),
                                        ) {
                                            BLE_WIFI_CREDENTIALS.signal((ssid, password));
                                            println!("[BLE] WiFi credentials queued");
                                        }
                                    }
                                }
                            }
                        } else if handle == server.motor_control.st_cmd.handle {
                            handle_st_cmd(server, conn, data).await;
                        }
                    }
                    GattEvent::Read(read_event) => {
                        let handle = read_event.handle();
                        if handle == server.motor_control.battery.handle {
                            request_battery_sample(Duration::from_millis(100)).await;
                            let mv = BATTERY_MV.load(core::sync::atomic::Ordering::Relaxed);
                            let pct = BATTERY_PCT.load(core::sync::atomic::Ordering::Relaxed);
                            let _ = server
                                .motor_control
                                .battery
                                .set(server, &[pct, (mv >> 8) as u8, mv as u8]);
                        } else if handle == server.motor_control.st_list.handle {
                            let snap = snapshot_list().await;
                            let _ = server.motor_control.st_list.set(server, &snap);
                        }
                    }
                    other => {
                        println!(
                            "[BLE] Other GATT event: {:?}",
                            core::any::type_name_of_val(other)
                        );
                    }
                }
                match event.accept() {
                    Ok(reply) => reply.send().await,
                    Err(e) => println!("[BLE] reply error: {:?}", e),
                }
            }
            other => {
                println!(
                    "[BLE] Connection event: {:?}",
                    core::any::type_name_of_val(&other)
                );
            }
        }
    };
    println!("[BLE] disconnected: {:?}", reason);
    let sender = crate::display::DISPLAY_STATE.sender();
    crate::display::set_line1_override(&sender, "BLE: Disconnected");
    Ok(())
}

/// Dispatch a 6-byte ST3215 command frame written to the st_cmd characteristic.
async fn handle_st_cmd<P: PacketPool>(
    server: &Server<'_>,
    conn: &GattConnection<'_, '_, P>,
    data: &[u8],
) {
    if data.len() < 6 {
        println!("[BLE] st_cmd: short ({} bytes)", data.len());
        return;
    }
    let op = data[0];
    match op {
        0x01 => {
            // MOVE { id, pos_lo, pos_hi, speed_lo, speed_hi }
            let id = data[1];
            let pos = u16::from_le_bytes([data[2], data[3]]);
            let speed = u16::from_le_bytes([data[4], data[5]]);
            send_command(Command::St3215Move {
                id,
                pos,
                speed,
                acc: BLE_DEFAULT_ACC,
            });
        }
        0x02 => {
            send_command(Command::St3215Torque {
                id: data[1],
                enable: data[2] != 0,
            });
        }
        0x03 => {
            send_command(Command::St3215SetId {
                current: data[1],
                new: data[2],
            });
            // List will be re-pushed via notify after rescan completes; client
            // can also re-read st_list on its own.
        }
        0x04 => {
            send_command(Command::St3215Ping { id: data[1] });
        }
        0x05 => {
            refresh_st_state(server, conn, data[1]).await;
        }
        0x06 => {
            let from = if data[1] == 0 { 1 } else { data[1] };
            let to = if data[2] == 0 { 20 } else { data[2] };
            let snap = rescan_list(from, to).await;
            let _ = server.motor_control.st_list.set(server, &snap);
        }
        0x07 => {
            let pos = u16::from_le_bytes([data[1], data[2]]);
            let speed = u16::from_le_bytes([data[3], data[4]]);
            move_discovered(pos, speed, data[5]).await;
        }
        0x08 => {
            send_command(Command::St3215Center { id: data[1] });
        }
        0x09 => {
            let speed = i16::from_le_bytes([data[2], data[3]]);
            if !(-ST_MAX_WHEEL_SPEED..=ST_MAX_WHEEL_SPEED).contains(&speed) {
                println!("[BLE] st_cmd: wheel speed {} out of range", speed);
                return;
            }
            send_command(Command::St3215Wheel {
                id: data[1],
                speed,
                acc: data[4],
            });
        }
        0x0A => {
            send_command(Command::St3215ServoMode { id: data[1] });
        }
        // -- Multi-turn axis ops (see multiturn.rs) --
        0x0B => {
            let _ = request_motion(MotionCmd::Track { id: data[1] });
        }
        0x0C => {
            // JOG { id, decideg: i32le } relative multi-turn move
            let decideg = i32::from_le_bytes([data[2], data[3], data[4], data[5]]);
            let _ = request_motion(MotionCmd::Jog {
                id: data[1],
                ticks: decideg_to_ticks(decideg),
                speed: 0,
            });
        }
        0x0D => {
            let cmd = if data[2] == 0 {
                MotionCmd::MarkMin { id: data[1] }
            } else {
                MotionCmd::MarkMax { id: data[1] }
            };
            let _ = request_motion(cmd);
        }
        0x0F => {
            // GOTO_PCT { id, pct_x10: u16le, speed: u16le (0 = default) }
            let pct_x10 = u16::from_le_bytes([data[2], data[3]]).min(1000);
            let speed = u16::from_le_bytes([data[4], data[5]]);
            let _ = request_motion(MotionCmd::GotoPct {
                id: data[1],
                pct_x10,
                speed,
            });
        }
        0x10 => {
            // GOTO_ANGLE { id, decideg: i32le }
            let decideg = i32::from_le_bytes([data[2], data[3], data[4], data[5]]);
            let _ = request_motion(MotionCmd::GotoAngle {
                id: data[1],
                decideg,
                speed: 0,
            });
        }
        0x11 => {
            let _ = request_motion(MotionCmd::Stop { id: data[1] });
        }
        0x12 => {
            // JOG_RUN { id, dir: i8, speed: u16le (0 = default) }
            let dir = if data[2] as i8 >= 0 { 1 } else { -1 };
            let speed = u16::from_le_bytes([data[3], data[4]]);
            let _ = request_motion(MotionCmd::JogRun {
                id: data[1],
                dir,
                speed,
            });
        }
        0x13 => {
            push_axis_status(server, conn, data[1]).await;
        }
        0x14 => {
            // GRIP { id, pct_x10: u16le, max_load: u16le (0 = default) }
            let _ = request_motion(MotionCmd::Grip {
                id: data[1],
                pct_x10: u16::from_le_bytes([data[2], data[3]]).min(1000),
                max_load: u16::from_le_bytes([data[4], data[5]]),
                speed: 0,
            });
        }
        _ => println!("[BLE] st_cmd: unknown op 0x{:02X}", op),
    }
}

/// Create an advertiser and wait for a central to connect
async fn advertise<'values, 'server, C: Controller>(
    name: &'values str,
    peripheral: &mut Peripheral<'values, C, DefaultPacketPool>,
    server: &'server Server<'values>,
) -> Result<Option<GattConnection<'values, 'server, DefaultPacketPool>>, BleHostError<C::Error>> {
    // UUID e3910040-4567-4321-abcd-abcdef012345 in little-endian byte order
    const SERVICE_UUID: [u8; 16] = [
        0x45, 0x23, 0x01, 0xef, 0xcd, 0xab, 0xcd, 0xab, 0x21, 0x43, 0x67, 0x45, 0x40, 0x00, 0x91,
        0xe3,
    ];
    let mut advertiser_data = [0; 31];
    let len = AdStructure::encode_slice(
        &[
            AdStructure::Flags(LE_GENERAL_DISCOVERABLE | BR_EDR_NOT_SUPPORTED),
            AdStructure::CompleteLocalName(name.as_bytes()),
        ],
        &mut advertiser_data[..],
    )?;
    let mut scan_response = [0; 31];
    let scan_len = AdStructure::encode_slice(
        &[AdStructure::ServiceUuids128(&[SERVICE_UUID])],
        &mut scan_response[..],
    )?;
    let advertiser = peripheral
        .advertise(
            &AdvertisementParameters {
                timeout: Some(Duration::from_millis(500)),
                ..Default::default()
            },
            Advertisement::ConnectableScannableUndirected {
                adv_data: &advertiser_data[..len],
                scan_data: &scan_response[..scan_len],
            },
        )
        .await?;
    println!(
        "[BLE] advertising as '{}' ([Heap] {} bytes free)...",
        name,
        esp_alloc::HEAP.free()
    );
    let conn = match advertiser.accept().await {
        Ok(conn) => conn.with_attribute_server(server)?,
        Err(Error::Timeout) => return Ok(None),
        Err(e) => return Err(e.into()),
    };
    println!("[BLE] connection established");
    println!(
        "[BLE] after connection ([Heap] {} bytes free)",
        esp_alloc::HEAP.free()
    );
    let sender = crate::display::DISPLAY_STATE.sender();
    crate::display::set_line1_override(&sender, "BLE: Connected");
    Ok(Some(conn))
}

/// Main BLE task — runs advertising + GATT server forever
#[embassy_executor::task]
pub async fn ble_task(connector: BleConnector<'static>) {
    BLE_STOP_REQUEST.reset();
    BLE_STOPPED.reset();
    BLE_STOP_REQUESTED.store(false, Ordering::Relaxed);
    BLE_RUNNING.store(true, Ordering::Relaxed);

    {
        let controller: ExternalController<_, 20> = ExternalController::new(connector);

        let address = Address::random([0xff, 0x8f, 0x1a, 0x05, 0xe4, 0xfe]);
        println!("[BLE] address = {:?}", address);
        println!(
            "[BLE] task start ([Heap] {} bytes free)",
            esp_alloc::HEAP.free()
        );

        static RESOURCES: StaticCell<
            HostResources<DefaultPacketPool, CONNECTIONS_MAX, L2CAP_CHANNELS_MAX>,
        > = StaticCell::new();
        let resources = RESOURCES.init(HostResources::new());

        type MyStack = trouble_host::Stack<
            'static,
            ExternalController<BleConnector<'static>, 20>,
            DefaultPacketPool,
        >;
        let stack_ptr: *mut MyStack = Box::into_raw(Box::new(
            trouble_host::new(controller, resources).set_random_address(address),
        ));
        let stack: &'static MyStack = unsafe { &*stack_ptr };
        let Host {
            mut peripheral,
            runner,
            ..
        } = stack.build();

        static SERVER: StaticCell<Server<'static>> = StaticCell::new();
        let server = SERVER.init_with(|| {
            Server::new_with_config(GapConfig::Peripheral(PeripheralConfig {
                name: "ESP32 Motor",
                appearance: &appearance::UNKNOWN,
            }))
            .unwrap()
        });

        println!("[BLE] GATT server started (MOTOR_COUNT = {})", MOTOR_COUNT);
        println!(
            "[BLE] after GATT server init ([Heap] {} bytes free)",
            esp_alloc::HEAP.free()
        );

        let _ = select(ble_runner(runner), async {
            loop {
                if BLE_STOP_REQUESTED.load(Ordering::Relaxed) {
                    break;
                }

                match advertise("ESP32 Motor", &mut peripheral, server).await {
                    Ok(Some(conn)) => {
                        // Push the current list at connect time.
                        let snap = snapshot_list().await;
                        let _ = server.motor_control.st_list.set(server, &snap);
                        let _ = select(
                            gatt_events_task(server, &conn),
                            telemetry_task(server, &conn),
                        )
                        .await;
                    }
                    Ok(None) => {}
                    Err(e) => {
                        println!("[BLE] advertise error: {:?}", e);
                    }
                }
            }

            Timer::after(Duration::from_millis(250)).await;
        })
        .await;

        println!("[BLE] releasing host stack storage...");
        unsafe { dealloc(stack_ptr.cast(), Layout::new::<MyStack>()) };
        println!("[BLE] host stack storage released");
    }

    ble_deinit_for_switch();
    BLE_RUNNING.store(false, Ordering::Relaxed);
    BLE_STOP_REQUESTED.store(false, Ordering::Relaxed);
    BLE_STOPPED.signal(());
    println!(
        "[BLE] stopped ([Heap] {} bytes free)",
        esp_alloc::HEAP.free()
    );
}
