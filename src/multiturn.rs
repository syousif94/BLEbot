//! Software multi-turn axis tracking for ST3215 servos.
//!
//! Drives moves in closed-loop wheel mode while polling the encoder and
//! unwrapping 0..=4095 wraparounds into a cumulative `i32` tick count
//! (4096 ticks/rev), so travel can span many revolutions (lead screw,
//! parallel gripper, wide-range joints).
//!
//! Calibration is position-based: disable torque, move the mechanism by
//! hand, then `mark min` / `mark max` at the current physical
//! position. A background poll keeps the counter tracking while torque is
//! off. All state is RAM-only — re-home after reboot.
//!
//! Mappings:
//! - Percent: 0.0..=100.0% linearly between the min and max marks.
//! - Angle: signed degrees relative to hardware center, clamped to marks.
//!
//! Grippers: `Grip` moves toward a percent target like `GotoPct` but stops
//! once |load| stays above a threshold (jaws closed on an object), then
//! holds there with the servo torque limit capped at that threshold.
//! Convention: mark min = open, mark max = closed.

use embassy_futures::select::{Either, select};
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::mutex::Mutex;
use embassy_time::{Duration, Timer};
use esp_println::println;

use crate::st3215::{MAX_SERVOS, SHARED_BUS, St3215Error};

pub const TICKS_PER_REV: i32 = 4096;
pub const MT_DEFAULT_SPEED: u16 = 1000;
/// Cap so the encoder can't move a half-rev between 20 ms polls.
pub const MT_MAX_SPEED: u16 = 3000;

const MOVE_TOL: i32 = 8;
const CRAWL_SPEED: u16 = 60;
const MOVE_ACC: u8 = 50;
const HOLD_SPEED: u16 = 500;
const HOLD_ACC: u8 = 50;
const POLL_MS: u64 = 20;
const IDLE_POLL_MS: u64 = 100;
/// ~1.5 s of no measurable progress aborts a targeted move.
const STALL_ITERS: u32 = 75;

/// Load units: 0..=1000 = 0..100% of stall torque.
pub const GRIP_DEFAULT_LOAD: u16 = 300;
pub const GRIP_MIN_LOAD: u16 = 50;
pub const GRIP_DEFAULT_SPEED: u16 = 400;
/// Ignore the acceleration current spike right after the move starts.
const GRIP_SETTLE_ITERS: u32 = 10;
/// Consecutive over-threshold polls that count as contact.
const GRIP_CONTACT_ITERS: u32 = 3;

pub fn decideg_to_ticks(decideg: i32) -> i32 {
    ((decideg as i64 * TICKS_PER_REV as i64) / 3600) as i32
}

pub fn ticks_to_decideg(ticks: i32) -> i32 {
    ((ticks as i64 * 3600) / TICKS_PER_REV as i64) as i32
}

// -- State -------------------------------------------------------------------

#[derive(Debug, Clone, Copy)]
struct Axis {
    id: u8, // 0 = free slot
    cumulative: i32,
    last_raw: u16,
    min: Option<i32>,
    max: Option<i32>,
    moving: bool,
    load: i16,
    /// Last grip stopped on load/stall rather than reaching its target.
    contact: bool,
    /// Torque limit to restore once a grip hold is released.
    saved_torque_limit: Option<u16>,
}

const FREE_AXIS: Axis = Axis {
    id: 0,
    cumulative: 0,
    last_raw: 0,
    min: None,
    max: None,
    moving: false,
    load: 0,
    contact: false,
    saved_torque_limit: None,
};

fn centered_axis(id: u8, raw: u16) -> Axis {
    Axis {
        id,
        cumulative: raw as i32 - TICKS_PER_REV / 2,
        last_raw: raw,
        ..FREE_AXIS
    }
}

static AXES: Mutex<CriticalSectionRawMutex, [Axis; MAX_SERVOS]> =
    Mutex::new([FREE_AXIS; MAX_SERVOS]);

/// Snapshot of one tracked axis for status reporting.
#[derive(Debug, Clone, Copy)]
pub struct AxisStatus {
    pub id: u8,
    pub raw_position: u16,
    pub cumulative: i32,
    /// Signed displacement from hardware center, deci-degrees.
    pub total_decideg: i32,
    /// Angle relative to hardware center.
    pub angle_decideg: Option<i32>,
    /// Position between marks in tenths of a percent (needs both marks).
    pub pct_x10: Option<i32>,
    pub min: Option<i32>,
    pub max: Option<i32>,
    pub zero: Option<i32>,
    pub moving: bool,
    /// Signed present load, 0..=1000 magnitude.
    pub load: i16,
    pub contact: bool,
}

fn status_of(a: &Axis) -> AxisStatus {
    let pct_x10 = match (a.min, a.max) {
        (Some(mn), Some(mx)) if mn != mx => {
            Some(((a.cumulative - mn) as i64 * 1000 / (mx - mn) as i64) as i32)
        }
        _ => None,
    };
    AxisStatus {
        id: a.id,
        raw_position: a.last_raw,
        cumulative: a.cumulative,
        total_decideg: ticks_to_decideg(a.cumulative),
        angle_decideg: Some(ticks_to_decideg(a.cumulative)),
        pct_x10,
        min: a.min,
        max: a.max,
        zero: Some(0),
        moving: a.moving,
        load: a.load,
        contact: a.contact,
    }
}

#[derive(Debug, Clone, Copy)]
pub enum AxisError {
    /// All tracking slots in use.
    NoSlot,
    /// Axis not tracked yet.
    NotTracked,
    /// Percent move requires both min and max marks.
    NoMarks,
    BusUnavailable,
    Bus(St3215Error),
}

#[derive(Debug, Clone, Copy)]
pub enum Mark {
    Min,
    Max,
}

// -- Motion commands ----------------------------------------------------------

#[derive(Debug, Clone, Copy)]
pub enum MotionCmd {
    Track { id: u8 },
    MarkMin { id: u8 },
    MarkMax { id: u8 },
    /// Relative move in encoder ticks (may span many revolutions).
    Jog { id: u8, ticks: i32, speed: u16 },
    /// Continuous jog until `Stop` or a travel limit. `dir`: +1 / -1.
    JogRun { id: u8, dir: i8, speed: u16 },
    /// Go to percent of marked travel, tenths of a percent (0..=1000).
    GotoPct { id: u8, pct_x10: u16, speed: u16 },
    /// Go to angle relative to hardware center, deci-degrees.
    GotoAngle { id: u8, decideg: i32, speed: u16 },
    /// Like `GotoPct`, but stop and hold force-limited once |load| exceeds
    /// `max_load` (0..=1000; 0 = default).
    Grip { id: u8, pct_x10: u16, max_load: u16, speed: u16 },
    Stop { id: u8 },
    /// Refresh and print status to the console.
    Status { id: u8 },
}

static MOTION: Channel<CriticalSectionRawMutex, MotionCmd, 4> = Channel::new();

/// Queue a motion command. Returns false if the queue is full.
pub fn request_motion(cmd: MotionCmd) -> bool {
    if matches!(cmd, MotionCmd::Jog { ticks: 0, .. }) {
        return true;
    }
    MOTION.try_send(cmd).is_ok()
}

// -- Tracking helpers ----------------------------------------------------------

fn wrap_delta(raw: u16, last: u16) -> i32 {
    ((raw as i32 - last as i32 + TICKS_PER_REV / 2).rem_euclid(TICKS_PER_REV)) - TICKS_PER_REV / 2
}

/// Start (or refresh) tracking of `id`. Reads the current position and
/// unwraps it against the last known raw value.
pub async fn axis_track(id: u8) -> Result<AxisStatus, AxisError> {
    let bus = SHARED_BUS.try_get().ok_or(AxisError::BusUnavailable)?;
    let mut guard = bus.lock().await;
    let state = guard.read_state(id).await.map_err(AxisError::Bus)?;
    let raw = (state.pos as i32).rem_euclid(TICKS_PER_REV) as u16;
    let mut axes = AXES.lock().await;
    if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
        a.cumulative += wrap_delta(raw, a.last_raw);
        a.last_raw = raw;
        a.load = state.load;
        return Ok(status_of(a));
    }
    let Some(slot) = axes.iter_mut().find(|a| a.id == 0) else {
        return Err(AxisError::NoSlot);
    };
    *slot = centered_axis(id, raw);
    slot.load = state.load;
    Ok(status_of(slot))
}

pub async fn axis_center_calibrated(id: u8) {
    let mut axes = AXES.lock().await;
    if let Some(axis) = axes.iter_mut().find(|axis| axis.id == id) {
        *axis = centered_axis(id, (TICKS_PER_REV / 2) as u16);
    }
}

pub async fn axis_mode_changed(id: u8, position: i16) {
    let mut axes = AXES.lock().await;
    if let Some(axis) = axes.iter_mut().find(|axis| axis.id == id) {
        axis.last_raw = (position as i32).rem_euclid(TICKS_PER_REV) as u16;
    }
}

pub async fn axis_position_sample(id: u8, position: i16) {
    let raw = (position as i32).rem_euclid(TICKS_PER_REV) as u16;
    let mut axes = AXES.lock().await;
    if let Some(axis) = axes.iter_mut().find(|axis| axis.id == id) {
        axis.cumulative += wrap_delta(raw, axis.last_raw);
        axis.last_raw = raw;
    }
}

/// Mark the current physical position as the min or max travel endpoint.
/// Auto-starts tracking if needed.
pub async fn axis_mark(id: u8, which: Mark) -> Result<AxisStatus, AxisError> {
    axis_track(id).await?;
    let mut axes = AXES.lock().await;
    let a = axes
        .iter_mut()
        .find(|a| a.id == id)
        .ok_or(AxisError::NotTracked)?;
    match which {
        Mark::Min => a.min = Some(a.cumulative),
        Mark::Max => a.max = Some(a.cumulative),
    }
    Ok(status_of(a))
}

/// Current status. `refresh` polls the encoder first (auto-tracks).
pub async fn axis_status(id: u8, refresh: bool) -> Result<AxisStatus, AxisError> {
    if refresh {
        return axis_track(id).await;
    }
    let axes = AXES.lock().await;
    axes.iter()
        .find(|a| a.id == id)
        .map(status_of)
        .ok_or(AxisError::NotTracked)
}

async fn axis_snapshot(id: u8) -> Option<Axis> {
    AXES.lock().await.iter().find(|a| a.id == id).copied()
}

async fn set_moving(id: u8, moving: bool) {
    let mut axes = AXES.lock().await;
    if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
        a.moving = moving;
    }
}

/// Poll every tracked axis once and fold the reading into its counter.
/// Never holds the axes lock across a bus transaction.
async fn poll_active() {
    let Some(bus) = SHARED_BUS.try_get() else {
        return;
    };
    let mut ids: heapless::Vec<u8, MAX_SERVOS> = heapless::Vec::new();
    {
        let axes = AXES.lock().await;
        for a in axes.iter().filter(|a| a.id != 0) {
            let _ = ids.push(a.id);
        }
    }
    for id in ids {
        let mut guard = bus.lock().await;
        let Ok(s) = guard.read_state(id).await else {
            continue;
        };
        let raw = (s.pos as i32).rem_euclid(TICKS_PER_REV) as u16;
        let mut axes = AXES.lock().await;
        if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
            a.cumulative += wrap_delta(raw, a.last_raw);
            a.last_raw = raw;
            a.load = s.load;
        }
    }
}

/// Travel bounds ordered (lo, hi); single marks act as one-sided bounds.
async fn limits_of(id: u8) -> (Option<i32>, Option<i32>) {
    let Some(a) = axis_snapshot(id).await else {
        return (None, None);
    };
    match (a.min, a.max) {
        (Some(mn), Some(mx)) => (Some(mn.min(mx)), Some(mn.max(mx))),
        other => other,
    }
}

// -- Motion task ----------------------------------------------------------------

fn print_status(prefix: &str, st: &AxisStatus) {
    println!(
        "MT[{}] {}: raw={} cum={} total={}{}.{}deg angle={} pct={} min={:?} max={:?} zero={:?} load={}{}{}",
        st.id,
        prefix,
        st.raw_position,
        st.cumulative,
        if st.total_decideg < 0 { "-" } else { "" },
        st.total_decideg.unsigned_abs() / 10,
        st.total_decideg.unsigned_abs() % 10,
        match st.angle_decideg {
            Some(angle) => alloc::format!(
                "{}{}.{}deg",
                if angle < 0 { "-" } else { "" },
                angle.unsigned_abs() / 10,
                angle.unsigned_abs() % 10,
            ),
            None => alloc::format!("-"),
        },
        match st.pct_x10 {
            Some(p) => alloc::format!("{}.{}%", p / 10, (p % 10).abs()),
            None => alloc::format!("-"),
        },
        st.min,
        st.max,
        st.zero,
        st.load,
        if st.contact { " (contact)" } else { "" },
        if st.moving { " (moving)" } else { "" },
    );
}

fn print_err(id: u8, what: &str, e: AxisError) {
    println!("MT[{}] {} error: {:?}", id, what, e);
}

#[embassy_executor::task]
pub async fn motion_task() {
    let mut pending: Option<MotionCmd> = None;
    loop {
        let cmd = match pending.take() {
            Some(c) => Some(c),
            None => {
                match select(
                    MOTION.receive(),
                    Timer::after(Duration::from_millis(IDLE_POLL_MS)),
                )
                .await
                {
                    Either::First(c) => Some(c),
                    Either::Second(()) => None,
                }
            }
        };
        match cmd {
            Some(c) => pending = process_cmd(c).await,
            None => poll_active().await,
        }
    }
}

/// Handle one command; returns a command that interrupted an active move.
async fn process_cmd(cmd: MotionCmd) -> Option<MotionCmd> {
    match cmd {
        MotionCmd::Track { id } => {
            match axis_track(id).await {
                Ok(st) => print_status("track", &st),
                Err(e) => print_err(id, "track", e),
            }
            None
        }
        MotionCmd::MarkMin { id } => {
            match axis_mark(id, Mark::Min).await {
                Ok(st) => print_status("mark min", &st),
                Err(e) => print_err(id, "mark min", e),
            }
            None
        }
        MotionCmd::MarkMax { id } => {
            match axis_mark(id, Mark::Max).await {
                Ok(st) => print_status("mark max", &st),
                Err(e) => print_err(id, "mark max", e),
            }
            None
        }
        MotionCmd::Status { id } => {
            match axis_status(id, true).await {
                Ok(st) => print_status("status", &st),
                Err(e) => print_err(id, "status", e),
            }
            None
        }
        // Stop with no active move: nothing to do.
        MotionCmd::Stop { .. } => None,
        MotionCmd::Jog { id, ticks, speed } => match axis_track(id).await {
            Ok(st) => run_move(id, Some(st.cumulative + ticks), 0, speed, None).await,
            Err(e) => {
                print_err(id, "jog", e);
                None
            }
        },
        MotionCmd::JogRun { id, dir, speed } => match axis_track(id).await {
            Ok(_) => run_move(id, None, dir, speed, None).await,
            Err(e) => {
                print_err(id, "jog run", e);
                None
            }
        },
        MotionCmd::GotoPct { id, pct_x10, speed } => match pct_target(id, pct_x10, "goto pct").await {
            Some(target) => run_move(id, Some(target), 0, speed, None).await,
            None => None,
        },
        MotionCmd::Grip { id, pct_x10, max_load, speed } => {
            match pct_target(id, pct_x10, "grip").await {
                Some(target) => {
                    let load = if max_load == 0 { GRIP_DEFAULT_LOAD } else { max_load };
                    let speed = if speed == 0 { GRIP_DEFAULT_SPEED } else { speed };
                    run_move(id, Some(target), 0, speed, Some(load.clamp(GRIP_MIN_LOAD, 1000)))
                        .await
                }
                None => None,
            }
        }
        MotionCmd::GotoAngle { id, decideg, speed } => match axis_track(id).await {
            Ok(_) => run_move(id, Some(decideg_to_ticks(decideg)), 0, speed, None).await,
            Err(e) => {
                print_err(id, "goto angle", e);
                None
            }
        },
    }
}

/// Cumulative tick target for a percent of marked travel.
async fn pct_target(id: u8, pct_x10: u16, what: &str) -> Option<i32> {
    if let Err(e) = axis_track(id).await {
        print_err(id, what, e);
        return None;
    }
    match axis_snapshot(id).await.map(|a| (a.min, a.max)) {
        Some((Some(mn), Some(mx))) if mn != mx => {
            Some((mn as i64 + (mx - mn) as i64 * pct_x10.min(1000) as i64 / 1000) as i32)
        }
        _ => {
            print_err(id, what, AxisError::NoMarks);
            None
        }
    }
}

/// Wheel-mode closed loop toward `target` cumulative ticks (or continuous in
/// `dir` when `target` is None). Ends by re-entering servo mode and holding
/// the final position. With `grip_load`, stops early on sustained load and
/// caps the hold torque at that load. Returns any command that interrupted
/// the move.
async fn run_move(
    id: u8,
    target: Option<i32>,
    dir: i8,
    speed: u16,
    grip_load: Option<u16>,
) -> Option<MotionCmd> {
    let speed = if speed == 0 { MT_DEFAULT_SPEED } else { speed }.clamp(CRAWL_SPEED, MT_MAX_SPEED);
    let Some(bus) = SHARED_BUS.try_get() else {
        println!("MT[{}] move: bus unavailable", id);
        return None;
    };

    let (lo, hi) = limits_of(id).await;
    let clamp = |t: i32| {
        let t = lo.map_or(t, |l| t.max(l));
        hi.map_or(t, |h| t.min(h))
    };
    // Continuous jog runs to the limit in that direction, or unbounded.
    let target = match target {
        Some(t) => Some(clamp(t)),
        None if dir >= 0 => hi,
        None => lo,
    };

    if let Ok(state) = axis_status(id, false).await {
        print_status("before wheel mode", &state);
    }
    let saved_limit = {
        let mut axes = AXES.lock().await;
        axes.iter_mut().find(|a| a.id == id).and_then(|a| {
            a.contact = false;
            a.saved_torque_limit.take()
        })
    };
    {
        let mut guard = bus.lock().await;
        // Release a previous grip's force cap before driving again.
        if let Some(limit) = saved_limit
            && let Err(e) = guard.write_torque_limit(id, limit).await
        {
            println!("MT[{}] move: torque limit restore error: {:?}", id, e);
        }
        if let Err(e) = guard.write_wheel_speed(id, 0, MOVE_ACC).await {
            println!("MT[{}] move: wheel mode error: {:?}", id, e);
            return None;
        }
        if let Err(e) = guard.set_torque(id, true).await {
            println!("MT[{}] move: torque error: {:?}", id, e);
            return None;
        }
    }
    set_moving(id, true).await;
    match axis_track(id).await {
        Ok(state) => print_status("wheel mode", &state),
        Err(error) => print_err(id, "wheel mode position", error),
    }
    match target {
        Some(t) => println!("MT[{}] move -> {} ticks @ {}", id, t, speed),
        None => println!("MT[{}] jog {} @ {}", id, if dir >= 0 { "cw" } else { "ccw" }, speed),
    }
    if let Some(load) = grip_load {
        println!("MT[{}] grip: stop at load {}", id, load);
    }

    let mut interrupt: Option<MotionCmd> = None;
    let mut stall = 0u32;
    let mut iters = 0u32;
    let mut over_load = 0u32;
    let mut contact = false;
    let mut last_cum = axis_snapshot(id).await.map_or(0, |a| a.cumulative);
    loop {
        if let Ok(c) = MOTION.try_receive() {
            match c {
                MotionCmd::Stop { id: sid } if sid == id => break,
                other => {
                    interrupt = Some(other);
                    break;
                }
            }
        }

        poll_active().await;
        let (cum, load) = axis_snapshot(id)
            .await
            .map_or((last_cum, 0), |a| (a.cumulative, a.load));
        iters += 1;

        if let Some(max_load) = grip_load
            && iters > GRIP_SETTLE_ITERS
        {
            if load.unsigned_abs() >= max_load {
                over_load += 1;
                if over_load >= GRIP_CONTACT_ITERS {
                    println!("MT[{}] grip: contact at load {}", id, load);
                    contact = true;
                    break;
                }
            } else {
                over_load = 0;
            }
        }

        let cmd_speed: i16 = match target {
            Some(t) => {
                let err = t - cum;
                if err.abs() <= MOVE_TOL {
                    break;
                }
                // Linear deceleration ramp near the target.
                let mag = err
                    .abs()
                    .saturating_mul(4)
                    .clamp(CRAWL_SPEED as i32, speed as i32) as i16;
                if err >= 0 { mag } else { -mag }
            }
            None if dir >= 0 => speed as i16,
            None => -(speed as i16),
        };
        {
            let mut guard = bus.lock().await;
            if guard.write_goal_speed(id, cmd_speed).await.is_err() {
                println!("MT[{}] move: speed write failed, stopping", id);
                break;
            }
        }

        if target.is_some() {
            if (cum - last_cum).abs() < 2 {
                stall += 1;
                if stall > STALL_ITERS {
                    println!("MT[{}] move: stalled, aborting", id);
                    contact = grip_load.is_some();
                    break;
                }
            } else {
                stall = 0;
            }
        }
        last_cum = cum;
        Timer::after(Duration::from_millis(POLL_MS)).await;
    }

    // Stop, settle, then hold in position mode (wheel mode at speed 0
    // does not actively hold — matters for grippers under load).
    {
        let mut guard = bus.lock().await;
        if let Err(e) = guard.write_goal_speed(id, 0).await {
            println!("MT[{}] move: stop error: {:?}", id, e);
        }
    }
    Timer::after(Duration::from_millis(30)).await;
    poll_active().await;
    if let Ok(state) = axis_status(id, false).await {
        print_status("before position hold", &state);
    }
    {
        let mut guard = bus.lock().await;
        if contact && let Some(max_load) = grip_load {
            match guard.read_torque_limit(id).await {
                Ok(prev) => match guard.write_torque_limit(id, max_load).await {
                    Ok(()) => {
                        let mut axes = AXES.lock().await;
                        if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
                            a.saved_torque_limit = Some(prev);
                        }
                    }
                    Err(e) => println!("MT[{}] grip: torque limit error: {:?}", id, e),
                },
                Err(e) => println!("MT[{}] grip: torque limit read error: {:?}", id, e),
            }
        }
        if let Err(e) = guard.hold_current_position(id, HOLD_SPEED, HOLD_ACC).await {
            println!("MT[{}] move: hold error: {:?}", id, e);
        }
    }
    poll_active().await;
    {
        let mut axes = AXES.lock().await;
        if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
            a.contact = contact;
            a.moving = false;
        }
    }
    if let Ok(st) = axis_status(id, false).await {
        print_status("done", &st);
    }
    interrupt
}
