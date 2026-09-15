//! Software multi-turn axis tracking for ST3215 servos.
//!
//! Drives moves in closed-loop wheel mode while polling the encoder and
//! unwrapping 0..=4095 wraparounds into a cumulative `i32` tick count
//! (4096 ticks/rev), so travel can span many revolutions (lead screw,
//! parallel gripper, wide-range joints).
//!
//! Calibration is position-based: disable torque, move the mechanism by
//! hand, then `mark min` / `mark max` / `setzero` at the current physical
//! position. A background poll keeps the counter tracking while torque is
//! off. All state is RAM-only — re-home after reboot.
//!
//! Mappings:
//! - Percent: 0.0..=100.0% linearly between the min and max marks.
//! - Angle: signed degrees relative to the zero mark, clamped to marks.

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
    zero: Option<i32>,
    moving: bool,
}

const FREE_AXIS: Axis = Axis {
    id: 0,
    cumulative: 0,
    last_raw: 0,
    min: None,
    max: None,
    zero: None,
    moving: false,
};

static AXES: Mutex<CriticalSectionRawMutex, [Axis; MAX_SERVOS]> =
    Mutex::new([FREE_AXIS; MAX_SERVOS]);

/// Snapshot of one tracked axis for status reporting.
#[derive(Debug, Clone, Copy)]
pub struct AxisStatus {
    pub id: u8,
    pub cumulative: i32,
    /// Total travel from the tracking baseline, deci-degrees.
    pub total_decideg: i32,
    /// Angle relative to the zero mark, deci-degrees (needs `setzero`).
    pub angle_decideg: Option<i32>,
    /// Position between marks in tenths of a percent (needs both marks).
    pub pct_x10: Option<i32>,
    pub min: Option<i32>,
    pub max: Option<i32>,
    pub zero: Option<i32>,
    pub moving: bool,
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
        cumulative: a.cumulative,
        total_decideg: ticks_to_decideg(a.cumulative),
        angle_decideg: a.zero.map(|z| ticks_to_decideg(a.cumulative - z)),
        pct_x10,
        min: a.min,
        max: a.max,
        zero: a.zero,
        moving: a.moving,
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
    /// Angle move requires a zero mark.
    NoZero,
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
    SetZero { id: u8 },
    /// Relative move in encoder ticks (may span many revolutions).
    Jog { id: u8, ticks: i32, speed: u16 },
    /// Continuous jog until `Stop` or a travel limit. `dir`: +1 / -1.
    JogRun { id: u8, dir: i8, speed: u16 },
    /// Go to percent of marked travel, tenths of a percent (0..=1000).
    GotoPct { id: u8, pct_x10: u16, speed: u16 },
    /// Go to angle relative to zero mark, deci-degrees.
    GotoAngle { id: u8, decideg: i32, speed: u16 },
    Stop { id: u8 },
    /// Refresh and print status to the console.
    Status { id: u8 },
}

static MOTION: Channel<CriticalSectionRawMutex, MotionCmd, 4> = Channel::new();

/// Queue a motion command. Returns false if the queue is full.
pub fn request_motion(cmd: MotionCmd) -> bool {
    MOTION.try_send(cmd).is_ok()
}

// -- Tracking helpers ----------------------------------------------------------

fn wrap_delta(raw: u16, last: u16) -> i32 {
    ((raw as i32 - last as i32 + TICKS_PER_REV / 2).rem_euclid(TICKS_PER_REV)) - TICKS_PER_REV / 2
}

async fn read_raw(id: u8) -> Result<u16, AxisError> {
    let bus = SHARED_BUS.try_get().ok_or(AxisError::BusUnavailable)?;
    let mut guard = bus.lock().await;
    let state = guard.read_state(id).await.map_err(AxisError::Bus)?;
    Ok((state.pos as i32).rem_euclid(TICKS_PER_REV) as u16)
}

/// Start (or refresh) tracking of `id`. Reads the current position and
/// unwraps it against the last known raw value.
pub async fn axis_track(id: u8) -> Result<AxisStatus, AxisError> {
    let raw = read_raw(id).await?;
    let mut axes = AXES.lock().await;
    if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
        a.cumulative += wrap_delta(raw, a.last_raw);
        a.last_raw = raw;
        return Ok(status_of(a));
    }
    let Some(slot) = axes.iter_mut().find(|a| a.id == 0) else {
        return Err(AxisError::NoSlot);
    };
    *slot = Axis {
        id,
        last_raw: raw,
        ..FREE_AXIS
    };
    Ok(status_of(slot))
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

/// Mark the current physical position as the zero angle. Auto-tracks.
pub async fn axis_set_zero(id: u8) -> Result<AxisStatus, AxisError> {
    axis_track(id).await?;
    let mut axes = AXES.lock().await;
    let a = axes
        .iter_mut()
        .find(|a| a.id == id)
        .ok_or(AxisError::NotTracked)?;
    a.zero = Some(a.cumulative);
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
        let raw = {
            let mut guard = bus.lock().await;
            match guard.read_state(id).await {
                Ok(s) => (s.pos as i32).rem_euclid(TICKS_PER_REV) as u16,
                Err(_) => continue,
            }
        };
        let mut axes = AXES.lock().await;
        if let Some(a) = axes.iter_mut().find(|a| a.id == id) {
            a.cumulative += wrap_delta(raw, a.last_raw);
            a.last_raw = raw;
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
        "MT[{}] {}: cum={} total={}.{}deg angle={} pct={} min={:?} max={:?} zero={:?}{}",
        st.id,
        prefix,
        st.cumulative,
        st.total_decideg / 10,
        (st.total_decideg % 10).abs(),
        match st.angle_decideg {
            Some(d) => alloc::format!("{}.{}deg", d / 10, (d % 10).abs()),
            None => alloc::format!("-"),
        },
        match st.pct_x10 {
            Some(p) => alloc::format!("{}.{}%", p / 10, (p % 10).abs()),
            None => alloc::format!("-"),
        },
        st.min,
        st.max,
        st.zero,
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
        MotionCmd::SetZero { id } => {
            match axis_set_zero(id).await {
                Ok(st) => print_status("setzero", &st),
                Err(e) => print_err(id, "setzero", e),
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
            Ok(st) => run_move(id, Some(st.cumulative + ticks), 0, speed).await,
            Err(e) => {
                print_err(id, "jog", e);
                None
            }
        },
        MotionCmd::JogRun { id, dir, speed } => match axis_track(id).await {
            Ok(_) => run_move(id, None, dir, speed).await,
            Err(e) => {
                print_err(id, "jog run", e);
                None
            }
        },
        MotionCmd::GotoPct { id, pct_x10, speed } => match axis_track(id).await {
            Ok(_) => {
                let Some(a) = axis_snapshot(id).await else {
                    return None;
                };
                match (a.min, a.max) {
                    (Some(mn), Some(mx)) if mn != mx => {
                        let target =
                            (mn as i64 + (mx - mn) as i64 * pct_x10 as i64 / 1000) as i32;
                        run_move(id, Some(target), 0, speed).await
                    }
                    _ => {
                        print_err(id, "goto pct", AxisError::NoMarks);
                        None
                    }
                }
            }
            Err(e) => {
                print_err(id, "goto pct", e);
                None
            }
        },
        MotionCmd::GotoAngle { id, decideg, speed } => match axis_track(id).await {
            Ok(st) => match st.zero {
                Some(zero) => {
                    run_move(id, Some(zero + decideg_to_ticks(decideg)), 0, speed).await
                }
                None => {
                    print_err(id, "goto angle", AxisError::NoZero);
                    None
                }
            },
            Err(e) => {
                print_err(id, "goto angle", e);
                None
            }
        },
    }
}

/// Wheel-mode closed loop toward `target` cumulative ticks (or continuous in
/// `dir` when `target` is None). Ends by re-entering servo mode and holding
/// the final position. Returns any command that interrupted the move.
async fn run_move(id: u8, target: Option<i32>, dir: i8, speed: u16) -> Option<MotionCmd> {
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

    {
        let mut guard = bus.lock().await;
        let _ = guard.set_torque(id, true).await;
        if let Err(e) = guard.write_wheel_speed(id, 0, MOVE_ACC).await {
            println!("MT[{}] move: wheel mode error: {:?}", id, e);
            return None;
        }
    }
    set_moving(id, true).await;
    match target {
        Some(t) => println!("MT[{}] move -> {} ticks @ {}", id, t, speed),
        None => println!("MT[{}] jog {} @ {}", id, if dir >= 0 { "cw" } else { "ccw" }, speed),
    }

    let mut interrupt: Option<MotionCmd> = None;
    let mut stall = 0u32;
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
        let cum = axis_snapshot(id).await.map_or(last_cum, |a| a.cumulative);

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
        let _ = guard.write_goal_speed(id, 0).await;
    }
    Timer::after(Duration::from_millis(30)).await;
    poll_active().await;
    let hold_raw = axis_snapshot(id).await.map_or(0, |a| a.last_raw);
    {
        let mut guard = bus.lock().await;
        let _ = guard.set_servo_mode(id).await;
        let _ = guard.write_pos(id, hold_raw, HOLD_SPEED, HOLD_ACC).await;
    }
    set_moving(id, false).await;
    if let Ok(st) = axis_status(id, false).await {
        print_status("done", &st);
    }
    interrupt
}
