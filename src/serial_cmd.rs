//! Serial console command interface.
//!
//! Grammar:
//!   m <power>                       — set ALL motors to power
//!   ma <power> | mb <power>         — set Motor A / B (-100..=100)
//!   mc <power> | md <power>         — Motor C / D (four_motor only)
//!   motor <a|b|c|d> <power>         — verbose form
//!   st list                        — print discovered servo IDs
//!   st scan [from to]              — re-scan the bus
//!   st all <id>=<pos> ...          — atomic sync_write move
//!     [speed <s>] [acc <a>]
//!   st <id> pos <v>                — move servo to pos 0..=4095
//!     [speed <s>] [acc <a>]         (alias: st <id> p <v>)
//!   st <id> torque <0|1>           — enable/disable torque (alias t)
//!   st <id> center                 — calibrate current position as center (2048)
//!   st <id> wheel <speed>          — continuous rotation signed speed
//!     [acc <a>]                     (speed -4095..=4095, 0 stops)
//!   st <id> servo                  — switch back to position-control mode
//!   st <id> setid <new>            — change servo ID (auto-rescans)
//!   st <id> ping                   — ping a single servo
//!   st <id> state                  — read pos/speed/load/V/T/torque
//!   st monitor <from> [to]         — poll servos and print property
//!                                    changes until 'x' is pressed
//!   st <id> track                  — start multi-turn tracking at current pos
//!   st <id> jog <±deg> [speed <s>] — relative multi-turn move (e.g. jog -720)
//!   st <id> jog cw|ccw [speed <s>] — continuous jog until mstop / limit
//!   st <id> mark min|max           — set travel endpoint at current position
//!   st <id> goto <pct> [speed <s>] — go to 0..=100% of marked travel
//!   st <id> grip [pct] [load <l>] [speed <s>]
//!                                  — move toward pct (default 100 = max mark),
//!                                    stop + hold when |load| >= l (0..=1000)
//!   st <id> angle <±deg> [speed]   — go to angle relative to center
//!   st <id> mstop                  — abort multi-turn move
//!   st <id> mstat                  — print multi-turn status
//!   wifi <ssid> <password>         — save WiFi credentials
//!   wi | ble                       — switch radio preference / WiFi link

use embassy_time::{Duration, Timer};
use esp_hal::Blocking;
use esp_hal::uart::Uart;
use esp_println::println;

use crate::ble::BLE_WIFI_CREDENTIALS;
use crate::commands::{Command, MOTOR_COUNT, MotorId, send_command};
use crate::multiturn::{self, MotionCmd, request_motion};
use crate::st3215::{MAX_SERVOS, SHARED_BUS, ServoState};
use crate::wifi_config::{MAX_PASSWORD_LEN, MAX_SSID_LEN, RADIO_MODE_REQUEST, RadioMode};

const ST_DEFAULT_SPEED: u16 = 1500;
const ST_DEFAULT_ACC: u8 = 50;
const ST_MAX_POS: u16 = 4095;
const ST_MAX_WHEEL_SPEED: i16 = 4095;

/// Monitor deadbands keep resting-servo jitter off the console.
const MON_POS_EPS: i32 = 2;
const MON_SPEED_EPS: i32 = 5;
const MON_LOAD_EPS: i32 = 10;
const MON_POLL_MS: u64 = 100;

/// Request to enter serial monitor mode, returned by the parser so the
/// serial task (which owns UART RX) can run it and watch for 'x'.
pub struct MonitorRequest {
    pub from: u8,
    pub to: u8,
}

fn parse_motor_token(input: &str) -> Option<(char, i8)> {
    let input = input.trim();
    if let Some(rest) = input.strip_prefix("m ") {
        if let Ok(power) = rest.trim().parse::<i8>() {
            if (-100..=100).contains(&power) {
                return Some(('*', power));
            }
        }
    }
    #[cfg(feature = "four_motor")]
    let motor_prefixes: &[(&str, char)] = &[("ma ", 'a'), ("mb ", 'b'), ("mc ", 'c'), ("md ", 'd')];
    #[cfg(feature = "two_motor")]
    let motor_prefixes: &[(&str, char)] = &[("ma ", 'a'), ("mb ", 'b')];
    for &(prefix, motor_id) in motor_prefixes {
        if let Some(rest) = input.strip_prefix(prefix) {
            if let Ok(power) = rest.trim().parse::<i8>() {
                if (-100..=100).contains(&power) {
                    return Some((motor_id, power));
                }
            }
        }
    }
    if let Some(rest) = input.strip_prefix("motor ") {
        let rest = rest.trim();
        #[cfg(feature = "four_motor")]
        let inner: &[(&str, char)] = &[("a ", 'a'), ("b ", 'b'), ("c ", 'c'), ("d ", 'd')];
        #[cfg(feature = "two_motor")]
        let inner: &[(&str, char)] = &[("a ", 'a'), ("b ", 'b')];
        for &(prefix, motor_id) in inner {
            if let Some(power_str) = rest.strip_prefix(prefix) {
                if let Ok(power) = power_str.trim().parse::<i8>() {
                    if (-100..=100).contains(&power) {
                        return Some((motor_id, power));
                    }
                }
            }
        }
    }
    None
}

/// Tokenize on whitespace, max 32 tokens.
fn tokens(input: &str) -> heapless::Vec<&str, 32> {
    let mut v: heapless::Vec<&str, 32> = heapless::Vec::new();
    for tok in input.split_whitespace() {
        if v.push(tok).is_err() {
            break;
        }
    }
    v
}

fn round_f32(v: f32) -> i32 {
    if v >= 0.0 { (v + 0.5) as i32 } else { (v - 0.5) as i32 }
}

/// Parse an optional trailing `speed <v>` pair; 0 means "use default".
fn parse_mt_speed(toks: &[&str], from: usize) -> u16 {
    let mut i = from;
    while i < toks.len() {
        if toks[i] == "speed" {
            if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                return v;
            }
        }
        i += 1;
    }
    0
}

fn queue_motion(cmd: MotionCmd) {
    if request_motion(cmd) {
        println!("Serial: queued {:?}", cmd);
    } else {
        println!("Serial: motion queue full, dropped {:?}", cmd);
    }
}

/// Parse `st monitor <from> [to]`. Returns Some only for a valid request;
/// invalid forms fall through to parse_st for the usage message.
fn parse_monitor(cmd: &str) -> Option<MonitorRequest> {
    let rest = cmd.trim().strip_prefix("st")?.trim();
    let toks = tokens(rest);
    if toks.first() != Some(&"monitor") {
        return None;
    }
    let from = toks.get(1).and_then(|s| s.parse::<u8>().ok())?;
    if !(1..=253).contains(&from) {
        return None;
    }
    let to = toks
        .get(2)
        .and_then(|s| s.parse::<u8>().ok())
        .unwrap_or(from)
        .clamp(from, 253);
    let capped = to.min(from.saturating_add(MAX_SERVOS as u8 - 1));
    if capped < to {
        println!("Monitor: range capped to {} ids ({}..={})", MAX_SERVOS, from, capped);
    }
    Some(MonitorRequest { from, to: capped })
}

/// Poll servos `from..=to` and print a line per changed property.
/// Runs in the serial task so it can consume 'x' to stop.
async fn run_monitor(uart: &mut Uart<'static, Blocking>, from: u8, to: u8) {
    println!("Monitoring ST3215 ids {}..={} (press x to stop)", from, to);
    let mut last: [Option<ServoState>; MAX_SERVOS] = [None; MAX_SERVOS];
    let mut down_logged = [false; MAX_SERVOS];
    let mut read_buf = [0u8; 1];

    'outer: loop {
        while uart.read_ready() {
            match uart.read(&mut read_buf) {
                Ok(1) if matches!(read_buf[0], b'x' | b'X') => break 'outer,
                Ok(_) => {}
                Err(_) => break,
            }
        }

        let Some(bus) = SHARED_BUS.try_get() else {
            println!("Monitor: ST3215 bus unavailable");
            return;
        };

        for i in 0..=(to - from) as usize {
            let id = from + i as u8;
            // Lock per read so motor/HTTP/BLE commands interleave freely.
            let res = {
                let mut g = bus.lock().await;
                g.read_state(id).await
            };
            match res {
                Ok(s) => {
                    down_logged[i] = false;
                    match last[i] {
                        None => {
                            println!(
                                "ST3215[{}] pos={} speed={} load={} voltage={}.{}V temp={}C",
                                id,
                                s.pos,
                                s.speed,
                                s.load,
                                s.voltage / 10,
                                s.voltage % 10,
                                s.temp
                            );
                            last[i] = Some(s);
                        }
                        Some(prev) => {
                            let mut cur = prev;
                            if (s.pos as i32 - prev.pos as i32).abs() >= MON_POS_EPS {
                                println!("ST3215[{}] pos {} -> {}", id, prev.pos, s.pos);
                                cur.pos = s.pos;
                            }
                            if (s.speed as i32 - prev.speed as i32).abs() >= MON_SPEED_EPS {
                                println!("ST3215[{}] speed {} -> {}", id, prev.speed, s.speed);
                                cur.speed = s.speed;
                            }
                            if (s.load as i32 - prev.load as i32).abs() >= MON_LOAD_EPS {
                                println!("ST3215[{}] load {} -> {}", id, prev.load, s.load);
                                cur.load = s.load;
                            }
                            if s.voltage != prev.voltage {
                                println!(
                                    "ST3215[{}] voltage {}.{}V -> {}.{}V",
                                    id,
                                    prev.voltage / 10,
                                    prev.voltage % 10,
                                    s.voltage / 10,
                                    s.voltage % 10
                                );
                                cur.voltage = s.voltage;
                            }
                            if s.temp != prev.temp {
                                println!("ST3215[{}] temp {}C -> {}C", id, prev.temp, s.temp);
                                cur.temp = s.temp;
                            }
                            last[i] = Some(cur);
                        }
                    }
                }
                Err(_) => {
                    if !down_logged[i] {
                        println!("ST3215[{}] no response", id);
                        down_logged[i] = true;
                    }
                    // Re-baseline on recovery so the full state prints again.
                    last[i] = None;
                }
            }
        }

        Timer::after(Duration::from_millis(MON_POLL_MS)).await;
    }

    println!("Monitor stopped");
}

/// Parse and dispatch an `st ...` subcommand. Returns `true` if recognized.
fn parse_st(input: &str) -> bool {
    let Some(rest) = input.trim().strip_prefix("st") else {
        return false;
    };
    let rest = rest.trim();
    let toks = tokens(rest);
    let tcount = toks.len();
    if tcount == 0 {
        println!("usage: st list | scan [from to] | all <id>=<pos> ... | <id> <op> ...");
        return true;
    }

    match toks[0] {
        "list" => {
            send_command(Command::St3215Rescan { from: 1, to: 20 });
            println!("Serial: rescanning bus (list will print in main loop)");
            return true;
        }
        "monitor" => {
            // Valid forms are intercepted by parse_monitor before dispatch.
            println!("usage: st monitor <from> [to] (ids 1..=253, press x to stop)");
            return true;
        }
        "scan" => {
            let from = toks.get(1).and_then(|s| s.parse().ok()).unwrap_or(1u8);
            let to = toks.get(2).and_then(|s| s.parse().ok()).unwrap_or(20u8);
            send_command(Command::St3215Rescan { from, to });
            println!("Serial: scan {}..={}", from, to);
            return true;
        }
        "all" => {
            // st all 1=2048 2=1024 [speed 1500] [acc 50]
            let mut moves: [(u8, u16); MAX_SERVOS] = [(0, 0); MAX_SERVOS];
            let mut count = 0u8;
            let mut speed = ST_DEFAULT_SPEED;
            let mut acc = ST_DEFAULT_ACC;
            let mut i = 1;
            while i < tcount {
                let tok = toks[i];
                if tok == "speed" {
                    if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                        speed = v;
                        i += 2;
                        continue;
                    }
                } else if tok == "acc" {
                    if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                        acc = v;
                        i += 2;
                        continue;
                    }
                } else if let Some((id_s, pos_s)) = tok.split_once('=') {
                    if let (Ok(id), Ok(pos)) = (id_s.parse::<u8>(), pos_s.parse::<u16>()) {
                        if pos <= ST_MAX_POS && (count as usize) < MAX_SERVOS {
                            moves[count as usize] = (id, pos);
                            count += 1;
                        }
                    }
                }
                i += 1;
            }
            if count == 0 {
                println!("usage: st all <id>=<pos> ... [speed <s>] [acc <a>]");
                return true;
            }
            send_command(Command::St3215MoveAll {
                count,
                moves,
                speed,
                acc,
            });
            println!(
                "Serial: st all {} moves @ speed={} acc={}",
                count, speed, acc
            );
            return true;
        }
        _ => {}
    }

    // st <id> <op> ...
    let Ok(id) = toks[0].parse::<u8>() else {
        println!("Unknown st subcommand: '{}'", toks[0]);
        return true;
    };
    if tcount < 2 {
        println!(
            "usage: st <id> <pos|p|torque|t|center|wheel|servo|setid|ping|state|track|jog|mark|goto|grip|angle|mstop|mstat> ..."
        );
        return true;
    }
    match toks[1] {
        "pos" | "p" => {
            let Some(pos) = toks.get(2).and_then(|s| s.parse::<u16>().ok()) else {
                println!("usage: st <id> pos <0..=4095> [speed <s>] [acc <a>]");
                return true;
            };
            if pos > ST_MAX_POS {
                println!("pos must be 0..=4095");
                return true;
            }
            let mut speed = ST_DEFAULT_SPEED;
            let mut acc = ST_DEFAULT_ACC;
            let mut i = 3;
            while i < tcount {
                match toks[i] {
                    "speed" => {
                        if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                            speed = v;
                        }
                        i += 2;
                    }
                    "acc" => {
                        if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                            acc = v;
                        }
                        i += 2;
                    }
                    _ => i += 1,
                }
            }
            send_command(Command::St3215Move {
                id,
                pos,
                speed,
                acc,
            });
            println!("Serial: st {} pos={} speed={} acc={}", id, pos, speed, acc);
        }
        "torque" | "t" => {
            let Some(v) = toks.get(2) else {
                println!("usage: st <id> torque <0|1>");
                return true;
            };
            let enable = matches!(*v, "1" | "on" | "true");
            send_command(Command::St3215Torque { id, enable });
            println!("Serial: st {} torque={}", id, enable);
        }
        "center" => {
            send_command(Command::St3215Center { id });
            println!("Serial: st {} center calibration requested", id);
        }
        "wheel" | "w" => {
            let Some(speed) = toks.get(2).and_then(|s| s.parse::<i16>().ok()) else {
                println!("usage: st <id> wheel <-4095..=4095> [acc <a>]");
                return true;
            };
            if !(-ST_MAX_WHEEL_SPEED..=ST_MAX_WHEEL_SPEED).contains(&speed) {
                println!("wheel speed must be -4095..=4095");
                return true;
            }
            let mut acc = ST_DEFAULT_ACC;
            let mut i = 3;
            while i < tcount {
                match toks[i] {
                    "acc" => {
                        if let Some(v) = toks.get(i + 1).and_then(|s| s.parse().ok()) {
                            acc = v;
                        }
                        i += 2;
                    }
                    _ => i += 1,
                }
            }
            send_command(Command::St3215Wheel { id, speed, acc });
            println!("Serial: st {} wheel speed={} acc={}", id, speed, acc);
        }
        "servo" => {
            send_command(Command::St3215ServoMode { id });
            println!("Serial: st {} servo mode requested", id);
        }
        "setid" => {
            let Some(new) = toks.get(2).and_then(|s| s.parse::<u8>().ok()) else {
                println!("usage: st <id> setid <new>");
                return true;
            };
            if !(1..=253).contains(&new) {
                println!("new id must be 1..=253");
                return true;
            }
            send_command(Command::St3215SetId { current: id, new });
            println!("Serial: st {} setid {} (rescan will follow)", id, new);
        }
        "ping" => {
            send_command(Command::St3215Ping { id });
            println!("Serial: st {} ping", id);
        }
        "state" => {
            send_command(Command::St3215State { id });
            println!("Serial: st {} state requested", id);
        }
        "track" => {
            queue_motion(MotionCmd::Track { id });
        }
        "mark" => match toks.get(2) {
            Some(&"min") => queue_motion(MotionCmd::MarkMin { id }),
            Some(&"max") => queue_motion(MotionCmd::MarkMax { id }),
            _ => println!("usage: st <id> mark <min|max>"),
        },
        "jog" => {
            let speed = parse_mt_speed(&toks, 3);
            match toks.get(2) {
                Some(&"cw") => queue_motion(MotionCmd::JogRun { id, dir: 1, speed }),
                Some(&"ccw") => queue_motion(MotionCmd::JogRun { id, dir: -1, speed }),
                Some(deg_s) => match deg_s.parse::<f32>() {
                    Ok(deg) => {
                        let ticks = round_f32(deg * multiturn::TICKS_PER_REV as f32 / 360.0);
                        queue_motion(MotionCmd::Jog { id, ticks, speed });
                    }
                    Err(_) => println!("usage: st <id> jog <±deg|cw|ccw> [speed <s>]"),
                },
                None => println!("usage: st <id> jog <±deg|cw|ccw> [speed <s>]"),
            }
        }
        "goto" => {
            let Some(pct) = toks.get(2).and_then(|s| s.parse::<f32>().ok()) else {
                println!("usage: st <id> goto <0..=100> [speed <s>]");
                return true;
            };
            if !(0.0..=100.0).contains(&pct) {
                println!("goto percent must be 0..=100");
                return true;
            }
            let speed = parse_mt_speed(&toks, 3);
            let pct_x10 = round_f32(pct * 10.0) as u16;
            queue_motion(MotionCmd::GotoPct { id, pct_x10, speed });
        }
        "grip" => {
            let pct = match toks.get(2) {
                Some(s) if *s != "load" && *s != "speed" => match s.parse::<f32>() {
                    Ok(p) if (0.0..=100.0).contains(&p) => p,
                    _ => {
                        println!("usage: st <id> grip [0..=100] [load <0..=1000>] [speed <s>]");
                        return true;
                    }
                },
                _ => 100.0,
            };
            let max_load = toks
                .iter()
                .position(|t| *t == "load")
                .and_then(|i| toks.get(i + 1))
                .and_then(|s| s.parse::<u16>().ok())
                .unwrap_or(0);
            let speed = parse_mt_speed(&toks, 2);
            let pct_x10 = round_f32(pct * 10.0) as u16;
            queue_motion(MotionCmd::Grip { id, pct_x10, max_load, speed });
        }
        "angle" => {
            let Some(deg) = toks.get(2).and_then(|s| s.parse::<f32>().ok()) else {
                println!("usage: st <id> angle <±deg> [speed <s>]");
                return true;
            };
            let speed = parse_mt_speed(&toks, 3);
            let decideg = round_f32(deg * 10.0);
            queue_motion(MotionCmd::GotoAngle { id, decideg, speed });
        }
        "mstop" => {
            queue_motion(MotionCmd::Stop { id });
        }
        "mstat" => {
            queue_motion(MotionCmd::Status { id });
        }
        other => {
            println!("Unknown st op: '{}'", other);
        }
    }
    true
}

fn dispatch(cmd: &str) {
    let cmd = cmd.trim();
    if cmd.is_empty() {
        return;
    }

    if cmd == "wi" {
        RADIO_MODE_REQUEST.signal(RadioMode::Wifi);
        println!("\nSerial: saving WiFi mode and rebooting");
        return;
    }

    if cmd == "ble" {
        RADIO_MODE_REQUEST.signal(RadioMode::Ble);
        println!("\nSerial: saving BLE mode and rebooting");
        return;
    }

    if let Some(rest) = cmd.strip_prefix("wifi ") {
        let mut parts = rest.split_whitespace();
        let Some(ssid_part) = parts.next() else {
            println!("usage: wifi <ssid> <password>");
            return;
        };
        let Some(password_part) = parts.next() else {
            println!("usage: wifi <ssid> <password>");
            return;
        };
        if parts.next().is_some() {
            println!("usage: wifi <ssid> <password>");
            return;
        }

        let Ok(ssid) = heapless::String::<MAX_SSID_LEN>::try_from(ssid_part) else {
            println!("WiFi SSID too long (max {} bytes)", MAX_SSID_LEN);
            return;
        };
        let Ok(password) = heapless::String::<MAX_PASSWORD_LEN>::try_from(password_part) else {
            println!("WiFi password too long (max {} bytes)", MAX_PASSWORD_LEN);
            return;
        };

        BLE_WIFI_CREDENTIALS.signal((ssid, password));
        println!("\nSerial: WiFi credentials queued");
        return;
    }

    // Try motor commands first
    if let Some((motor, power)) = parse_motor_token(cmd) {
        match motor {
            'a' => {
                println!("\nSerial: Motor A = {}%", power);
                send_command(Command::Motor(MotorId::A, power));
            }
            'b' => {
                println!("\nSerial: Motor B = {}%", power);
                send_command(Command::Motor(MotorId::B, power));
            }
            #[cfg(feature = "four_motor")]
            'c' => {
                println!("\nSerial: Motor C = {}%", power);
                send_command(Command::Motor(MotorId::C, power));
            }
            #[cfg(feature = "four_motor")]
            'd' => {
                println!("\nSerial: Motor D = {}%", power);
                send_command(Command::Motor(MotorId::D, power));
            }
            '*' => {
                println!("\nSerial: All motors = {}%", power);
                send_command(Command::MotorsAll([power; MOTOR_COUNT]));
            }
            _ => {}
        }
        return;
    }

    if parse_st(cmd) {
        return;
    }

    println!("\nUnknown command: '{}'", cmd);
    println!(
        "  Motors: m <p>, ma/mb{} <p>",
        if cfg!(feature = "four_motor") {
            "/mc/md"
        } else {
            ""
        }
    );
    println!(
        "  Servos: st list | st scan | st all <id>=<pos> ... | st <id> pos <v> | st <id> torque <0|1> | st <id> setid <new> | st <id> ping | st <id> state | st monitor <from> [to]"
    );
    println!("  Radio: wifi <ssid> <password> | wi | ble");
}

#[embassy_executor::task]
pub async fn serial_input_task(mut uart: Uart<'static, Blocking>) {
    println!("Serial command interface ready");
    println!(
        "  Motors: m <p>, ma/mb{} <p>",
        if cfg!(feature = "four_motor") {
            "/mc/md"
        } else {
            ""
        }
    );
    println!(
        "  Servos: st list | st scan | st all <id>=<pos> ... | st <id> pos <v> | st <id> torque <0|1> | st <id> setid <new> | st <id> ping | st <id> state | st monitor <from> [to]"
    );
    println!("  Radio: wifi <ssid> <password> | wi | ble");

    let mut buffer = [0u8; 128];
    let mut pos = 0usize;
    let mut read_buf = [0u8; 1];

    loop {
        if uart.read_ready() {
            match uart.read(&mut read_buf) {
                Ok(1) => {
                    let byte = read_buf[0];
                    let _ = uart.write(&[byte]);
                    if byte == b'\r' || byte == b'\n' {
                        let mut monitor: Option<MonitorRequest> = None;
                        if pos > 0 {
                            if let Ok(cmd) = core::str::from_utf8(&buffer[..pos]) {
                                monitor = parse_monitor(cmd);
                                if monitor.is_none() {
                                    dispatch(cmd);
                                }
                            }
                            pos = 0;
                        }
                        println!("");
                        if let Some(req) = monitor {
                            run_monitor(&mut uart, req.from, req.to).await;
                        }
                    } else if pos < buffer.len() - 1 {
                        buffer[pos] = byte;
                        pos += 1;
                    }
                }
                _ => {}
            }
        } else {
            Timer::after(Duration::from_millis(10)).await;
        }
    }
}
