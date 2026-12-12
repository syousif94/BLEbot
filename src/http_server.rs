use crate::commands::{
    BATTERY_MV, BATTERY_PCT, Command, MOTOR_COUNT, MotorId, request_battery_sample, send_command,
};
use crate::multiturn::{self, AxisError, AxisStatus, Mark, MotionCmd};
use crate::st3215::{MAX_SERVOS, SHARED_BUS, SHARED_LIST};
use crate::wifi_config::{RADIO_MODE_REQUEST, RadioMode};
use alloc::string::String;
use core::fmt::Write as FmtWrite;
use embassy_net::Stack;
use embassy_time::Duration;
use esp_println::println;
use heapless::Vec as HVec;
use picoserve::io::{Read, Write};
use picoserve::request::{Path, Request};
use picoserve::response::{Content, File, IntoResponse, NoContent, ResponseWriter, StatusCode};
use picoserve::routing::{self, PathRouterService, RequestHandlerService};
use picoserve::{AppBuilder, AppRouter, ResponseSent, Router};

pub const WEB_TASK_POOL_SIZE: usize = 3;

const TCP_RX_BUFFER_SIZE: usize = 1024;
const TCP_TX_BUFFER_SIZE: usize = 1024;
const HTTP_BUFFER_SIZE: usize = 2048;
const CONTROLLER_HTML: &str = include_str!("../controller.html");

type Query<'a> = Option<picoserve::url_encoded::UrlEncodedString<'a>>;
type JsonResponse = (StatusCode, (&'static str, &'static str), JsonBody);

pub struct Application;

impl AppBuilder for Application {
    type PathRouter = impl routing::PathRouter;

    fn build_app(self) -> Router<Self::PathRouter> {
        Router::new()
            .route("/", routing::get_service(File::html(CONTROLLER_HTML)))
            .route(
                "/favicon.ico",
                routing::get(async || (StatusCode::NO_CONTENT, NoContent)),
            )
            .route("/health", routing::get(health_response))
            .route("/battery", routing::get(battery_response))
            .route("/config", routing::get(config_response))
            .route("/radio/ble", routing::get(radio_ble_response))
            .route("/motors", routing::get_service(MotorsService))
            .nest_service("/motor", MotorService)
            .nest_service("/servo", ServoService)
            // The whole /st subtree goes through one flat dispatcher; a route
            // per op nests the router type deep enough to overflow rustc's
            // recursion/query-depth limits.
            .nest_service("/st", StService)
    }
}

pub struct WebApp {
    pub router: &'static AppRouter<Application>,
    pub config: &'static picoserve::Config,
}

impl Default for WebApp {
    fn default() -> Self {
        let router = picoserve::make_static!(AppRouter<Application>, Application.build_app());
        let config = picoserve::make_static!(
            picoserve::Config,
            picoserve::Config::new(picoserve::Timeouts {
                start_read_request: Duration::from_secs(5),
                persistent_start_read_request: Duration::from_secs(1),
                read_request: Duration::from_secs(2),
                write: Duration::from_secs(2),
            })
            .keep_connection_alive()
        );

        Self { router, config }
    }
}

struct JsonBody(String);

impl Content for JsonBody {
    fn content_type(&self) -> &'static str {
        "application/json"
    }

    fn content_length(&self) -> usize {
        self.0.len()
    }

    async fn write_content<W: Write>(self, mut writer: W) -> Result<(), W::Error> {
        writer.write_all(self.0.as_bytes()).await
    }
}

fn json_response(status: StatusCode, body: String) -> JsonResponse {
    (status, ("Access-Control-Allow-Origin", "*"), JsonBody(body))
}

fn json_ok(body: impl Into<String>) -> JsonResponse {
    json_response(StatusCode::OK, body.into())
}

fn json_error(status: StatusCode, message: &str) -> JsonResponse {
    json_response(
        status,
        alloc::format!(r#"{{"ok":false,"error":"{}"}}"#, message),
    )
}

fn query_value<'a>(query: Query<'a>, name: &str) -> Option<&'a str> {
    query?.0.split('&').find_map(|part| {
        let (key, value) = part.split_once('=')?;
        (key == name).then_some(value)
    })
}

fn query_u8(query: Query<'_>, name: &str) -> Option<u8> {
    query_value(query, name)?.parse().ok()
}

fn query_u16(query: Query<'_>, name: &str) -> Option<u16> {
    query_value(query, name)?.parse().ok()
}

const ST_MAX_WHEEL_SPEED: i16 = 4095;

fn is_valid_motor_id(c: char) -> bool {
    match c {
        'a' | 'b' => true,
        #[cfg(feature = "four_motor")]
        'c' | 'd' => true,
        _ => false,
    }
}

fn motor_id_from_char(motor_id: char) -> Option<MotorId> {
    match motor_id {
        'a' => Some(MotorId::A),
        'b' => Some(MotorId::B),
        #[cfg(feature = "four_motor")]
        'c' => Some(MotorId::C),
        #[cfg(feature = "four_motor")]
        'd' => Some(MotorId::D),
        _ => None,
    }
}

fn parse_motors_batch(query: Query<'_>) -> Option<[Option<i8>; MOTOR_COUNT]> {
    let mut result = [None::<i8>; MOTOR_COUNT];
    let mut found_any = false;

    for part in query?.0.split('&') {
        let Some((key, value)) = part.split_once('=') else {
            continue;
        };
        let Ok(power) = value.parse::<i8>() else {
            continue;
        };
        if !(-100..=100).contains(&power) {
            continue;
        }

        match key {
            "a" => {
                result[0] = Some(power);
                found_any = true;
            }
            "b" => {
                result[1] = Some(power);
                found_any = true;
            }
            #[cfg(feature = "four_motor")]
            "c" => {
                result[2] = Some(power);
                found_any = true;
            }
            #[cfg(feature = "four_motor")]
            "d" => {
                result[3] = Some(power);
                found_any = true;
            }
            _ => {}
        }
    }

    found_any.then_some(result)
}

fn validate_st_id(id: u8) -> bool {
    (1..=253).contains(&id)
}

fn st_list_body<I>(ids: I) -> String
where
    I: IntoIterator<Item = u8>,
{
    let mut body = String::from(r#"{"ids":["#);
    let mut first = true;
    for id in ids {
        if !first {
            let _ = body.push(',');
        }
        first = false;
        let _ = write!(body, "{}", id);
    }
    let _ = body.push_str("]}");
    body
}

async fn health_response() -> impl IntoResponse {
    println!("HTTP GET /health");
    json_ok(r#"{"healthy": true}"#)
}

async fn battery_response() -> impl IntoResponse {
    println!("HTTP GET /battery");
    request_battery_sample(Duration::from_millis(100)).await;
    let mv = BATTERY_MV.load(core::sync::atomic::Ordering::Relaxed);
    let pct = BATTERY_PCT.load(core::sync::atomic::Ordering::Relaxed);
    let volts = mv / 1000;
    let frac = (mv % 1000) / 10;
    json_ok(alloc::format!(
        r#"{{"voltage":"{}.{:02}","voltage_mv":{},"percentage":{}}}"#,
        volts,
        frac,
        mv,
        pct
    ))
}

async fn config_response() -> impl IntoResponse {
    println!("HTTP GET /config");
    #[cfg(feature = "four_motor")]
    let body = r#"{"motor_mode":"four_motor","motor_count":4,"motors":["a","b","c","d"]}"#;
    #[cfg(feature = "two_motor")]
    let body = r#"{"motor_mode":"two_motor","motor_count":2,"motors":["a","b"]}"#;
    json_ok(body)
}

async fn radio_ble_response() -> impl IntoResponse {
    println!("HTTP GET /radio/ble");
    RADIO_MODE_REQUEST.signal(RadioMode::Ble);
    json_ok(r#"{"ok":true,"mode":"ble","rebooting":true}"#)
}

struct ServoService;

impl PathRouterService<(), ()> for ServoService {
    async fn call_path_router_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        _state: &(),
        _path_parameters: (),
        path: Path<'_>,
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        println!("HTTP {} /servo{}", request.parts.method(), path.encoded());
        let query = request.parts.query();
        let response = if request.parts.method() != "GET" {
            json_error(StatusCode::METHOD_NOT_ALLOWED, "GET only")
        } else {
            match path.split_first_segment() {
                None => match query_u8(query, "angle") {
                    Some(angle) => set_servo_angle(angle),
                    None => json_error(
                        StatusCode::BAD_REQUEST,
                        "Missing or invalid angle parameter. Use /servo/90 or /servo?angle=90",
                    ),
                },
                Some((seg, rest)) if rest.split_first_segment().is_none() => {
                    match seg.0.parse::<u8>() {
                        Ok(angle) => set_servo_angle(angle),
                        Err(_) => {
                            json_error(StatusCode::BAD_REQUEST, "Angle must be between 0 and 180")
                        }
                    }
                }
                Some(_) => json_error(StatusCode::NOT_FOUND, "unknown /servo path"),
            }
        };
        response
            .write_to(request.body_connection.finalize().await?, response_writer)
            .await
    }
}

fn set_servo_angle(angle: u8) -> JsonResponse {
    if angle <= 180 {
        let pos = (angle as u16 * 4095) / 180;
        send_command(Command::St3215Move {
            id: 1,
            pos,
            speed: 1000,
            acc: 50,
        });
        json_ok(alloc::format!(
            r#"{{"angle": {}, "id": 1, "pos": {}}}"#,
            angle,
            pos
        ))
    } else {
        json_error(StatusCode::BAD_REQUEST, "Angle must be between 0 and 180")
    }
}

struct MotorService;

impl PathRouterService<(), ()> for MotorService {
    async fn call_path_router_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        _state: &(),
        _path_parameters: (),
        path: Path<'_>,
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        println!("HTTP {} /motor{}", request.parts.method(), path.encoded());
        let query = request.parts.query();
        let response = if request.parts.method() != "GET" {
            json_error(StatusCode::METHOD_NOT_ALLOWED, "GET only")
        } else {
            motor_route(path, query)
        };
        response
            .write_to(request.body_connection.finalize().await?, response_writer)
            .await
    }
}

/// Dispatch `/motor/{id}[/{power}]`, power alternatively via `?power=`.
fn motor_route(path: Path<'_>, query: Query<'_>) -> JsonResponse {
    let Some((seg, rest)) = path.split_first_segment() else {
        return json_error(StatusCode::BAD_REQUEST, "Missing motor id");
    };
    let Ok(motor_id) = seg.0.parse::<char>() else {
        return json_error(StatusCode::NOT_FOUND, "Unknown motor id");
    };
    match rest.split_first_segment() {
        None => match query_value(query, "power").and_then(|value| value.parse::<i8>().ok()) {
            Some(power) => set_motor_power(motor_id, power),
            None => json_error(
                StatusCode::BAD_REQUEST,
                "Missing or invalid power parameter. Use /motor/a/50 or /motor/a?power=50",
            ),
        },
        Some((p, trailing)) if trailing.split_first_segment().is_none() => {
            match p.0.parse::<i8>() {
                Ok(power) => set_motor_power(motor_id, power),
                Err(_) => json_error(
                    StatusCode::BAD_REQUEST,
                    "Power must be between -100 and 100",
                ),
            }
        }
        Some(_) => json_error(StatusCode::NOT_FOUND, "unknown /motor path"),
    }
}

fn set_motor_power(motor_id: char, power: i8) -> JsonResponse {
    if !is_valid_motor_id(motor_id) {
        return json_error(StatusCode::NOT_FOUND, "Unknown motor id");
    }
    if !(-100..=100).contains(&power) {
        return json_error(
            StatusCode::BAD_REQUEST,
            "Power must be between -100 and 100",
        );
    }

    let Some(id) = motor_id_from_char(motor_id) else {
        return json_error(StatusCode::NOT_FOUND, "Unknown motor id");
    };

    send_command(Command::Motor(id, power));
    json_ok(alloc::format!(
        r#"{{"motor": "{}", "power": {}}}"#,
        motor_id,
        power
    ))
}

struct MotorsService;

impl RequestHandlerService for MotorsService {
    async fn call_request_handler_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        _state: &(),
        _path_parameters: (),
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        println!("HTTP GET /motors");
        let response = if let Some(parsed) = parse_motors_batch(request.parts.query()) {
            let mut powers = [0i8; MOTOR_COUNT];
            for (i, opt) in parsed.iter().enumerate() {
                powers[i] = opt.unwrap_or(0);
            }
            send_command(Command::MotorsAll(powers));

            #[cfg(feature = "four_motor")]
            let body = alloc::format!(
                r#"{{"a":{},"b":{},"c":{},"d":{}}}"#,
                parsed[0].map_or("null".into(), |v| alloc::format!("{}", v)),
                parsed[1].map_or("null".into(), |v| alloc::format!("{}", v)),
                parsed[2].map_or("null".into(), |v| alloc::format!("{}", v)),
                parsed[3].map_or("null".into(), |v| alloc::format!("{}", v)),
            );
            #[cfg(feature = "two_motor")]
            let body = alloc::format!(
                r#"{{"a":{},"b":{}}}"#,
                parsed[0].map_or("null".into(), |v| alloc::format!("{}", v)),
                parsed[1].map_or("null".into(), |v| alloc::format!("{}", v)),
            );
            json_ok(body)
        } else {
            json_error(
                StatusCode::BAD_REQUEST,
                "Provide at least one motor param: /motors?a=50&b=-30",
            )
        };
        response
            .write_to(request.body_connection.finalize().await?, response_writer)
            .await
    }
}

async fn st_list_response() -> JsonResponse {
    println!("HTTP GET /st/list");
    let Some(list) = SHARED_LIST.try_get() else {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            String::from(r#"{"error":"ST3215 list not initialized"}"#),
        );
    };
    let list_guard = list.lock().await;
    json_ok(st_list_body(list_guard.iter().copied()))
}

async fn st_scan_response(query: Query<'_>) -> JsonResponse {
    let from = query_u8(query, "from").unwrap_or(1);
    let to = query_u8(query, "to").unwrap_or(20);
    if from == 0 || to == 0 || from > to || to > 253 {
        return json_response(
            StatusCode::BAD_REQUEST,
            String::from(r#"{"error":"Scan range must satisfy 1 <= from <= to <= 253"}"#),
        );
    }

    let Some(bus) = SHARED_BUS.try_get() else {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            String::from(r#"{"error":"ST3215 bus not initialized"}"#),
        );
    };
    let Some(list) = SHARED_LIST.try_get() else {
        return json_response(
            StatusCode::SERVICE_UNAVAILABLE,
            String::from(r#"{"error":"ST3215 list not initialized"}"#),
        );
    };

    let mut bus_guard = bus.lock().await;
    let mut list_guard = list.lock().await;
    bus_guard.scan(from, to, &mut list_guard).await;
    json_ok(st_list_body(list_guard.iter().copied()))
}

async fn st_move_response(id: u8, pos: u16, query: Query<'_>) -> JsonResponse {
    if !validate_st_id(id) || pos > 4095 {
        return json_error(
            StatusCode::BAD_REQUEST,
            "Servo ID must be 1-253 and position 0-4095",
        );
    }
    let speed = query_u16(query, "speed").unwrap_or(2000).min(4095);
    let acc = query_u8(query, "acc").unwrap_or(50);
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.write_pos(id, pos, speed, acc).await {
        Ok(()) => json_ok(alloc::format!(
            r#"{{"ok":true,"id":{},"pos":{},"speed":{},"acc":{}}}"#,
            id,
            pos,
            speed,
            acc
        )),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
        ),
    }
}

async fn st_torque_response(id: u8, enable: bool) -> JsonResponse {
    if !validate_st_id(id) {
        return json_error(StatusCode::BAD_REQUEST, "Servo ID must be 1-253");
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.set_torque(id, enable).await {
        Ok(()) => json_ok(alloc::format!(
            r#"{{"ok":true,"id":{},"torque":{}}}"#,
            id,
            enable
        )),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
        ),
    }
}

async fn st_center_response(id: u8) -> JsonResponse {
    if !validate_st_id(id) {
        return json_error(StatusCode::BAD_REQUEST, "Servo ID must be 1-253");
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.calibrate_center(id).await {
        Ok(()) => json_ok(alloc::format!(r#"{{"ok":true,"id":{},"center":true}}"#, id)),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
        ),
    }
}

async fn st_wheel_response(id: u8, speed: i16, query: Query<'_>) -> JsonResponse {
    if !validate_st_id(id) || !(-ST_MAX_WHEEL_SPEED..=ST_MAX_WHEEL_SPEED).contains(&speed) {
        return json_error(
            StatusCode::BAD_REQUEST,
            "Servo ID must be 1-253 and wheel speed -4095..=4095",
        );
    }
    let acc = query_u8(query, "acc").unwrap_or(50);
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.write_wheel_speed(id, speed, acc).await {
        Ok(()) => json_ok(alloc::format!(
            r#"{{"ok":true,"id":{},"wheel_speed":{},"acc":{}}}"#,
            id,
            speed,
            acc
        )),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
        ),
    }
}

async fn st_servo_mode_response(id: u8) -> JsonResponse {
    if !validate_st_id(id) {
        return json_error(StatusCode::BAD_REQUEST, "Servo ID must be 1-253");
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.set_servo_mode(id).await {
        Ok(()) => json_ok(alloc::format!(r#"{{"ok":true,"id":{},"mode":"servo"}}"#, id)),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
        ),
    }
}

async fn st_ping_response(id: u8) -> JsonResponse {
    if !validate_st_id(id) {
        return json_error(StatusCode::BAD_REQUEST, "Servo ID must be 1-253");
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    let body = match bus_guard.ping(id).await {
        Ok(()) => alloc::format!(r#"{{"ok":true,"id":{}}}"#, id),
        Err(e) => alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, id, e),
    };
    json_ok(body)
}

async fn st_set_id_response(current: u8, new: u8) -> JsonResponse {
    if !validate_st_id(current) || !validate_st_id(new) {
        return json_error(StatusCode::BAD_REQUEST, "Servo IDs must be 1-253");
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };
    let Some(list) = SHARED_LIST.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 list not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.write_id(current, new).await {
        Ok(()) => {
            let mut list_guard = list.lock().await;
            bus_guard.scan(1, 20, &mut list_guard).await;
            json_ok(alloc::format!(
                r#"{{"ok":true,"current":{},"new":{}}}"#,
                current,
                new
            ))
        }
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"id":{},"error":"{:?}"}}"#, current, e),
        ),
    }
}

async fn st_all_response(query: Query<'_>) -> JsonResponse {
    let speed = query_u16(query, "speed").unwrap_or(2000).min(4095);
    let acc = query_u8(query, "acc").unwrap_or(50);
    let mut moves: HVec<(u8, u16, u16, u8), MAX_SERVOS> = HVec::new();

    if let Some(query) = query {
        for part in query.0.split('&') {
            let Some((key, value)) = part.split_once('=') else {
                continue;
            };
            if key == "speed" || key == "acc" {
                continue;
            }
            let Ok(id) = key.parse::<u8>() else {
                continue;
            };
            let Ok(pos) = value.parse::<u16>() else {
                continue;
            };
            if validate_st_id(id) && pos <= 4095 {
                let _ = moves.push((id, pos, speed, acc));
            }
        }
    }

    if moves.is_empty() {
        return json_error(
            StatusCode::BAD_REQUEST,
            "Provide at least one servo position, e.g. /st/all?1=2048",
        );
    }
    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };

    let mut bus_guard = bus.lock().await;
    match bus_guard.sync_write_pos(&moves).await {
        Ok(()) => json_ok(alloc::format!(r#"{{"ok":true,"count":{}}}"#, moves.len())),
        Err(e) => json_response(
            StatusCode::BAD_GATEWAY,
            alloc::format!(r#"{{"ok":false,"error":"{:?}"}}"#, e),
        ),
    }
}

async fn st_state_response() -> JsonResponse {
    println!("HTTP GET /st/state");    let Some(bus) = SHARED_BUS.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        );
    };
    let Some(list) = SHARED_LIST.try_get() else {
        return json_error(
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 list not initialized",
        );
    };

    let mut ids: HVec<u8, MAX_SERVOS> = HVec::new();
    {
        let list_guard = list.lock().await;
        for id in list_guard.iter().copied() {
            let _ = ids.push(id);
        }
    }

    let mut body = String::from(r#"{"servos":["#);
    let mut first = true;
    let mut bus_guard = bus.lock().await;
    for id in ids {
        if !first {
            let _ = body.push(',');
        }
        first = false;
        match bus_guard.read_state(id).await {
            Ok(state) => {
                let _ = write!(
                    body,
                    r#"{{"id":{},"pos":{},"speed":{},"load":{},"voltage":{},"temp":{}}}"#,
                    id, state.pos, state.speed, state.load, state.voltage, state.temp
                );
            }
            Err(e) => {
                let _ = write!(body, r#"{{"id":{},"error":"{:?}"}}"#, id, e);
            }
        }
    }
    let _ = body.push_str("]}");
    json_ok(body)
}

// -- Multi-turn axis endpoints ----------------------------------------------

fn round_f32(v: f32) -> i32 {
    if v >= 0.0 { (v + 0.5) as i32 } else { (v - 0.5) as i32 }
}

fn mt_status_json(st: &AxisStatus) -> String {
    let mut body = String::new();
    let _ = write!(
        body,
        r#"{{"ok":true,"id":{},"cumulative":{},"total_deg":{:.1}"#,
        st.id,
        st.cumulative,
        st.total_decideg as f32 / 10.0
    );
    match st.angle_decideg {
        Some(d) => {
            let _ = write!(body, r#","angle_deg":{:.1}"#, d as f32 / 10.0);
        }
        None => body.push_str(r#","angle_deg":null"#),
    }
    match st.pct_x10 {
        Some(p) => {
            let _ = write!(body, r#","pct":{:.1}"#, p as f32 / 10.0);
        }
        None => body.push_str(r#","pct":null"#),
    }
    for (name, v) in [("min", st.min), ("max", st.max), ("zero", st.zero)] {
        match v {
            Some(v) => {
                let _ = write!(body, r#","{}":{}"#, name, v);
            }
            None => {
                let _ = write!(body, r#","{}":null"#, name);
            }
        }
    }
    let _ = write!(
        body,
        r#","load":{},"contact":{},"moving":{}}}"#,
        st.load, st.contact, st.moving
    );
    body
}

fn mt_error_response(id: u8, e: AxisError) -> JsonResponse {
    let (status, msg) = match e {
        AxisError::NoSlot => (StatusCode::BAD_REQUEST, "no free tracking slots"),
        AxisError::NotTracked => (StatusCode::BAD_REQUEST, "axis not tracked; call /track first"),
        AxisError::NoMarks => (StatusCode::BAD_REQUEST, "mark min and max first"),
        AxisError::BusUnavailable => (
            StatusCode::SERVICE_UNAVAILABLE,
            "ST3215 bus not initialized",
        ),
        AxisError::Bus(_) => (StatusCode::BAD_GATEWAY, "bus error"),
    };
    json_response(
        status,
        alloc::format!(r#"{{"ok":false,"id":{},"error":"{}"}}"#, id, msg),
    )
}

fn mt_result_response(id: u8, result: Result<AxisStatus, AxisError>) -> JsonResponse {
    match result {
        Ok(st) => json_ok(mt_status_json(&st)),
        Err(e) => mt_error_response(id, e),
    }
}

fn mt_queue_response(id: u8, cmd: MotionCmd, action: &str) -> JsonResponse {
    if !validate_st_id(id) {
        return json_error(StatusCode::BAD_REQUEST, "Servo ID must be 1-253");
    }
    if multiturn::request_motion(cmd) {
        json_ok(alloc::format!(
            r#"{{"ok":true,"id":{},"queued":"{}"}}"#,
            id,
            action
        ))
    } else {
        json_error(StatusCode::SERVICE_UNAVAILABLE, "motion queue full")
    }
}

fn mt_speed(query: Query<'_>) -> u16 {
    query_u16(query, "speed").unwrap_or(0)
}

// -- /st subtree flat dispatcher ---------------------------------------------

struct StService;

impl PathRouterService<(), ()> for StService {
    async fn call_path_router_service<R: Read, W: ResponseWriter<Error = R::Error>>(
        &self,
        _state: &(),
        _path_parameters: (),
        path: Path<'_>,
        request: Request<'_, R>,
        response_writer: W,
    ) -> Result<ResponseSent, W::Error> {
        println!("HTTP {} /st{}", request.parts.method(), path.encoded());
        let response = if request.parts.method() != "GET" {
            json_error(StatusCode::METHOD_NOT_ALLOWED, "GET only")
        } else {
            st_route(path, request.parts.query()).await
        };
        response
            .write_to(request.body_connection.finalize().await?, response_writer)
            .await
    }
}

/// Dispatch `/st/...` from path segments instead of typed routes.
async fn st_route(path: Path<'_>, query: Query<'_>) -> JsonResponse {
    let Some((first, rest)) = path.split_first_segment() else {
        return json_error(StatusCode::NOT_FOUND, "missing /st operation");
    };
    let no_trailing = rest.split_first_segment().is_none();
    match first.0 {
        "list" if no_trailing => st_list_response().await,
        "scan" if no_trailing => st_scan_response(query).await,
        "all" if no_trailing => st_all_response(query).await,
        "state" if no_trailing => st_state_response().await,
        seg => match seg.parse::<u8>() {
            Ok(id) if validate_st_id(id) => st_id_route(id, rest, query).await,
            _ => json_error(StatusCode::NOT_FOUND, "unknown /st operation"),
        },
    }
}

/// Dispatch `/st/{id}/{op}[/{arg}]`.
async fn st_id_route(id: u8, path: Path<'_>, query: Query<'_>) -> JsonResponse {
    let Some((op, rest)) = path.split_first_segment() else {
        return json_error(StatusCode::NOT_FOUND, "missing /st operation");
    };
    let op = op.0;
    let (arg, trailing) = match rest.split_first_segment() {
        Some((a, t)) => (Some(a.0), t),
        None => (None, rest),
    };
    if trailing.split_first_segment().is_some() {
        return json_error(StatusCode::NOT_FOUND, "unknown /st path");
    }

    match (op, arg) {
        ("pos", Some(a)) => match a.parse::<u16>() {
            Ok(pos) => st_move_response(id, pos, query).await,
            Err(_) => json_error(StatusCode::BAD_REQUEST, "Position must be 0-4095"),
        },
        ("torque", Some("0")) => st_torque_response(id, false).await,
        ("torque", Some("1")) => st_torque_response(id, true).await,
        ("torque", Some(_)) => json_error(StatusCode::BAD_REQUEST, "Torque value must be 0 or 1"),
        ("center", None) => st_center_response(id).await,
        ("wheel", Some(a)) => match a.parse::<i16>() {
            Ok(speed) => st_wheel_response(id, speed, query).await,
            Err(_) => json_error(StatusCode::BAD_REQUEST, "Wheel speed must be -4095..=4095"),
        },
        ("mode", Some("servo")) => st_servo_mode_response(id).await,
        ("ping", None) => st_ping_response(id).await,
        ("id", Some(a)) => match a.parse::<u8>() {
            Ok(new) => st_set_id_response(id, new).await,
            Err(_) => json_error(StatusCode::BAD_REQUEST, "New ID must be 1-253"),
        },
        ("track", None) => mt_result_response(id, multiturn::axis_track(id).await),
        ("mark", Some("min")) => mt_result_response(id, multiturn::axis_mark(id, Mark::Min).await),
        ("mark", Some("max")) => mt_result_response(id, multiturn::axis_mark(id, Mark::Max).await),
        ("mstat", None) => mt_result_response(id, multiturn::axis_status(id, true).await),
        ("mstop", None) => mt_queue_response(id, MotionCmd::Stop { id }, "stop"),
        ("jog", Some("cw")) => {
            let speed = mt_speed(query);
            mt_queue_response(id, MotionCmd::JogRun { id, dir: 1, speed }, "jog_run")
        }
        ("jog", Some("ccw")) => {
            let speed = mt_speed(query);
            mt_queue_response(id, MotionCmd::JogRun { id, dir: -1, speed }, "jog_run")
        }
        ("jog", Some(a)) => match a.parse::<f32>() {
            Ok(deg) => {
                let speed = mt_speed(query);
                let ticks = round_f32(deg * multiturn::TICKS_PER_REV as f32 / 360.0);
                mt_queue_response(id, MotionCmd::Jog { id, ticks, speed }, "jog")
            }
            Err(_) => json_error(StatusCode::BAD_REQUEST, "Jog must be degrees, cw, or ccw"),
        },
        ("goto", Some(a)) => match a.parse::<f32>() {
            Ok(pct) if (0.0..=100.0).contains(&pct) => {
                // Early feedback: goto needs both marks.
                match multiturn::axis_status(id, false).await {
                    Ok(st) if st.min.is_none() || st.max.is_none() => {
                        mt_error_response(id, AxisError::NoMarks)
                    }
                    Err(e) => mt_error_response(id, e),
                    Ok(_) => {
                        let speed = mt_speed(query);
                        let pct_x10 = round_f32(pct * 10.0) as u16;
                        mt_queue_response(id, MotionCmd::GotoPct { id, pct_x10, speed }, "goto_pct")
                    }
                }
            }
            _ => json_error(StatusCode::BAD_REQUEST, "Percent must be 0..=100"),
        },
        ("grip", Some(a)) => match a.parse::<f32>() {
            Ok(pct) if (0.0..=100.0).contains(&pct) => {
                match multiturn::axis_status(id, false).await {
                    Ok(st) if st.min.is_none() || st.max.is_none() => {
                        mt_error_response(id, AxisError::NoMarks)
                    }
                    Err(e) => mt_error_response(id, e),
                    Ok(_) => {
                        let cmd = MotionCmd::Grip {
                            id,
                            pct_x10: round_f32(pct * 10.0) as u16,
                            max_load: query_u16(query, "load").unwrap_or(0),
                            speed: mt_speed(query),
                        };
                        mt_queue_response(id, cmd, "grip")
                    }
                }
            }
            _ => json_error(StatusCode::BAD_REQUEST, "Percent must be 0..=100"),
        },
        ("angle", Some(a)) => match a.parse::<f32>() {
            Ok(deg) => {
                let speed = mt_speed(query);
                let decideg = round_f32(deg * 10.0);
                mt_queue_response(
                    id,
                    MotionCmd::GotoAngle { id, decideg, speed },
                    "goto_angle",
                )
            }
            Err(_) => json_error(StatusCode::BAD_REQUEST, "Angle must be a number in degrees"),
        },
        _ => json_error(StatusCode::NOT_FOUND, "unknown /st operation"),
    }
}

#[embassy_executor::task(pool_size = WEB_TASK_POOL_SIZE)]
pub async fn web_task(
    task_id: usize,
    stack: Stack<'static>,
    router: &'static AppRouter<Application>,
    config: &'static picoserve::Config,
) -> ! {
    let mut tcp_rx_buffer = [0; TCP_RX_BUFFER_SIZE];
    let mut tcp_tx_buffer = [0; TCP_TX_BUFFER_SIZE];
    let mut http_buffer = [0; HTTP_BUFFER_SIZE];

    println!(
        "picoserve web task {} started ([Heap] {} bytes free)",
        task_id,
        esp_alloc::HEAP.free()
    );

    picoserve::Server::new(router, config, &mut http_buffer)
        .listen_and_serve(task_id, stack, 80, &mut tcp_rx_buffer, &mut tcp_tx_buffer)
        .await
        .into_never()
}
