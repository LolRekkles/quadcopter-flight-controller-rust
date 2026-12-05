use crate::dashboard::UI;
use crate::input::TargetControllerState;
use common_lib::encoding::*;
use common_lib::messaging::*;
use common_lib::mode_fsm::*;
use std::sync::{Arc, Mutex};
use std::time::{Instant};

use tudelft_serial_upload::serial2::SerialPort;

/// Transport Selector

#[derive(Debug, Clone, Copy)]
pub enum CommTransport {
    Uart,
    Radio,
}

// Holds either a live serial port or a live BLE peripheral.
pub enum CommInterface {
    Uart(SerialPort),
    Radio(SerialPort),
}

impl CommInterface {
    pub async fn send(&self, data: &[u8]) {
        match self {
            CommInterface::Uart(serial) => {
                let _ = serial.write_all(data);
            }
            CommInterface::Radio(serial) => {
                let _ = serial.write_all(data);
            }
        }
    }
}

/// RX Context

pub struct RxContext {
    message_buf: [u8; 255],
    rx_state: RxState,
    ongoing_message: DroneToRunnerMessageType,
    ongoing_message_bytes_retrieved: usize,
    ongoing_payload_size: usize,
    payload_buf: [u8; 255],
    mode_retransmit_request: DroneToRunnerMessageType,
    pub pending_comm_toggle: bool,
}

impl RxContext {
    pub fn new() -> Self {
        Self {
            message_buf: [0u8; 255],
            rx_state: RxState::WaitSync,
            ongoing_message: DroneToRunnerMessageType::Invalid,
            ongoing_message_bytes_retrieved: 0,
            ongoing_payload_size: 0,
            payload_buf: [0u8; 255],
            mode_retransmit_request: DroneToRunnerMessageType::Invalid,
            pending_comm_toggle: false,
        }
    }

    // Discards any in-progress message. Call whenever the transport switches.
    pub fn reset_framing(&mut self) {
        self.rx_state = RxState::WaitSync;
        self.ongoing_message = DroneToRunnerMessageType::Invalid;
        self.ongoing_message_bytes_retrieved = 0;
        self.ongoing_payload_size = 0;
    }
}

/// UART receive

pub async fn process_serial(
    ctx: &mut RxContext,
    comm: &CommInterface,
    target_controller_state: &Arc<Mutex<TargetControllerState>>,
    ui_state: &Arc<Mutex<UI>>,
) {
    let serial = match comm {
        CommInterface::Uart(s) => s,
        CommInterface::Radio(s) => s,
    };

    let mut buf = [0u8; 255];
    let Ok(n) = serial.read(&mut buf) else { return };
    ctx.message_buf[..n].copy_from_slice(&buf[..n]);
    process_bytes(ctx, n, comm, target_controller_state, ui_state).await;
}

/// Common message handling

async fn process_bytes(
    ctx: &mut RxContext,
    n: usize,
    comm: &CommInterface,
    target_controller_state: &Arc<Mutex<TargetControllerState>>,
    ui_state: &Arc<Mutex<UI>>,
) {
    let buf_snapshot = ctx.message_buf;

    for &b in &buf_snapshot[..n] {
        match ctx.rx_state {
            RxState::WaitSync => {
                if b == SYNC_BYTE {
                    ctx.rx_state = RxState::WaitMessageType;
                }
            }
            RxState::WaitMessageType => {
                let decoded = decode8(b);

                let data = match decoded {
                    DecodeResult8::NoError { data } => Some(data),
                    DecodeResult8::Corrected { data, .. } => Some(data),
                    DecodeResult8::Uncorrectable => None,
                };

                match data.map(|d| DroneToRunnerMessageType::try_from(d)) {
                    Some(Ok(msg_type)) => {
                        if msg_type == DroneToRunnerMessageType::Panic {
                            let mut state = target_controller_state.lock().unwrap();
                            state.current_mode = FlightMode::Panic;
                            state.requested_mode = FlightMode::Panic;
                            state.mode_is_valid = true;
                            let mut ui = ui_state.lock().unwrap();
                            ui.telemetry.mode = FlightMode::Panic;
                            ui.last_update = Some(Instant::now());
                            ui.push_log("Drone reported panic mode");
                        }
                        if msg_type == DroneToRunnerMessageType::PanicComplete {
                            let mut state = target_controller_state.lock().unwrap();
                            state.current_mode = FlightMode::Safe;
                            state.requested_mode = FlightMode::Safe;
                            state.mode_is_valid = true;
                            let mut ui = ui_state.lock().unwrap();
                            ui.telemetry.mode = FlightMode::Safe;
                            ui.last_update = Some(Instant::now());
                            ui.push_log("Drone panic complete! Now in Safe!");
                        }
                        (
                            ctx.rx_state,
                            ctx.ongoing_message,
                            ctx.ongoing_message_bytes_retrieved,
                            ctx.ongoing_payload_size,
                        ) = handle_message_type(msg_type);
                        if msg_type == DroneToRunnerMessageType::ToggleCommTypeAck {
                            // Signal to main that it should rebuild the comm interface
                            let mut ui = ui_state.lock().unwrap();
                            ui.push_log("Drone accepted communication type toggle!");
                            ctx.pending_comm_toggle = true;
                        }
                        if msg_type == DroneToRunnerMessageType::ToggleCommTypeRejected {
                            let mut ui = ui_state.lock().unwrap();
                            ui.push_log("Drone refused to toggle communication type!");
                        }
                    }
                    None => {
                        let mut ui = ui_state.lock().unwrap();
                        ui.hamming_error_count += 1;
                        ctx.rx_state = RxState::WaitSync;
                    }
                    Some(Err(_)) => {
                        // Byte decoded fine but is not a recognised message type
                        let mut ui = ui_state.lock().unwrap();
                        ui.bad_msg_type_count += 1;
                        ctx.rx_state = RxState::WaitSync;
                    }
                }
            }
            RxState::WaitForCompletePayload => {
                ctx.payload_buf[ctx.ongoing_message_bytes_retrieved] = b;
                ctx.ongoing_message_bytes_retrieved += 1;
                if ctx.ongoing_message_bytes_retrieved == ctx.ongoing_payload_size {
                    match ctx.ongoing_message {
                        DroneToRunnerMessageType::ModeChangeAck => {
                            let mut state = target_controller_state.lock().unwrap();
                            let success = resolve_mode_change_ack(state.requested_mode, &ctx.payload_buf);
                            if success {
                                state.previous_mode = state.current_mode;
                                state.current_mode = state.requested_mode;
                                state.mode_is_valid = true;
                                let mut ui = ui_state.lock().unwrap();
                                ui.telemetry.mode = state.current_mode;
                                ui.last_update = Some(Instant::now());
                                ui.push_log(format!("Mode confirmed: {:?}", state.current_mode));
                            }
                            // Request a retransmit if state from mode ack does not match or was corrupted
                            else {
                                ctx.mode_retransmit_request = DroneToRunnerMessageType::ModeChangeAck;
                                let pkt = mode_request_retransmit_msg();
                                comm.send(&pkt).await;
                                let mut ui = ui_state.lock().unwrap();
                                ui.push_log("Mode ack mismatch, requesting retransmit");
                            }
                        },
                        DroneToRunnerMessageType::TelemetryData => {
                            if let Some(decoded) = resolve_telemetry_data(&ctx.payload_buf) {
                                let mut ui = ui_state.lock().unwrap();
                                ui.telemetry.mode = decoded.mode;
                                ui.telemetry.yaw = decoded.yaw;
                                ui.telemetry.filter_yaw = decoded.yaw;
                                ui.telemetry.dmp_yaw = decoded.dmp_yaw;
                                ui.telemetry.pitch = decoded.pitch;
                                ui.telemetry.roll = decoded.roll;
                                ui.telemetry.dmp_pitch = decoded.dmp_pitch;
                                ui.telemetry.dmp_roll = decoded.dmp_roll;
                                ui.telemetry.target_yaw = decoded.target_yaw;
                                ui.telemetry.target_pitch = decoded.target_pitch;
                                ui.telemetry.target_roll = decoded.target_roll;
                                ui.telemetry.target_lift = decoded.target_lift;
                                ui.telemetry.motor_1 = decoded.motor_1;
                                ui.telemetry.motor_2 = decoded.motor_2;
                                ui.telemetry.motor_3 = decoded.motor_3;
                                ui.telemetry.motor_4 = decoded.motor_4;
                                ui.telemetry.height_est = decoded.height_est;
                                ui.telemetry.height_target = decoded.height_target;
                                if let Some(count) = decoded.unexpected_tick_count {
                                    ui.unexpected_tick_count += count as u64;
                                }
                                if let Some(count) = decoded.drone_hamming_error_count {
                                    ui.drone_hamming_error_count += count as u64;
                                }
                                if let Some(count) = decoded.drone_bad_msg_type_count {
                                    ui.drone_bad_msg_type_count += count as u64;
                                }
                                ui.push_sample(
                                    decoded.yaw,
                                    decoded.target_yaw,
                                    decoded.pitch,
                                    decoded.target_pitch,
                                    decoded.roll,
                                    decoded.target_roll,
                                );
                                ui.received_packets += 1;
                                ui.last_update = Some(Instant::now());
                            } else {
                                let mut ui = ui_state.lock().unwrap();
                                ui.hamming_error_count += 1;
                            }
                        },
                        DroneToRunnerMessageType::ModeRetransmit => {
                            let mut state = target_controller_state.lock().unwrap();
                            let (success, mode) = resolve_mode_retransmit(state.requested_mode, &ctx.payload_buf);
                            if success {
                                state.current_mode = state.requested_mode;
                                state.mode_is_valid = true;
                                let mut ui = ui_state.lock().unwrap();
                                ui.telemetry.mode = state.current_mode;
                                ui.last_update = Some(Instant::now());
                                ui.push_log(format!("Mode retransmit confirmed: {:?}", state.current_mode));
                            }
                            // If a retransmit failed, we panic if it was an ack, otherwise we force the result through (panic if decoding failed)
                            else {
                                if ctx.mode_retransmit_request == DroneToRunnerMessageType::ModeChangeAck {
                                    let pkt = mode_change_msg(FlightMode::Panic);
                                    comm.send(&pkt).await;
                                    state.current_mode = FlightMode::Panic;
                                    state.mode_is_valid = true;
                                    state.requested_mode = FlightMode::Panic;
                                    let mut ui = ui_state.lock().unwrap();
                                    ui.telemetry.mode = FlightMode::Panic;
                                    ui.last_update = Some(Instant::now());
                                    ui.push_log("Mode retransmit failed, forcing panic");
                                }
                                else {
                                    state.current_mode = mode;
                                    state.mode_is_valid = true;
                                    state.requested_mode = mode;
                                    let mut ui = ui_state.lock().unwrap();
                                    ui.telemetry.mode = mode;
                                    ui.last_update = Some(Instant::now());
                                    ui.push_log(format!("Mode corrected from retransmit: {:?}", mode));

                                    if mode == FlightMode::Panic {
                                        let pkt = mode_change_msg(FlightMode::Panic);
                                        comm.send(&pkt).await;
                                    }
                                }
                            }
                        }
                        DroneToRunnerMessageType::ModeChangeRejected => {
                            let mut state = target_controller_state.lock().unwrap();
                            let new_mode = resolve_mode_change_rejected(&ctx.payload_buf);
                            if new_mode.is_none() {
                                ctx.mode_retransmit_request = DroneToRunnerMessageType::ModeChangeRejected;
                                let pkt = mode_request_retransmit_msg();
                                comm.send(&pkt).await;
                                let mut ui = ui_state.lock().unwrap();
                                ui.push_log("Mode rejection decode failed, requesting retransmit");
                            }
                            else {
                                // Sanity check mode
                                if state.current_mode.allowed_transition(new_mode.unwrap()) || state.current_mode == new_mode.unwrap() {
                                    state.current_mode = new_mode.unwrap();
                                    state.requested_mode = new_mode.unwrap();
                                    state.mode_is_valid = true;
                                    let mut ui = ui_state.lock().unwrap();
                                    ui.telemetry.mode = state.current_mode;
                                    ui.last_update = Some(Instant::now());
                                    ui.push_log(format!("Mode rejected, drone stayed in {:?}", state.current_mode));
                                }
                                // If sanity check fails, then we do one retransmit
                                else {
                                    ctx.mode_retransmit_request = DroneToRunnerMessageType::ModeChangeRejected;
                                    let pkt = mode_request_retransmit_msg();
                                    comm.send(&pkt).await;
                                    let mut ui = ui_state.lock().unwrap();
                                    ui.push_log("Invalid rejected-mode transition, requesting retransmit");
                                }
                            }
                        }
                        DroneToRunnerMessageType::KPDValuesChanged => {
                            // Decode new P/D value
                            let new_value = decode_f32_from_buf(&ctx.payload_buf, 1);
                            if new_value.is_some() {
                                // Take the first byte to see which value was adjusted
                                let decoded_type = decode8(ctx.payload_buf[0]);
                                match decoded_type {
                                    DecodeResult8::NoError { data } | DecodeResult8::Corrected { data, .. } => {
                                        match PidAdjustmentType::try_from(data) {
                                            Ok(adjustment_type) => {
                                                let mut ui = ui_state.lock().unwrap();
                                                match adjustment_type {
                                                    PidAdjustmentType::YawControlP => {
                                                        ui.telemetry.yaw_control_p = Some(new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::PitchControlP => {
                                                        ui.telemetry.pitch_control_p = Some(new_value.unwrap());        
                                                    }
                                                    PidAdjustmentType::PitchControlD => {
                                                        ui.telemetry.pitch_control_d = Some(new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::RollControlP => {
                                                        ui.telemetry.roll_control_p = Some(new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::RollControlD => {
                                                        ui.telemetry.roll_control_d = Some(new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::HeightControlP => {
                                                        ui.telemetry.height_control_p = Some(new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::HeightControlD => {
                                                        ui.telemetry.height_control_d = Some(new_value.unwrap());
                                                    }
                                                }
                                            }
                                            Err(_) => {
                                                let mut ui = ui_state.lock().unwrap();
                                                ui.push_log("Decoded PID adjustment type is invalid");
                                            }
                                        }
                                    }
                                    DecodeResult8::Uncorrectable => {
                                        let mut ui = ui_state.lock().unwrap();
                                        ui.push_log("Failed to decode PID adjustment type");
                                    }
                                }
                            }
                            else {
                                let mut ui = ui_state.lock().unwrap();
                                ui.push_log("Failed to decode PID adjustment value");
                            }
                        }
                        DroneToRunnerMessageType::ErrorMessage => {
                            let msg_length = ctx.payload_buf[0] as usize;
                            let msg = &ctx.payload_buf[1..1 + msg_length];
                            let msg_string: String = String::from_utf8(msg.to_vec()).unwrap();
                            let one_line = msg_string.replace("\n", "").replace("\r", "");
                            let mut ui = ui_state.lock().unwrap();
                            ui.push_log(one_line);
                        }
                        _ => panic!("Trying to resolve message payload for {:?}. This message type is not expected to have a payload. Or it was not added to the FSM correctly.", ctx.ongoing_message),
                    }

                    ctx.rx_state = RxState::WaitSync;
                    ctx.ongoing_message_bytes_retrieved = 0usize;
                    ctx.ongoing_message = DroneToRunnerMessageType::Invalid;
                    ctx.ongoing_payload_size = 0usize;
                }
            }
        }
    }
}

struct DecodedTelemetry {
    mode: FlightMode,
    yaw: Option<f32>,
    dmp_yaw: Option<f32>,
    pitch: Option<f32>,
    roll: Option<f32>,
    dmp_pitch: Option<f32>,
    dmp_roll: Option<f32>,
    target_yaw: Option<f32>,
    target_pitch: Option<f32>,
    target_roll: Option<f32>,
    target_lift: Option<f32>,
    motor_1: Option<u16>,
    motor_2: Option<u16>,
    motor_3: Option<u16>,
    motor_4: Option<u16>,
    height_est: Option<f32>,
    height_target: Option<f32>,
    unexpected_tick_count: Option<u16>,
    drone_hamming_error_count: Option<u16>,
    drone_bad_msg_type_count: Option<u16>,
}

pub fn handle_message_type(
    msg_type: DroneToRunnerMessageType,
) -> (RxState, DroneToRunnerMessageType, usize, usize) {
    match msg_type {
        DroneToRunnerMessageType::ModeChangeAck => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::ModeChangeAck,
            0,
            DroneToRunnerMessageType::ModeChangeAck.payload_bytes(),
        ),
        DroneToRunnerMessageType::TelemetryData => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::TelemetryData,
            0,
            DroneToRunnerMessageType::TelemetryData.payload_bytes(),
        ),
        DroneToRunnerMessageType::ModeRetransmit => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::ModeRetransmit,
            0,
            DroneToRunnerMessageType::ModeRetransmit.payload_bytes(),
        ),
        DroneToRunnerMessageType::KPDValuesChanged => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::KPDValuesChanged,
            0,
            DroneToRunnerMessageType::KPDValuesChanged.payload_bytes(),
        ),
        DroneToRunnerMessageType::ToggleCommTypeAck => (
            RxState::WaitSync,
            DroneToRunnerMessageType::ToggleCommTypeAck,
            0,
            DroneToRunnerMessageType::ToggleCommTypeAck.payload_bytes(),
        ),
        DroneToRunnerMessageType::ToggleCommTypeRejected => (
            RxState::WaitSync,
            DroneToRunnerMessageType::ToggleCommTypeRejected,
            0,
            DroneToRunnerMessageType::ToggleCommTypeRejected.payload_bytes(),
        ),
        DroneToRunnerMessageType::PanicComplete => (
            RxState::WaitSync,
            DroneToRunnerMessageType::PanicComplete,
            0,
            0,
        ),
        DroneToRunnerMessageType::ErrorMessage => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::ErrorMessage,
            0,
            DroneToRunnerMessageType::ErrorMessage.payload_bytes(),
        ),
        DroneToRunnerMessageType::ModeChangeRejected => (
            RxState::WaitForCompletePayload,
            DroneToRunnerMessageType::ModeChangeRejected,
            0,
            DroneToRunnerMessageType::ModeChangeRejected.payload_bytes(),
        ),
        DroneToRunnerMessageType::Panic => (
            RxState::WaitSync,
            DroneToRunnerMessageType::Panic,
            0,
            0,
        ),
        DroneToRunnerMessageType::YPRLiftTargetChangeAck | DroneToRunnerMessageType::Invalid => (
            RxState::WaitSync,
            msg_type,
            0,
            0,
        ),
    }
}

// If the mode received from this fails for any reason, we do ONE retransmit
// If that retransmit fails as well, then we will send a message to go to panic
pub fn resolve_mode_change_ack(expected_mode: FlightMode, payload_buf: &[u8; 255]) -> bool {
    let mode_result = decode8(payload_buf[0]);
    match mode_result {
        DecodeResult8::NoError { data: mode_data } => {
            let mode = FlightMode::try_from(mode_data);
            if mode.is_ok() {
                let received_mode = mode.unwrap();
                received_mode == expected_mode
            } else {
                false
            }
        }
        DecodeResult8::Corrected {
            data: mode_data,
            corrected_bit: _corrected_bit,
        } => {
            let mode = FlightMode::try_from(mode_data);
            if mode.is_ok() {
                let received_mode = mode.unwrap();
                received_mode == expected_mode
            } else {
                false
            }
        }
        DecodeResult8::Uncorrectable => false,
    }
}

fn is_expected_mode(mode: Result<FlightMode, ()>, expected_mode: FlightMode) -> (bool, FlightMode) {
    if mode.is_ok() {
        let received_mode = mode.unwrap();
        if received_mode == expected_mode {
            (true, expected_mode)
        } else {
            (false, received_mode)
        }
    } else {
        (false, FlightMode::Panic)
    }
}

pub fn resolve_mode_retransmit(
    expected_mode: FlightMode,
    payload_buf: &[u8; 255],
) -> (bool, FlightMode) {
    let mode_result = decode8(payload_buf[0]);
    match mode_result {
        DecodeResult8::NoError { data: mode_data } => {
            let mode = FlightMode::try_from(mode_data);
            is_expected_mode(mode, expected_mode)
        }
        DecodeResult8::Corrected {
            data: mode_data,
            corrected_bit: _corrected_bit,
        } => {
            let mode = FlightMode::try_from(mode_data);
            is_expected_mode(mode, expected_mode)
        }
        DecodeResult8::Uncorrectable => (false, FlightMode::Panic),
    }
}

pub fn resolve_mode_change_rejected(payload_buf: &[u8; 255]) -> Option<FlightMode> {
    let mode_result = decode8(payload_buf[0]);
    match mode_result {
        DecodeResult8::NoError { data: mode_data } => {
            let mode = FlightMode::try_from(mode_data);
            if mode.is_ok() {
                let received_mode = mode.unwrap();
                Some(received_mode)
            } else {
                None
            }
        }
        DecodeResult8::Corrected {
            data: mode_data,
            corrected_bit: _corrected_bit,
        } => {
            let mode = FlightMode::try_from(mode_data);
            if mode.is_ok() {
                let received_mode = mode.unwrap();
                Some(received_mode)
            } else {
                None
            }
        }
        DecodeResult8::Uncorrectable => None,
    }
}

fn resolve_telemetry_data(payload_buf: &[u8; 255]) -> Option<DecodedTelemetry> {
    let mode_data = match decode8(payload_buf[0]) {
        DecodeResult8::NoError { data } => data,
        DecodeResult8::Corrected { data, .. } => data,
        DecodeResult8::Uncorrectable => return None,
    };
    let mode = FlightMode::try_from(mode_data).ok()?;
    let yaw = decode_f32_from_buf(payload_buf, 1);
    let dmp_yaw = decode_f32_from_buf(payload_buf, 57);
    let pitch = decode_f32_from_buf(payload_buf, 6);
    let roll = decode_f32_from_buf(payload_buf, 11);

    let target_yaw = decode_f32_from_buf(payload_buf, 16);
    let target_pitch = decode_f32_from_buf(payload_buf, 21);
    let target_roll = decode_f32_from_buf(payload_buf, 26);
    let target_lift = decode_f32_from_buf(payload_buf, 31);

    let motor_1 = decode_u16_from_buf(payload_buf, 36);
    let motor_2 = decode_u16_from_buf(payload_buf, 39);
    let motor_3 = decode_u16_from_buf(payload_buf, 42);
    let motor_4 = decode_u16_from_buf(payload_buf, 45);
    let unexpected_tick_count = decode_u16_from_buf(payload_buf, 48);
    let drone_hamming_error_count = decode_u16_from_buf(payload_buf, 51);
    let drone_bad_msg_type_count = decode_u16_from_buf(payload_buf, 54);
    let dmp_pitch = decode_f32_from_buf(payload_buf, 62);
    let dmp_roll = decode_f32_from_buf(payload_buf, 67);

    let height_est = decode_f32_from_buf(payload_buf, 72);
    let height_target = decode_f32_from_buf(payload_buf, 77);

    Some(DecodedTelemetry {
        mode,
        yaw,
        dmp_yaw,
        pitch,
        roll,
        dmp_pitch,
        dmp_roll,
        target_yaw,
        target_pitch,
        target_roll,
        target_lift,
        motor_1,
        motor_2,
        motor_3,
        motor_4,
        height_est,
        height_target,
        unexpected_tick_count,
        drone_hamming_error_count,
        drone_bad_msg_type_count,
    })
}

pub fn mode_change_msg(mode: FlightMode) -> [u8; 3] {
    let mut pkt = [0u8; 3];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::ModeChange as u8);

    pkt[2] = encode8(mode as u8);

    pkt
}

pub fn mode_request_retransmit_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::ModeRequestRetransmit as u8);

    pkt
}

pub fn yprl_target_change_msg(yaw: f32, pitch: f32, roll: f32, lift: f32) -> [u8; 22] {
    let mut pkt = [0u8; 22];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::YPRLiftTargetChange as u8);

    write_encoded_u32(&mut pkt, 2, encode32(yaw.to_bits()));
    write_encoded_u32(&mut pkt, 7, encode32(pitch.to_bits()));
    write_encoded_u32(&mut pkt, 12, encode32(roll.to_bits()));
    write_encoded_u32(&mut pkt, 17, encode32(lift.to_bits()));

    pkt
}

pub fn change_pid_value_msg(change_type: PidAdjustmentType, new_value: f32) -> [u8; 8] {
    let mut pkt = [0u8; 8];
    
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::AdjustPidValue as u8);
    
    pkt[2] = encode8(change_type as u8);
    write_encoded_u32(&mut pkt, 3, encode32(new_value.to_bits()));
    
    pkt
}

pub fn heartbeat_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::Heartbeat as u8);

    pkt
}

pub fn toggle_comm_type_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(RunnerToDroneMessageType::ToggleCommType as u8);

    pkt
}
