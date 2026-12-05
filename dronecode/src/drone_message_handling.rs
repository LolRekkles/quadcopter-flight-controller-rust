use alloc::string::String;
use core::cmp::{min, PartialEq};
use core::sync::atomic::{AtomicBool, Ordering};
use tudelft_quadrupel::led::{Green, Red, Yellow};
use tudelft_quadrupel::time::{set_tick_frequency, Instant};
use common_lib::encoding::{decode8, decode_f32_from_buf, encode16, encode32, encode8, write_encoded_u16, write_encoded_u32, DecodeResult8};
use common_lib::messaging::{DroneToRunnerMessageType, PidAdjustmentType, RunnerToDroneMessageType, RxState, SYNC_BYTE};
use common_lib::mode_fsm::FlightMode;
use tudelft_quadrupel::uart;
use common_lib::mode_fsm::*;
use tudelft_quadrupel::mpu::structs::{Accel, Gyro};
use crate::control::{CalibrationAccumulators, CalibrationFinalOffsets, PidControllers};
use crate::control::PD;
use crate::yaw_pitch_roll::YawPitchRoll;

const YPR_TICK_FREQUENCY: u64 = 100;
const RAW_TICK_FREQUENCY: u64 = 250;

/// Transport Selector

#[derive(Eq, PartialEq)]
pub enum CommTransport {
    Uart,
    Radio,
}

// Wraps both transports behind a single send/receive interface.

pub struct CommInterface {
    pub transport: CommTransport,
}

impl CommInterface {
    pub fn new() -> Self {
        Self { transport: CommTransport::Uart }
    }

    pub fn toggle(&mut self, ctx: &mut RxContext) {
        self.transport = match self.transport {
            CommTransport::Uart  => CommTransport::Radio,
            CommTransport::Radio => CommTransport::Uart,
        };
        // A partial message from the old transport must not bleed into the new
        // one, so reset the byte-level framing state machine on every switch.
        ctx.reset_framing();
    }

    pub fn send(&self, data: &[u8]) {
        match self.transport {
            CommTransport::Uart  => { let _ = uart::send_bytes(data); }
            CommTransport::Radio => unsafe { radio_send(data); }
        }
    }

    fn receive(&self, buf: &mut [u8; 255]) -> usize {
        match self.transport {
            CommTransport::Uart  => uart::receive_bytes(buf),
            CommTransport::Radio => unsafe { radio_try_receive(buf).unwrap_or(0) },
        }
    }
}

/// nRF51822 RADIO peripheral registers
// All registers are memory mapped
const RADIO_BASE: u32 = 0x4000_1000;

// TXEN – set to 1 to prepare device for transmission (TXIDLE)
// After writing 1, poll READY to know when TX is ready for START
const RADIO_TXEN: *mut u32 = (RADIO_BASE + 0x000) as *mut u32;

// RXEN - set to 1 to prepare device for receiving (RXIDLE)
// After writing 1, poll READY to know when TX is ready for START
const RADIO_RXEN: *mut u32 = (RADIO_BASE + 0x004) as *mut u32;

// START – begins the actual TX/RX operation (packet transmission or reception)
const RADIO_START: *mut u32 = (RADIO_BASE + 0x008) as *mut u32;

// DISABLE – immediately moves the radio to DISABLED state from any other state
// Poll DISABLED event to confirm.
const RADIO_DISABLE: *mut u32 = (RADIO_BASE + 0x010) as *mut u32;

// READY – set when the radio has finished ramping up (TXIDLE or RXIDLE state)
// Cleared by writing 0.
const RADIO_READY: *mut u32 = (RADIO_BASE + 0x100) as *mut u32;

// END – set when a packet has finished transmitting or has been fully received into the DMA buffer
const RADIO_END: *mut u32 = (RADIO_BASE + 0x10C) as *mut u32;

// DISABLED – set when the radio reaches the DISABLED state after a DISABLE task
const RADIO_DISABLED: *mut u32 = (RADIO_BASE + 0x110) as *mut u32;

// PACKETPTR – address of the DMA packet buffer in RAM. The radio reads from/writes to this address directly
const RADIO_PACKETPTR: *mut u32 = (RADIO_BASE + 0x504) as *mut u32;

// FREQUENCY – sets the radio channel as an offset in MHz above 2400 MHz
const RADIO_FREQUENCY: *mut u32 = (RADIO_BASE + 0x508) as *mut u32;

// TXPOWER – output power in dBm. 0x00 gives maximum
const RADIO_TXPOWER: *mut u32 = (RADIO_BASE + 0x50C) as *mut u32;

// MODE – selects the modulation and data rate.
//      0 = NRF_1MBIT  (Nordic proprietary 1 Mbit/s GFSK)
//      1 = NRF_2MBIT
//      2 = NRF_250KBIT
//      3 = BLE_1MBIT
const RADIO_MODE: *mut u32 = (RADIO_BASE + 0x510) as *mut u32;

// PCNF0 – packet configuration register 0. Controls the length of the variable-length LENGTH field and the S0/S1 header fields
// that precede the payload on-air.
//       Bits  3:0  LFLEN - number of bits in the LENGTH field (we use 8)
//       Bit    8   S0LEN - 0 or 1 bytes of S0 header (we use 1, for msg type)
//       Bits 19:16 S1LEN - number of bits of S1 header (we use 0)
const RADIO_PCNF0: *mut u32 = (RADIO_BASE + 0x514) as *mut u32;

//  PCNF1 – packet configuration register 1.
//        Bits  7:0  MAXLEN  – maximum payload length in bytes (we use 255)
//        Bits 15:8  STATLEN – static length added to LENGTH field value (0)
//        Bits 18:16 BALEN   – base address length minus 1 byte (we use 4 → 5-byte addr)
//        Bit  24    ENDIAN  – 0 = little-endian (matches Cortex-M0)
//        Bit  25    WHITEEN – 1 = enable data whitening (reduces DC bias on-air)
const RADIO_PCNF1: *mut u32 = (RADIO_BASE + 0x518) as *mut u32;

// Address locations
const RADIO_BASE0: *mut u32 = (RADIO_BASE + 0x51C) as *mut u32;
const RADIO_PREFIX0: *mut u32 = (RADIO_BASE + 0x524) as *mut u32;
const RADIO_TXADDRESS: *mut u32 = (RADIO_BASE + 0x52C) as *mut u32;
const RADIO_RXADDRESSES: *mut u32 = (RADIO_BASE + 0x530) as *mut u32;

// CRCCNF – CRC configuration.
//        Bits 1:0  LEN      – CRC length in bytes (we use 3)
//        Bit   8   SKIPADDR – 1 = do not include the address bytes in the CRC
const RADIO_CRCCNF: *mut u32 = (RADIO_BASE + 0x534) as *mut u32;

// CRCPOLY – CRC polynomial (without the leading 1 bit)
const RADIO_CRCPOLY: *mut u32 = (RADIO_BASE + 0x538) as *mut u32;

// CRCINIT – CRC initial value
const RADIO_CRCINIT: *mut u32 = (RADIO_BASE + 0x53C) as *mut u32;

// STATE – read-only register showing the current radio state machine state.
//       0 = DISABLED, 1 = RXRU, 2 = RXIDLE, 3 = RX, 4 = RXDISABLE,
//       9 = TXRU, 10 = TXIDLE, 11 = TX, 12 = TXDISABLE
const RADIO_STATE: *const u32 = (RADIO_BASE + 0x550) as *const u32;

// CLOCK peripheral — needed to start HFCLK before RADIO can operate
const CLOCK_BASE: u32 = 0x4000_0000;
const CLOCK_HFCLKSTART: *mut u32 = (CLOCK_BASE + 0x000) as *mut u32;
const CLOCK_HFCLKSTARTED: *mut u32 = (CLOCK_BASE + 0x100) as *mut u32;

const MODE_NRF_1MBIT: u32 = 0;
const STATE_DISABLED: u32 = 0;
const RADIO_CHANNEL: u32 = 40; // 2440 MHz
const RADIO_ADDRESS_BASE: u32 = 0xDEAD_BEEF;
const RADIO_ADDRESS_PREFIX: u32 = 0xAB;
const MAX_PACKET: usize = 255;


// Double-buffered DMA receive buffers.  While the radio DMA writes into one buffer, the CPU processes the other, so we never lose a packet
static mut RX_BUF_A: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut RX_BUF_B: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
static mut TX_BUF: [u8; MAX_PACKET] = [0u8; MAX_PACKET];
// false = DMA currently writing into A; true = DMA currently writing into B
static RX_BUF_SELECT: AtomicBool = AtomicBool::new(false);

/// Radio methods
// The RADIO is initialised but left in RX standby; it only receives bytes when CommInterface::transport == CommTransport::Radio
pub fn radio_init() {
    unsafe {
        // Start the clock
        CLOCK_HFCLKSTART.write_volatile(1);
        while CLOCK_HFCLKSTARTED.read_volatile() == 0 {}
        CLOCK_HFCLKSTARTED.write_volatile(0);

        RADIO_MODE.write_volatile(MODE_NRF_1MBIT);

        RADIO_FREQUENCY.write_volatile(RADIO_CHANNEL);

        RADIO_TXPOWER.write_volatile(0x00);

        RADIO_PCNF0.write_volatile((8 << 0) | (1 << 8) | (0 << 16));
        RADIO_PCNF1.write_volatile((255 << 0) | (0 << 8) | (4 << 16) | (0 << 24) | (1 << 25));

        RADIO_BASE0.write_volatile(RADIO_ADDRESS_BASE);
        RADIO_PREFIX0.write_volatile(RADIO_ADDRESS_PREFIX);
        RADIO_TXADDRESS.write_volatile(0);
        RADIO_RXADDRESSES.write_volatile(1);

        RADIO_CRCCNF.write_volatile((3 << 0) | (1 << 8));
        RADIO_CRCPOLY.write_volatile(0x0000_065B);
        RADIO_CRCINIT.write_volatile(0x00AA_AA00);

        RX_BUF_A[0] = 0;
        RADIO_PACKETPTR.write_volatile(RX_BUF_A.as_ptr() as u32);
        radio_start_rx();
    }
}

unsafe fn radio_start_rx() {
    // Clear stale events so we do not see leftovers from the previous operation.
    RADIO_READY.write_volatile(0);
    RADIO_END.write_volatile(0);

    // Ramp up the receiver.
    RADIO_RXEN.write_volatile(1);

    // Wait for RXIDLE
    while RADIO_READY.read_volatile() == 0 {}
    RADIO_READY.write_volatile(0);

    // Begin receiving.  The radio will write an incoming packet into PACKETPTR
    RADIO_START.write_volatile(1);
}

unsafe fn radio_send(data: &[u8]) {
    let len = min(data.len(), MAX_PACKET - 1);

    // Stop the ongoing RX
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);

    // packet layout: byte 0 is the LENGTH field, bytes 1..=len are the payload
    TX_BUF[0] = len as u8;
    TX_BUF[1..=len].copy_from_slice(&data[..len]);
    RADIO_PACKETPTR.write_volatile(TX_BUF.as_ptr() as u32);
    RADIO_END.write_volatile(0);
    RADIO_READY.write_volatile(0);

    // Ramp up TX, wait for TXIDLE, then start.
    RADIO_TXEN.write_volatile(1);
    while RADIO_READY.read_volatile() == 0 {}
    RADIO_READY.write_volatile(0);
    RADIO_START.write_volatile(1);

    // Wait for the packet to finish transmitting.
    while RADIO_END.read_volatile() == 0 {}
    RADIO_END.write_volatile(0);

    // Disable TX.
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);

    // Re-arm RX on whichever buffer is not currently being processed.
    let use_a = !RX_BUF_SELECT.load(Ordering::Relaxed);
    let buf_ptr = if use_a { RX_BUF_A.as_ptr() } else { RX_BUF_B.as_ptr() };
    RADIO_PACKETPTR.write_volatile(buf_ptr as u32);
    radio_start_rx();
}

unsafe fn radio_try_receive(out: &mut [u8; MAX_PACKET]) -> Option<usize> {
    // Return None if we don't have a complete packet
    if RADIO_END.read_volatile() == 0 {
        return None;
    }
    RADIO_END.write_volatile(0);

    // Determine which buffer the DMA just finished writing into and switch to the other
    let current_is_a = !RX_BUF_SELECT.load(Ordering::Relaxed);
    let (src, next_ptr) = if current_is_a {
        RX_BUF_SELECT.store(true, Ordering::Relaxed);
        RX_BUF_B[0] = 0;
        RADIO_PACKETPTR.write_volatile(RX_BUF_B.as_ptr() as u32);
        (&RX_BUF_A, RX_BUF_B.as_ptr())
    } else {
        RX_BUF_SELECT.store(false, Ordering::Relaxed);
        RX_BUF_A[0] = 0;
        RADIO_PACKETPTR.write_volatile(RX_BUF_A.as_ptr() as u32);
        (&RX_BUF_B, RX_BUF_A.as_ptr())
    };

    // packet layout: byte 0 is the LENGTH field, bytes 1..=len are the payload
    let n = src[0] as usize;
    if n > 0 && n < MAX_PACKET {
        out[..n].copy_from_slice(&src[1..=n]);
    }

    // Disable and immediately re-arm RX on the new buffer
    RADIO_DISABLE.write_volatile(1);
    while RADIO_STATE.read_volatile() != STATE_DISABLED {}
    RADIO_DISABLED.write_volatile(0);
    RADIO_PACKETPTR.write_volatile(next_ptr as u32);
    radio_start_rx();

    Some(n)
}

/// RX Context

pub struct RxContext {
    rxbuf: [u8; 255],
    rx_state: RxState,
    ongoing_message: RunnerToDroneMessageType,
    ongoing_message_bytes_retrieved: usize,
    ongoing_payload_size: usize,
    payload_buf: [u8; 255],
    last_heartbeat: Instant,
    pub hamming_error_count: u16,
    pub bad_msg_type_count: u16,
}

impl RxContext {
    pub fn new() -> Self {
        Self {
            rxbuf: [0u8; 255],
            rx_state: RxState::WaitSync,
            ongoing_message: RunnerToDroneMessageType::Invalid,
            ongoing_message_bytes_retrieved: 0,
            ongoing_payload_size: 0,
            payload_buf: [0u8; 255],
            last_heartbeat: Instant::now(),
            hamming_error_count: 0,
            bad_msg_type_count: 0,
        }
    }

    pub fn take_hamming_error_count(&mut self) -> u16 {
        let v = self.hamming_error_count;
        self.hamming_error_count = 0;
        v
    }

    pub fn take_bad_msg_type_count(&mut self) -> u16 {
        let v = self.bad_msg_type_count;
        self.bad_msg_type_count = 0;
        v
    }

    pub fn get_last_heartbeat(&self) -> Instant {
        self.last_heartbeat
    }

    pub fn reset_framing(&mut self) {
        self.rx_state = RxState::WaitSync;
        self.ongoing_message = RunnerToDroneMessageType::Invalid;
        self.ongoing_message_bytes_retrieved = 0;
        self.ongoing_payload_size = 0;
    }
}

/// Common message handling

pub fn process_comm(
    comm: &mut CommInterface,
    ctx: &mut RxContext,
    flight_fsm: &mut FlightFsm,
    height_control_predecessor: &mut HeightControlPredecessor,
    yaw_target: &mut f32,
    pitch_target: &mut f32,
    roll_target: &mut f32,
    lift_target: &mut f32,
    height_target: &mut Option<f32>,
    calibration_accumulators: &mut CalibrationAccumulators,
    calibration_offsets: &mut CalibrationFinalOffsets,
    pid_controllers: &mut PidControllers,
    ypr: &mut Option<YawPitchRoll>,
    accel: &mut Option<Accel>,
    gyro: &mut Option<Gyro>,
    yaw_est: &mut Option<f32>,
    pitch_est: &mut Option<f32>,
    roll_est: &mut Option<f32>,
    height_est: &mut Option<f32>,
    tick_frequency: &mut u64,
    heartbeat_started: &mut bool,
) {
    if !uart::is_initialized() {
        return;
    }

    let n = comm.receive(&mut ctx.rxbuf);
    let rxbuf_snapshot = ctx.rxbuf;

    for &b in &rxbuf_snapshot[..n] {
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
                match data.map(|d| RunnerToDroneMessageType::try_from(d)) {
                    Some(Ok(msg_type)) => {
                        let response_message: Option<DroneToRunnerMessageType>;
                        if msg_type == RunnerToDroneMessageType::Heartbeat {
                            ctx.last_heartbeat = Instant::now();
                            *heartbeat_started = true;
                        }
                        (ctx.rx_state, ctx.ongoing_message, ctx.ongoing_message_bytes_retrieved, ctx.ongoing_payload_size, response_message) = handle_message_type(msg_type, flight_fsm.mode());
                        if response_message.is_some() {
                            match response_message.unwrap() {
                                DroneToRunnerMessageType::ModeRetransmit => {
                                    let pkt = retransmit_mode_msg(flight_fsm.mode());
                                    comm.send(&pkt);
                                }
                                DroneToRunnerMessageType::ToggleCommTypeRejected => {
                                    let pkt = toggle_comm_type_rejected_msg();
                                    comm.send(&pkt);
                                }
                                DroneToRunnerMessageType::ToggleCommTypeAck => {
                                    let pkt = toggle_comm_type_ack_msg();
                                    comm.send(&pkt);

                                    comm.toggle(&mut *ctx);
                                }
                                _ => {
                                    panic!("Non-payload message {:?} requested unmapped immediate message response.", msg_type);
                                }
                            }
                        }
                    }
                    None => {
                        // Uncorrectable Hamming error in message type byte
                        ctx.hamming_error_count = ctx.hamming_error_count.saturating_add(1);
                        let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                        if mode_changed.is_some() {
                            change_mode_leds(mode_changed.unwrap());
                        }
                        ctx.rx_state = RxState::WaitSync;
                    }
                    Some(Err(_)) => {
                        // Byte decoded fine but is not a recognised message type
                        ctx.bad_msg_type_count = ctx.bad_msg_type_count.saturating_add(1);
                        let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                        if mode_changed.is_some() {
                            change_mode_leds(mode_changed.unwrap());
                        }
                        ctx.rx_state = RxState::WaitSync;
                    }
                }
            }
            RxState::WaitForCompletePayload => {
                ctx.payload_buf[ctx.ongoing_message_bytes_retrieved] = b;
                ctx.ongoing_message_bytes_retrieved += 1;
                if ctx.ongoing_message_bytes_retrieved == ctx.ongoing_payload_size {
                    match ctx.ongoing_message {
                        RunnerToDroneMessageType::YPRLiftTargetChange => {
                            if !resolve_yprl_target_change(&ctx.payload_buf, yaw_target, pitch_target, roll_target, lift_target) {
                                let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                if mode_changed.is_some() {
                                    change_mode_leds(mode_changed.unwrap());
                                }
                            }
                        }
                        RunnerToDroneMessageType::ModeChange => {
                            if let Some(mode) = resolve_mode_change(&ctx.payload_buf) {
                                let previous_mode = flight_fsm.mode();
                                let mut mode_changed = flight_fsm.handle_event(ModeEvent::RequestMode(mode), calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                if mode_changed.is_some() {
                                    // If we have just entered height control mode then we need to track what we entered from
                                    if mode_changed.unwrap() == FlightMode::HeightControlMode {
                                        if previous_mode == FlightMode::FullControl {
                                            *height_control_predecessor = HeightControlPredecessor::DMP;
                                        }
                                        else if previous_mode == FlightMode::RawSensorsFullControl {
                                            *height_control_predecessor = HeightControlPredecessor::Raw;
                                        }
                                        else {
                                            // Go to panic mode if we somehow entered height from something other than full control or raw. Should never happen, FSM shouldn't allow it anyway
                                            mode_changed = flight_fsm.handle_event(ModeEvent::RequestMode(FlightMode::Panic), calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                        }
                                    }

                                    change_mode_leds(mode_changed.unwrap());

                                    // If we have exited calibration mode, then update targets and reset accumulators
                                    if previous_mode == FlightMode::Calibration {
                                        calibration_offsets.set(calibration_accumulators);

                                        calibration_accumulators.reset();

                                        // Reset pid controllers so stale state doesn't corrupt first ticks of new mode
                                        pid_controllers.reset();
                                    }

                                    // If we have entered a mode that does not read accel and gyro then we mark them as invalid
                                    if [FlightMode::Safe, FlightMode:: Panic, FlightMode::Manual, FlightMode::YawControl, FlightMode::FullControl].contains(&mode_changed.unwrap()) {
                                        *gyro = None;
                                        *accel = None;
                                        *yaw_est = None;
                                        *pitch_est = None;
                                        *roll_est = None;

                                        set_tick_frequency(YPR_TICK_FREQUENCY);
                                        *tick_frequency = YPR_TICK_FREQUENCY;
                                    }

                                    // If we have entered a mode that does not read ypr then we mark it as invalid, and set telemetry to higher value
                                    if mode_changed.unwrap() == FlightMode::RawSensorsFullControl || mode_changed.unwrap() == FlightMode::HeightControlMode && *height_control_predecessor == HeightControlPredecessor::Raw {
                                        *ypr = None;
                                        set_tick_frequency(RAW_TICK_FREQUENCY);
                                        *tick_frequency = RAW_TICK_FREQUENCY;
                                    }

                                    // If we have just exited height control mode, then we need to erase the height target and height estimation
                                    if previous_mode != FlightMode::HeightControlMode {
                                        *height_target = None;
                                        *height_est = None;
                                    }
                                }

                                // Check if a successful mode change occurred and respond with the correct message
                                if flight_fsm.mode() == mode {
                                    let pkt = mode_change_ack_msg(flight_fsm.mode());
                                    comm.send(&pkt);
                                }
                                else {
                                    let pkt = mode_change_rejected_msg(flight_fsm.mode());
                                    comm.send(&pkt);
                                }
                            } else {
                                let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                if mode_changed.is_some() {
                                    change_mode_leds(mode_changed.unwrap());
                                }
                            }
                        }
                        RunnerToDroneMessageType::AdjustPidValue => {
                            // Decode new P/D value
                            let new_value = decode_f32_from_buf(&ctx.payload_buf, 1);
                            if new_value.is_some() {
                                // Take the first byte to see which value was adjusted
                                let decoded_type = decode8(ctx.payload_buf[0]);
                                match decoded_type {
                                    DecodeResult8::NoError { data } | DecodeResult8::Corrected { data, .. } => {
                                        match PidAdjustmentType::try_from(data) {
                                            Ok(adjustment_type) => {
                                                match adjustment_type {
                                                    PidAdjustmentType::YawControlP => {
                                                        pid_controllers.yaw.apply_pid_offset_change(PD::P, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::PitchControlP => {
                                                        pid_controllers.pitch.apply_pid_offset_change(PD::P, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::PitchControlD => {
                                                        pid_controllers.pitch.apply_pid_offset_change(PD::D, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::RollControlP => {
                                                        pid_controllers.roll.apply_pid_offset_change(PD::P, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::RollControlD => {
                                                        pid_controllers.roll.apply_pid_offset_change(PD::D, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::HeightControlP => {
                                                        pid_controllers.height.apply_pid_offset_change(PD::P, new_value.unwrap());
                                                    }
                                                    PidAdjustmentType::HeightControlD => {
                                                        pid_controllers.height.apply_pid_offset_change(PD::D, new_value.unwrap());
                                                    }
                                                }
                                            }
                                            Err(_) => {
                                                ctx.bad_msg_type_count = ctx.bad_msg_type_count.saturating_add(1);
                                                let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                                if mode_changed.is_some() {
                                                    change_mode_leds(mode_changed.unwrap());
                                                }
                                            }
                                        }
                                    }
                                    DecodeResult8::Uncorrectable => {
                                        ctx.hamming_error_count = ctx.hamming_error_count.saturating_add(1);
                                        let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                        if mode_changed.is_some() {
                                            change_mode_leds(mode_changed.unwrap());
                                        }
                                    }
                                }
                            }
                            else {
                                let mode_changed = flight_fsm.handle_event(ModeEvent::DecodeError, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                                if mode_changed.is_some() {
                                    change_mode_leds(mode_changed.unwrap());
                                }
                            }
                        }
                        _ => panic!("Trying to resolve message payload for {:?}. This message type is not expected to have a payload. Or it was not added to the FSM correctly.", ctx.ongoing_message),
                    }
                    ctx.ongoing_message_bytes_retrieved = 0usize;
                    ctx.ongoing_message = RunnerToDroneMessageType::Invalid;
                    ctx.ongoing_payload_size = 0usize;
                    ctx.rx_state = RxState::WaitSync;
                }
            }
        }
    }
}

pub fn handle_message_type(msg_type: RunnerToDroneMessageType, current_mode: FlightMode) -> (RxState, RunnerToDroneMessageType, usize, usize, Option<DroneToRunnerMessageType>) {
    match msg_type {
        RunnerToDroneMessageType::ModeChange => (
            RxState::WaitForCompletePayload,
            RunnerToDroneMessageType::ModeChange,
            0,
            RunnerToDroneMessageType::ModeChange.payload_bytes(),
            None
        ),
        RunnerToDroneMessageType::YPRLiftTargetChange => (
            RxState::WaitForCompletePayload,
            RunnerToDroneMessageType::YPRLiftTargetChange,
            0,
            RunnerToDroneMessageType::YPRLiftTargetChange.payload_bytes(),
            None
        ),
        RunnerToDroneMessageType::AdjustPidValue => (
            RxState::WaitForCompletePayload,
            RunnerToDroneMessageType::AdjustPidValue,
            0,
            RunnerToDroneMessageType::AdjustPidValue.payload_bytes(),
            None
        ),
        RunnerToDroneMessageType::ToggleCommType => {
            if current_mode == FlightMode::Safe {
                (
                    RxState::WaitSync,
                    RunnerToDroneMessageType::ToggleCommType,
                    0,
                    RunnerToDroneMessageType::ToggleCommType.payload_bytes(),
                    Some(DroneToRunnerMessageType::ToggleCommTypeAck)
                )
            }
            else {
                (
                    RxState::WaitSync,
                    RunnerToDroneMessageType::ToggleCommType,
                    0,
                    RunnerToDroneMessageType::ToggleCommType.payload_bytes(),
                    Some(DroneToRunnerMessageType::ToggleCommTypeRejected)
                )
            }
        }
        RunnerToDroneMessageType::Heartbeat => (
            RxState::WaitSync,
            RunnerToDroneMessageType::Heartbeat,
            0,
            RunnerToDroneMessageType::Heartbeat.payload_bytes(),
            None
        ),
        RunnerToDroneMessageType::Invalid => (
            RxState::WaitSync,
            RunnerToDroneMessageType::Invalid,
            0,
            0,
            None
        ),
        RunnerToDroneMessageType::ModeRequestRetransmit => (
            RxState::WaitSync,
            RunnerToDroneMessageType::ModeRequestRetransmit,
            0,
            0,
            Some(DroneToRunnerMessageType::ModeRetransmit)
        )
    }
}

pub fn resolve_mode_change(payload_buf: &[u8; 255]) -> Option<FlightMode> {
    let encoded_mode = payload_buf[0];

    let decoded_mode = match decode8(encoded_mode) {
        DecodeResult8::NoError { data } => data,
        DecodeResult8::Corrected { data, .. } => data,
        DecodeResult8::Uncorrectable => return None,
    };

    let mode = FlightMode::try_from(decoded_mode);
    if mode.is_ok() {
        return Some(mode.unwrap());
    }

    None
}

pub fn resolve_yprl_target_change(
    payload_buf: &[u8; 255],
    yaw_target: &mut f32,
    pitch_target: &mut f32,
    roll_target: &mut f32,
    lift_target: &mut f32,
) -> bool {
    let yaw   = decode_f32_from_buf(payload_buf, 0);
    let pitch = decode_f32_from_buf(payload_buf, 5);
    let roll  = decode_f32_from_buf(payload_buf, 10);
    let lift  = decode_f32_from_buf(payload_buf, 15);

    if let (Some(yaw), Some(pitch), Some(roll), Some(lift)) = (yaw, pitch, roll, lift) {
        *yaw_target = yaw;
        *pitch_target = pitch;
        *roll_target = roll;
        *lift_target = lift;
        true
    } else {
        false
    }
}

pub fn telemetry_msg(
    mode: FlightMode,
    yaw: f32,
    pitch: f32,
    roll: f32,
    yaw_target: f32,
    pitch_target: f32,
    roll_target: f32,
    lift_target: f32,
    motor_1: u16,
    motor_2: u16,
    motor_3: u16,
    motor_4: u16,
    dmp_yaw: f32,
    dmp_pitch: f32,
    dmp_roll: f32,
    height_est: f32,
    height_target: f32,
    unexpected_tick_count: u16,
    drone_hamming_error_count: u16,
    drone_bad_msg_type_count: u16,
) -> [u8; 84] {
    let encoded_mode: u8 = encode8(mode as u8);
    let mut pkt = [0u8; 84];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::TelemetryData as u8);

    // Mode
    pkt[2] = encoded_mode;

    // YPR
    write_encoded_u32(&mut pkt, 3,  encode32(yaw.to_bits()));
    write_encoded_u32(&mut pkt, 8,  encode32(pitch.to_bits()));
    write_encoded_u32(&mut pkt, 13, encode32(roll.to_bits()));

    // Targets
    write_encoded_u32(&mut pkt, 18, encode32(yaw_target.to_bits()));
    write_encoded_u32(&mut pkt, 23, encode32(pitch_target.to_bits()));
    write_encoded_u32(&mut pkt, 28, encode32(roll_target.to_bits()));
    write_encoded_u32(&mut pkt, 33, encode32(lift_target.to_bits()));

    // Motors (u16, 3 bytes each with Hamming(21,16)+parity)
    write_encoded_u16(&mut pkt, 38, encode16(motor_1));
    write_encoded_u16(&mut pkt, 41, encode16(motor_2));
    write_encoded_u16(&mut pkt, 44, encode16(motor_3));
    write_encoded_u16(&mut pkt, 47, encode16(motor_4));

    // FSM unexpected-tick counter
    write_encoded_u16(&mut pkt, 50, encode16(unexpected_tick_count));

    // Drone-side decode error counters
    write_encoded_u16(&mut pkt, 53, encode16(drone_hamming_error_count));
    write_encoded_u16(&mut pkt, 56, encode16(drone_bad_msg_type_count));

    // Reference angles from the DMP/quaternion path
    write_encoded_u32(&mut pkt, 59, encode32(dmp_yaw.to_bits()));
    write_encoded_u32(&mut pkt, 64, encode32(dmp_pitch.to_bits()));
    write_encoded_u32(&mut pkt, 69, encode32(dmp_roll.to_bits()));

    // Height
    write_encoded_u32(&mut pkt, 74, encode32(height_est.to_bits()));
    write_encoded_u32(&mut pkt, 79, encode32(height_target.to_bits()));

    pkt
}

pub fn retransmit_mode_msg(mode: FlightMode) -> [u8; 3] {
    let encoded_mode: u8 = encode8(mode as u8);
    let mut pkt = [0u8; 3];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ModeRetransmit as u8);

    // Mode
    pkt[2] = encoded_mode;

    pkt
}

pub fn toggle_comm_type_ack_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ToggleCommTypeAck as u8);

    pkt
}

pub fn toggle_comm_type_rejected_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ToggleCommTypeRejected as u8);

    pkt
}

pub fn mode_change_ack_msg(mode: FlightMode) -> [u8; 3] {
    let encoded_mode: u8 = encode8(mode as u8);
    let mut pkt = [0u8; 3];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ModeChangeAck as u8);

    // Mode
    pkt[2] = encoded_mode;

    pkt
}

pub fn mode_change_rejected_msg(mode: FlightMode) -> [u8; 3] {
    let encoded_mode: u8 = encode8(mode as u8);
    let mut pkt = [0u8; 3];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ModeChangeRejected as u8);

    // Mode
    pkt[2] = encoded_mode;

    pkt
}

pub fn panic_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::Panic as u8);

    pkt
}

pub fn panic_complete_msg() -> [u8; 2] {
    let mut pkt = [0u8; 2];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::PanicComplete as u8);

    pkt
}

pub fn error_msg(msg: String) -> [u8; 255] {
    let mut pkt = [0u8; 255];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::ErrorMessage as u8);

    pkt[2] = min(msg.len() as u8, 252);
    let mut i = 0;
    let msg_bytes = msg.as_bytes();
    while i < msg_bytes.len() && i < pkt.len() - 3 {
        pkt[i + 3] = msg_bytes[i];
        i += 1;
    }

    pkt
}

pub fn kpd_values_msg(pid_adjustment_type: PidAdjustmentType, new_value: f32) -> [u8; 8] {
    let mut pkt = [0u8; 8];

    // Comm
    pkt[0] = SYNC_BYTE;
    pkt[1] = encode8(DroneToRunnerMessageType::KPDValuesChanged as u8);

    pkt[2] = encode8(pid_adjustment_type as u8);
    write_encoded_u32(&mut pkt, 3, encode32(new_value.to_bits()));

    pkt
}

// TODO:: It would be much cleaner to include this in the step function of the FSM. However the quadrupel library uses ARM assembly so it cannot be used in the common lib.
// TODO:: We do not run a full scale FSM on the runner end, we use acks to confirm state updates. So it is possible to move the FSM to the dronecode and keep only FlightMode in common (and then refactor this).
// Blue is toggled on/off to represent that the drone is running (toggled every tick)
// Use Yellow, Red and Green to indicate modes
pub fn change_mode_leds(new_mode: FlightMode) {
    match new_mode {
        // Nothing on
        FlightMode::Safe => {
            Green.off();
            Yellow.off();
            Red.off();
        },
        // Only red
        FlightMode::Panic => {
            Green.off();
            Yellow.off();
            Red.on();
        },
        // Only green
        FlightMode::Manual => {
            Green.on();
            Yellow.off();
            Red.off();
        },
        // Yellow for calibration
        FlightMode::Calibration => {
            Green.off();
            Yellow.on();
            Red.off();
        },
        // Green and yellow for yaw control
        FlightMode::YawControl => {
            Green.on();
            Yellow.on();
            Red.off();
        }
        // Yellow and red for full control
        FlightMode::FullControl => {
            Green.off();
            Yellow.on();
            Red.on();
        }
        // Green, yellow, and red for raw sensors full control
        FlightMode::RawSensorsFullControl => {
            Green.on();
            Yellow.on();
            Red.on();
        }
        // Green and red for height control mode
        FlightMode::HeightControlMode => {
            Green.on();
            Yellow.off();
            Red.on();
        }
    }
}
