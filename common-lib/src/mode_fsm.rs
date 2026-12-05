/// number of ticks the FSM stays in Panic before returning to Safe
pub const PANIC_DURATION_TICKS: u16 = 300;

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
#[repr(u8)]
pub enum FlightMode {
    // Do not use 0x0F as to reduce risk of potentially confounding with start byte
    // Only use lower 4 bits for flight mode types. If more are needed, we can extend the appropriate messages.
    Safe = 0x00,
    Panic = 0x01,
    Calibration = 0x03,
    YawControl = 0x04,
    Manual = 0x05,
    FullControl = 0x06,
    RawSensorsFullControl = 0x07,
    HeightControlMode = 0x08,
}

impl TryFrom<u8> for FlightMode {
    type Error = ();

    fn try_from(v: u8) -> Result<Self, Self::Error> {
        match v {
            0x00 => Ok(Self::Safe),
            0x01 => Ok(Self::Panic),
            0x03 => Ok(Self::Calibration),
            0x04 => Ok(Self::YawControl),
            0x05 => Ok(Self::Manual),
            0x06 => Ok(Self::FullControl),
            0x07 => Ok(Self::RawSensorsFullControl),
            0x08 => Ok(Self::HeightControlMode),
            _ => Err(()),
        }
    }
}

impl FlightMode {
    // This function is used to represent whether the transition can ever be allowed to happen AT ALL.
    // This can pass, whereas for some reason the step function can fail to change the mode.
    // This is used to verify if a mode change request should even be emitted at all in the first place.
    pub fn allowed_transition(self, to_mode: FlightMode) -> bool {
        match self {
            FlightMode::Safe => [
                FlightMode::Safe,
                FlightMode::Panic,
                FlightMode::Manual,
                FlightMode::Calibration,
                FlightMode::YawControl,
                FlightMode::FullControl,
                FlightMode::RawSensorsFullControl,
            ]
            .contains(&to_mode),
            FlightMode::Panic => [FlightMode::Panic].contains(&to_mode),
            FlightMode::Manual => [FlightMode::Manual, FlightMode::Safe, FlightMode::Panic].contains(&to_mode),
            FlightMode::Calibration => [
                FlightMode::Safe,
                FlightMode::Panic,
                FlightMode::Manual,
                FlightMode::YawControl,
                FlightMode::FullControl,
                FlightMode::RawSensorsFullControl,
            ]
            .contains(&to_mode),
            FlightMode::YawControl => [FlightMode::Safe, FlightMode::Panic].contains(&to_mode),
            FlightMode::FullControl => [FlightMode::Safe, FlightMode::Panic, FlightMode::HeightControlMode].contains(&to_mode),
            FlightMode::RawSensorsFullControl => [FlightMode::Safe, FlightMode::Panic, FlightMode::HeightControlMode].contains(&to_mode),
            FlightMode::HeightControlMode => [FlightMode::Safe, FlightMode::Panic, FlightMode::FullControl, FlightMode::RawSensorsFullControl].contains(&to_mode),
        }
    }
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ModeEvent {
    Tick,                    // Periodic update that should only occur while in Panic mode
    RequestMode(FlightMode), // Request to switch to a specific mode
    DecodeError,             // Safety fallback in case of decode error
}

trait State {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, calibrated_dmp: bool, calibrated_raw: bool) -> &'static dyn State;
    fn mode(&self) -> FlightMode;
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum HeightControlPredecessor {
    DMP,
    Raw
}

struct SafeState;
struct PanicState;
struct ManualState;
struct CalibrationState;
struct YawControlState;
struct FullControlState;
struct RawSensorsFullControlState;
struct HeightControlState;

static SAFE_STATE: SafeState = SafeState;
static PANIC_STATE: PanicState = PanicState;
static MANUAL_STATE: ManualState = ManualState;
static CALIBRATION_STATE: CalibrationState = CalibrationState;
static YAW_CONTROL_STATE: YawControlState = YawControlState;
static FULL_CONTROL_STATE: FullControlState = FullControlState;
static RAW_SENSORS_FULL_CONTROL_STATE: RawSensorsFullControlState = RawSensorsFullControlState;
static HEIGHT_CONTROL_STATE: HeightControlState =  HeightControlState;

// Resets panic ticks whenever Panic is triggered
fn start_panic(panic_ticks_remaining: &mut u16) {
    *panic_ticks_remaining = PANIC_DURATION_TICKS;
}

impl State for SafeState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, calibrated_dmp: bool, calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in safe state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &SAFE_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Manual) => &MANUAL_STATE,
            ModeEvent::RequestMode(FlightMode::Calibration) => &CALIBRATION_STATE,
            ModeEvent::RequestMode(FlightMode::Safe) => &SAFE_STATE,
            ModeEvent::RequestMode(FlightMode::YawControl) => {
                // Only allow if calibration already occurred
                if calibrated_dmp {
                    return &YAW_CONTROL_STATE;
                }
                // Otherwise panic
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            },
            ModeEvent::RequestMode(FlightMode::FullControl) => {
                // Only allow if calibration already occurred
                if calibrated_dmp {
                    return &FULL_CONTROL_STATE;
                }
                // Otherwise panic
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::RawSensorsFullControl) => {
                // Only allow if calibration already occurred
                if calibrated_raw {
                    return &RAW_SENSORS_FULL_CONTROL_STATE;
                }
                // Otherwise panic
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            },
            ModeEvent::RequestMode(FlightMode::HeightControlMode) => {
                // Cannot go from safe to height control mode, only from full control or raw full control
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::Safe
    }
}

impl State for PanicState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            ModeEvent::Tick => {
                // Count down one tick at a time
                if *panic_ticks_remaining > 0 {
                    *panic_ticks_remaining -= 1;
                }
                // Timer expired, go back to safe
                if *panic_ticks_remaining == 0 {
                    &SAFE_STATE
                } else {
                    &PANIC_STATE
                }
            }
            // Decode error or another panic request will reset panic timer
            ModeEvent::DecodeError | ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Ignore all other mode requests while in panic
            ModeEvent::RequestMode(_) => &PANIC_STATE,
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::Panic
    }
}

impl State for ManualState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in manual state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &MANUAL_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // TODO:: For now we go through panic. In the future we may want to perform some kind of safety check, and then allow it.
            // Safety check: Motors are at 0? We are (within a small margin of zero) on the ground?
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Manual) => &MANUAL_STATE,
            // All other transitions are invalid from manual
            ModeEvent::RequestMode(_) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::Manual
    }
}

impl State for CalibrationState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in calibration state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &CALIBRATION_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Go through panic for safety before reaching safe
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Manual) => &MANUAL_STATE,
            ModeEvent::RequestMode(FlightMode::YawControl) => &YAW_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::FullControl) => &FULL_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::RawSensorsFullControl) => &RAW_SENSORS_FULL_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::Calibration) => &CALIBRATION_STATE,
            ModeEvent::RequestMode(FlightMode::HeightControlMode) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::Calibration
    }
}

impl State for YawControlState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in yaw control state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &YAW_CONTROL_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Go through panic for safety before reaching safe
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::YawControl) => &YAW_CONTROL_STATE,
            // All other transitions are invalid from yaw control
            ModeEvent::RequestMode(_) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::YawControl
    }
}

impl State for FullControlState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in full control state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &FULL_CONTROL_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Go through panic for safety before reaching safe
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::FullControl) => &FULL_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::HeightControlMode) => &HEIGHT_CONTROL_STATE,
            // All other transitions are invalid from full control
            ModeEvent::RequestMode(_) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::FullControl
    }
}

impl State for RawSensorsFullControlState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in raw full control state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &RAW_SENSORS_FULL_CONTROL_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Go through panic for safety before reaching safe
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::RawSensorsFullControl) => &RAW_SENSORS_FULL_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::HeightControlMode) => &HEIGHT_CONTROL_STATE,
            // All other transitions are invalid from raw sensors full control
            ModeEvent::RequestMode(_) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::RawSensorsFullControl
    }
}

impl State for HeightControlState {
    fn step(&self, event: ModeEvent, panic_ticks_remaining: &mut u16, _calibrated_dmp: bool, _calibrated_raw: bool) -> &'static dyn State {
        match event {
            // Tick should not occur while in height control state — counted by FlightFsm::handle_event
            ModeEvent::Tick => &HEIGHT_CONTROL_STATE,
            ModeEvent::DecodeError => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::Panic) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            // Go through panic for safety before reaching safe
            ModeEvent::RequestMode(FlightMode::Safe) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
            ModeEvent::RequestMode(FlightMode::FullControl) => &FULL_CONTROL_STATE,
            ModeEvent::RequestMode(FlightMode::RawSensorsFullControl) => &RAW_SENSORS_FULL_CONTROL_STATE,
            // All other transitions are invalid from raw sensors full control
            ModeEvent::RequestMode(_) => {
                start_panic(panic_ticks_remaining);
                &PANIC_STATE
            }
        }
    }

    fn mode(&self) -> FlightMode {
        FlightMode::HeightControlMode
    }
}

pub struct FlightFsm {
    state: &'static dyn State,
    panic_ticks_remaining: u16,
    unexpected_tick_count: u16,
}

impl FlightFsm {
    pub fn new() -> Self {
        Self {
            state: &SAFE_STATE,
            panic_ticks_remaining: 0,
            unexpected_tick_count: 0,
        }
    }

    pub fn handle_event(&mut self, event: ModeEvent, calibrated_dmp: bool, calibrated_raw: bool) -> Option<FlightMode> {
        if event == ModeEvent::Tick && self.state.mode() != FlightMode::Panic {
            self.unexpected_tick_count = self.unexpected_tick_count.saturating_add(1);
        }
        let initial_mode = self.state.mode();
        self.state = self.state.step(event, &mut self.panic_ticks_remaining, calibrated_dmp, calibrated_raw);
        if initial_mode != self.state.mode() {
            return Some(self.state.mode());
        }
        None
    }

    /// Returns the accumulated unexpected-tick count and resets it to zero.
    pub fn take_unexpected_tick_count(&mut self) -> u16 {
        let count = self.unexpected_tick_count;
        self.unexpected_tick_count = 0;
        count
    }

    pub fn mode(&self) -> FlightMode {
        self.state.mode()
    }

    pub fn panic_ticks_remaining(&self) -> u16 {
        self.panic_ticks_remaining
    }
}
