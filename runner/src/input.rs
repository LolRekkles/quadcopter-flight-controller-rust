use common_lib::mode_fsm::FlightMode;
use crossterm::event::{KeyCode, KeyModifiers};
use gilrs::EventType;

#[derive(Debug)]
pub struct TargetControllerState {
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    pub lift: f32,
    pub current_mode: FlightMode,
    pub requested_mode: FlightMode,
    pub mode_is_valid: bool,
    pub trim_lift_offset: f32,
    pub trim_yaw_offset: f32,
    pub trim_pitch_offset: f32,
    pub trim_roll_offset: f32,
    pub yaw_control_p_offset: f32,
    pub yaw_control_p_updated: bool,
    pub pitch_control_p_offset: f32,
    pub pitch_control_p_updated: bool,
    pub pitch_control_d_offset: f32,
    pub pitch_control_d_updated: bool,
    pub roll_control_p_offset: f32,
    pub roll_control_p_updated: bool,
    pub roll_control_d_offset: f32,
    pub roll_control_d_updated: bool,
    pub height_control_p_offset: f32,
    pub height_control_p_updated: bool,
    pub height_control_d_offset: f32,
    pub height_control_d_updated: bool,
    pub previous_lift: f32,
    pub previous_mode: FlightMode,
}

pub enum InputEvent {
    ChangeModeTo(FlightMode),
    ToggleCommType,
    Exit,
    None,

    AxisRoll(f32),
    AxisPitch(f32),
    AxisYaw(f32),
    AxisLift(f32),

    TrimRollTotalOffset(f32),
    TrimPitchTotalOffset(f32),
    TrimYawTotalOffset(f32),
    TrimLiftTotalOffset(f32),

    TrimYawControlPTotalOffset(f32),
    PitchControlPTotalOffset(f32),
    PitchControlDTotalOffset(f32),
    RollControlPTotalOffset(f32),
    RollControlDTotalOffset(f32),
    HeightControlPTotalOffset(f32),
    HeightControlDTotalOffset(f32),
}

// TODO: change how much we want to increase the values when pressing a key
pub const TRIM_LIFT_STEP: f32 = 0.1;
pub const TRIM_ROLL_STEP: f32 = 0.1;
pub const TRIM_PITCH_STEP: f32 = 0.1;
pub const TRIM_YAW_STEP: f32 = 0.1;
pub const CONTROL_STEP: f32 = 0.001;

pub fn check_keyboard_input(code: KeyCode, modifiers: KeyModifiers) -> InputEvent {
    if modifiers.contains(KeyModifiers::CONTROL) {
        return match code {
            KeyCode::Char('c') => InputEvent::Exit,
            _ => InputEvent::None,
        };
    }

    match code {
        KeyCode::Esc | KeyCode::Char(' ') => InputEvent::ChangeModeTo(FlightMode::Panic),

        KeyCode::Char('0') => InputEvent::ChangeModeTo(FlightMode::Safe),
        KeyCode::Char('1') => InputEvent::ChangeModeTo(FlightMode::Panic),
        KeyCode::Char('2') => InputEvent::ChangeModeTo(FlightMode::Manual),
        KeyCode::Char('3') => InputEvent::ChangeModeTo(FlightMode::Calibration),
        KeyCode::Char('4') => InputEvent::ChangeModeTo(FlightMode::YawControl),
        KeyCode::Char('5') => InputEvent::ChangeModeTo(FlightMode::FullControl),
        KeyCode::Char('6') => InputEvent::ChangeModeTo(FlightMode::RawSensorsFullControl),
        KeyCode::Char('7') => InputEvent::ChangeModeTo(FlightMode::HeightControlMode),
        KeyCode::Char('8') => InputEvent::ToggleCommType,
        KeyCode::Char('a') => InputEvent::TrimLiftTotalOffset(TRIM_LIFT_STEP),
        KeyCode::Char('z') => InputEvent::TrimLiftTotalOffset(-TRIM_LIFT_STEP),

        KeyCode::Left => InputEvent::TrimRollTotalOffset(TRIM_ROLL_STEP),
        KeyCode::Right => InputEvent::TrimRollTotalOffset(-TRIM_ROLL_STEP),

        KeyCode::Up => InputEvent::TrimPitchTotalOffset(-TRIM_PITCH_STEP),
        KeyCode::Down => InputEvent::TrimPitchTotalOffset(TRIM_PITCH_STEP),

        KeyCode::Char('q') => InputEvent::TrimYawTotalOffset(-TRIM_YAW_STEP),
        KeyCode::Char('w') => InputEvent::TrimYawTotalOffset(TRIM_YAW_STEP),

        KeyCode::Char('u') => InputEvent::TrimYawControlPTotalOffset(CONTROL_STEP),
        KeyCode::Char('j') => InputEvent::TrimYawControlPTotalOffset(-CONTROL_STEP),

        // Pitch
        KeyCode::Char('i') => InputEvent::PitchControlPTotalOffset(CONTROL_STEP),
        KeyCode::Char('k') => InputEvent::PitchControlPTotalOffset(-CONTROL_STEP),

        KeyCode::Char('o') => InputEvent::PitchControlDTotalOffset(CONTROL_STEP),
        KeyCode::Char('l') => InputEvent::PitchControlDTotalOffset(-CONTROL_STEP),

        // Roll
        KeyCode::Char('p') => InputEvent::RollControlPTotalOffset(CONTROL_STEP),
        KeyCode::Char(';') => InputEvent::RollControlPTotalOffset(-CONTROL_STEP),

        KeyCode::Char('[') => InputEvent::RollControlDTotalOffset(CONTROL_STEP),
        KeyCode::Char('\'') => InputEvent::RollControlDTotalOffset(-CONTROL_STEP),
        
        // Height
        KeyCode::Char('d') => InputEvent::HeightControlPTotalOffset(CONTROL_STEP),
        KeyCode::Char('c') => InputEvent::HeightControlPTotalOffset(-CONTROL_STEP),
        
        KeyCode::Char('f') => InputEvent::HeightControlDTotalOffset(CONTROL_STEP),
        KeyCode::Char('v') => InputEvent::HeightControlDTotalOffset(-CONTROL_STEP),

        _ => InputEvent::None,
    }
}

// LeftStickY: forward (positive) and backward (negative) (pitch)
// LeftStickX: for moving left (negative) to right (positive) (roll)
// RightZ: for rotating(yaw): clockwise (positive), counter-clockwise (negative)
// throttle (code 6): up (+) (negative) (-) (positive)
// Fire button (code 288) is binary (0 or 1)
pub fn check_joystick_input(event: EventType) -> InputEvent {
    match event {
        EventType::AxisChanged(axis, value, _) => {
            match axis {
                gilrs::Axis::LeftStickX => {
                    //println!("Roll: {}", value);
                    InputEvent::AxisRoll(value)
                }

                gilrs::Axis::LeftStickY => {
                    //println!("Pitch: {}", value);
                    InputEvent::AxisPitch(value)
                }

                gilrs::Axis::RightZ => {
                    //println!("Yaw: {}", value);
                    InputEvent::AxisYaw(value * 5.0)
                }

                // throttle
                gilrs::Axis::Unknown => {
                    //println!("Throttle: {}", value);
                    InputEvent::AxisLift(value)
                }

                _ => InputEvent::None,
            }
        }

        EventType::ButtonPressed(_button, code) => {
            // 65824 is code for fire button
            if code.into_u32() == 65824 {
                // joystick fire button should lead to panic mode
                //println!("button pressed");
                InputEvent::ChangeModeTo(FlightMode::Panic)
            } else {
                InputEvent::None
            }
        }

        EventType::Disconnected => {
            // disconnecting the joystick should lead to panic mode
            InputEvent::ChangeModeTo(FlightMode::Panic)
        }
        _ => InputEvent::None,
    }
}
