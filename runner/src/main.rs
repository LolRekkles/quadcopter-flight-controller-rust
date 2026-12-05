extern crate core;

mod dashboard;
mod input;
mod runner_message_handling;

use common_lib::mode_fsm::*;
use crossterm::event::{self, Event as CrosstermEvent, KeyEvent};
use crossterm::terminal::enable_raw_mode;

use dashboard::{start_dashboard_thread, UI};

use gilrs::{Event as GilrsEvent, Gilrs};
use input::*;
use runner_message_handling::*;
use std::env::args;
use std::path::PathBuf;
use std::process::{exit, Command};
use std::sync::*;
use std::sync::atomic::{AtomicBool, Ordering};
use std::thread;
use std::time::{Duration, Instant};
use shaddup::run_quietly;
use tudelft_serial_upload::serial2::SerialPort;
use tudelft_serial_upload::{upload_file_or_stop, PortSelector};
use common_lib::messaging::PidAdjustmentType;

const TARGET_EPSILON: f32 = 1e-4;
const JOYSTICK_THRESHOLD: f32 = 1e-2;

fn snap_to_zero(val: f32, thresh: f32) -> f32 {
    if val.abs() < thresh {
        0.0
    } else {
        val
    }
}

fn main() {
    let rt = tokio::runtime::Builder::new_current_thread()
        .enable_all()
        .build()
        .unwrap();
    let local = tokio::task::LocalSet::new();
    local.block_on(&rt, async_main());
}

async fn async_main() {
    enable_raw_mode().unwrap();

    let drone_file = args().nth(1);
    let port_drone = upload_file_or_stop(PortSelector::AutoManufacturer, drone_file);

    let dongle_file = args().nth(2);

    let mut serial = SerialPort::open(&port_drone, 115200).unwrap();
    serial.set_read_timeout(Duration::from_millis(20)).unwrap();
    serial.set_write_timeout(Duration::from_millis(20)).unwrap();

    // Initialize communication FSM on UART
    let comm: Arc<Mutex<CommInterface>> = Arc::new(Mutex::new(CommInterface::Uart(serial)));

    // Initialize communication RX context
    let mut rx = RxContext::new();
    let toggle_requested = Arc::new(AtomicBool::new(false));

    // Initialize target controller
    let target_controller_state = Arc::new(Mutex::new(TargetControllerState {
        yaw: 0.0,
        pitch: 0.0,
        roll: 0.0,
        lift: 0.0,
        current_mode: FlightMode::Safe,
        requested_mode: FlightMode::Safe,
        mode_is_valid: true,
        trim_lift_offset: 0.0,
        trim_yaw_offset: 0.0,
        trim_pitch_offset: 0.0,
        trim_roll_offset: 0.0,
        yaw_control_p_offset: 0.0,
        yaw_control_p_updated: false,
        pitch_control_p_offset: 0.0,
        pitch_control_p_updated: false,
        pitch_control_d_offset: 0.0,
        pitch_control_d_updated: false,
        roll_control_p_offset: 0.0,
        roll_control_p_updated: false,
        roll_control_d_offset: 0.0,
        roll_control_d_updated: false,
        height_control_p_offset: 0.0,
        height_control_p_updated: false,
        height_control_d_offset: 0.0,
        height_control_d_updated: false,
        previous_lift: 0.0, 
        previous_mode: FlightMode::Safe,
    }));
    let target_controller_state_input = Arc::clone(&target_controller_state);
    let ui_state = Arc::new(Mutex::new(UI::new()));
    let ui_state_input = Arc::clone(&ui_state);
    let _dashboard_handle = start_dashboard_thread(Arc::clone(&ui_state));

    let exit_requested = Arc::new(AtomicBool::new(false));
    let exit_requested_input = Arc::clone(&exit_requested);

    let (sender, receiver) = crossbeam_channel::bounded::<InputEvent>(256);

    let sender_joystick = sender.clone();
    let sender_keyboard = sender.clone();

    // joystick thread
    thread::spawn(move || {
        let mut gilrs = Gilrs::new().unwrap();

        // loop to check for event on joystick
        loop {
            while let Some(GilrsEvent { event, .. }) = gilrs.next_event() {
                let joystick_event = check_joystick_input(event);
                sender_joystick.send(joystick_event).ok();
            }
            // sample each 2ms from the joystick TODO: change the sample rate based on requirements
            thread::sleep(Duration::from_millis(2));
        }
    });

    // keyboard thread
    thread::spawn(move || loop {
        if let Ok(CrosstermEvent::Key(KeyEvent { code, modifiers, .. })) = event::read() {
            let keyboard_event = check_keyboard_input(code, modifiers);
            sender_keyboard.send(keyboard_event).ok();
        }
    });

    // input handling thread
    let toggle_requested_input = Arc::clone(&toggle_requested);
    thread::spawn(move || {
        loop {
            match receiver.recv() {
                // blocks until an event arrives
                Ok(input_event) => {
                    let mut state = target_controller_state_input.lock().unwrap();
                    match input_event {
                        InputEvent::Exit => {
                            if state.current_mode == FlightMode::Safe {
                                exit_requested_input.store(true, Ordering::Relaxed);
                            } else {
                                let mut ui = ui_state_input.lock().unwrap();
                                ui.push_log("Cannot exit: must be in Safe mode first (press 1)");
                            }
                        }
                        InputEvent::ChangeModeTo(to_mode) => {
                            // Safety check: if we are currently in safe mode or calibration mode, then we should not allow transition to another mode if at least a joystick input is nonzero
                            if [FlightMode::Safe, FlightMode::Calibration].contains(&state.current_mode)
                                && ![FlightMode::Safe, FlightMode::Panic].contains(&to_mode)
                                && (state.yaw != 0.0
                                    || state.pitch != 0.0
                                    || state.roll != 0.0
                                    || state.lift != 0.0)
                            {
                                // check whether the transition is allowed
                                let mut ui = ui_state_input.lock().unwrap();
                                ui.push_log(format!(
                                    "Refused {:?}: sticks not centered ({:.3}, {:.3}, {:.3}, {:.3})",
                                    to_mode, state.yaw, state.pitch, state.roll, state.lift
                                ));
                            } else {
                                // Check if event can even potentially be allowed
                                if state.current_mode.allowed_transition(to_mode) {
                                    state.requested_mode = to_mode;
                                    let mut ui = ui_state_input.lock().unwrap();
                                    ui.push_log(format!("Requested mode change to {:?}", to_mode));
                                } else {
                                    let mut ui = ui_state_input.lock().unwrap();
                                    ui.push_log(format!(
                                        "Invalid transition: {:?} -> {:?}",
                                        state.current_mode, to_mode
                                    ));
                                }
                            }
                        }
                        InputEvent::ToggleCommType => {
                            // Only allow if we are in safe mode
                            if state.current_mode == FlightMode::Safe {
                                toggle_requested_input.store(true, Ordering::SeqCst);
                            }
                            else {
                                let mut ui = ui_state_input.lock().unwrap();
                                ui.push_log(format!("Cannot change communication type while not in safe mode. Currently in {:?} mode.", state.current_mode));
                            }
                        }
                        InputEvent::AxisRoll(value) => {
                            state.roll = snap_to_zero(value, JOYSTICK_THRESHOLD)
                        }
                        InputEvent::AxisPitch(value) => {
                            state.pitch = snap_to_zero(value, JOYSTICK_THRESHOLD)
                        }
                        InputEvent::AxisYaw(value) => {
                            state.yaw = snap_to_zero(value, JOYSTICK_THRESHOLD)
                        }
                        InputEvent::AxisLift(value) => {
                            let shifted_v = (value - 1.0) * 0.5;
                            state.lift = snap_to_zero(shifted_v, JOYSTICK_THRESHOLD);
                        }

                        InputEvent::TrimRollTotalOffset(value) => {
                            state.trim_roll_offset =
                                snap_to_zero(state.trim_roll_offset + value, TARGET_EPSILON)
                        }
                        InputEvent::TrimPitchTotalOffset(value) => {
                            state.trim_pitch_offset =
                                snap_to_zero(state.trim_pitch_offset + value, TARGET_EPSILON)
                        }
                        InputEvent::TrimYawTotalOffset(value) => {
                            state.trim_yaw_offset =
                                snap_to_zero(state.trim_yaw_offset + value, TARGET_EPSILON)
                        }
                        InputEvent::TrimLiftTotalOffset(value) => {
                            state.trim_lift_offset =
                                snap_to_zero(state.trim_lift_offset + value, TARGET_EPSILON)
                        }

                        InputEvent::TrimYawControlPTotalOffset(value) => {
                            state.yaw_control_p_offset += value;
                            state.yaw_control_p_updated = true;
                        }
                        InputEvent::PitchControlPTotalOffset(value) => {
                            state.pitch_control_p_offset += value;
                            state.pitch_control_p_updated = true;
                        }
                        InputEvent::PitchControlDTotalOffset(value) => {
                            state.pitch_control_d_offset += value;
                            state.pitch_control_d_updated = true;
                        }
                        InputEvent::RollControlPTotalOffset(value) => {
                            state.roll_control_p_offset += value;
                            state.roll_control_p_updated = true;
                        }
                        InputEvent::RollControlDTotalOffset(value) => {
                            state.roll_control_d_offset += value;
                            state.roll_control_d_updated = true;
                        }
                        InputEvent::HeightControlPTotalOffset(value) => {
                            state.height_control_p_offset += value;
                            state.height_control_p_updated = true;
                        }
                        InputEvent::HeightControlDTotalOffset(value) => {
                            state.height_control_d_offset += value;
                            state.height_control_d_updated = true;
                        }
                        InputEvent::None => {
                            let mut ui = ui_state_input.lock().unwrap();
                            ui.push_log("Pressed key not mapped");
                        }
                    }
                }
                Err(_) => {
                    let mut ui = ui_state_input.lock().unwrap();
                    ui.push_log("Input channel error");
                }
            }
        }
    });

    // Wait a moment for UART garbage to clear
    thread::sleep(Duration::from_millis(2000));

    // main thread
    let mut last_ping = Instant::now();
    loop {
        // Check if communication toggle was requested
        if toggle_requested.swap(false, Ordering::SeqCst) {
            let comm_guard = comm.lock().unwrap();
            let pkt = toggle_comm_type_msg();
            comm_guard.send(&pkt).await;

            ui_state.lock().unwrap().push_log("Sent ToggleCommType request to drone");
        }

        // Check if we need to change comm type
        if rx.pending_comm_toggle {
            rx.pending_comm_toggle = false;

            let mut comm_guard = comm.lock().unwrap();
            match &*comm_guard {
                CommInterface::Uart(_) => {
                    // Try to open connection to dongle board. TODO:: Handle failing?
                    ui_state.lock().unwrap().push_log("Plug in second board as radio dongle!");

                    let ui_state_clone = Arc::clone(&ui_state);
                    let dongle_file_clone = dongle_file.clone();
                    // TODO::This still looks ugly, kinda lags weirdly, and flushes random characters at random times. Make a local copy of serial upload and remove the prints
                    let dongle_port_handle = thread::spawn(move || {
                        wait_for_dongle(dongle_file_clone, ui_state_clone)
                    });

                    let port_dongle = dongle_port_handle.join().unwrap();

                    ui_state.lock().unwrap().push_log("Dongle detected!");

                    let mut serial = SerialPort::open(&port_dongle, 115200).unwrap();
                    serial.set_read_timeout(Duration::from_millis(20)).unwrap();
                    serial.set_write_timeout(Duration::from_millis(20)).unwrap();
                    *comm_guard = CommInterface::Radio(serial);

                    ui_state.lock().unwrap().telemetry.comm_mode = CommTransport::Radio;
                    ui_state.lock().unwrap().push_log("Switched to Radio communication!");
                }
                CommInterface::Radio { .. } => {
                    // Try to reopen connection to the drone. TODO:: Handle this failing?
                    let mut serial = SerialPort::open(&port_drone, 115200).unwrap();
                    serial.set_read_timeout(Duration::from_millis(20)).unwrap();
                    serial.set_write_timeout(Duration::from_millis(20)).unwrap();
                    *comm_guard = CommInterface::Uart(serial);

                    ui_state.lock().unwrap().telemetry.comm_mode = CommTransport::Uart;
                    ui_state.lock().unwrap().push_log("Switched to UART communication!");
                }
            };

            // Reset framing so no partial packet from the old transport bleeds through.
            rx.reset_framing();
            ui_state.lock().unwrap().push_log("Transport switched successfully");
        }

        // RX: read any available bytes and parse messages
        {
            let comm_guard = comm.lock().unwrap();
            // Serial
            if matches!(&*comm_guard, CommInterface::Uart(_)) {
                process_serial(&mut rx, &*comm_guard, &target_controller_state, &ui_state).await;
            }
            else {
                process_serial(&mut rx, &*comm_guard, &target_controller_state, &ui_state).await;
            }
        }

        // For Radio, ble_receive_task handles all incoming bytes
        // TX: Send appropriate messages, depending on the drone mode
        // DO NOT SEND ANYTHING (except heartbeat) if drone mode is indeterminate (i.e. we requested mode change, and we have not yet received a response)
        if last_ping.elapsed() >= Duration::from_millis(100) {
            let comm_guard = comm.lock().unwrap();

            // Send heartbeat
            let pkt = heartbeat_msg();
            comm_guard.send(&pkt).await;

            let mut state = target_controller_state.lock().unwrap();
            if state.mode_is_valid {
                let ui_state_input = Arc::clone(&ui_state);
                let mut mode_change_requested = send_mode_request_if_necessary(&state, ui_state_input);
                match state.current_mode {
                    // Can send requests to change mode, or to exit
                    FlightMode::Safe => {
                        if mode_change_requested.is_some() {
                            let pkt = mode_change_requested.unwrap();
                            comm_guard.send(&pkt).await;
                        }
                        if exit_requested.load(Ordering::Relaxed) {
                            crossterm::terminal::disable_raw_mode().ok();
                            exit(0);
                        }
                    }
                    FlightMode::Panic => {
                        // We do nothing while we wait for panic complete message
                    }
                    FlightMode::Calibration => {
                        // In calibration mode, drone just accumulates sensor readings.
                        // PC side only needs to send a mode change when the pilot is done.
                        if mode_change_requested.is_some() {
                            let pkt = mode_change_requested.unwrap();
                            comm_guard.send(&pkt).await;
                        }
                    }
                    // If drone is in Manual/YawControl/FullControl/RawSensorsFullControl mode then we pass new YPRL targets, unless a mode change was requested
                    FlightMode::Manual | FlightMode::YawControl | FlightMode::FullControl | FlightMode::RawSensorsFullControl | FlightMode::HeightControlMode => {
                        if mode_change_requested.is_none() {
                            // Add offsets to joystick inputs
                            let target_yaw = state.yaw + state.trim_yaw_offset;
                            let target_pitch = state.pitch + state.trim_pitch_offset;
                            let target_roll = state.roll + state.trim_roll_offset;
                            let target_lift = state.lift + state.trim_lift_offset;
                            
                            let lift_changed = state.lift != state.previous_lift;
                        
                            // change back to previous mode if the throttle is touched in height control mode
                            if state.current_mode == FlightMode::HeightControlMode && lift_changed {
                                state.requested_mode = state.previous_mode;
                                let ui_state_input = Arc::clone(&ui_state);
                                mode_change_requested = send_mode_request_if_necessary(&state, ui_state_input);
                                
                                if mode_change_requested.is_some() {
                                    let pkt = mode_change_requested.unwrap();
                                    comm_guard.send(&pkt).await;
                                }
                                
                            }

                            let pkt = yprl_target_change_msg(
                                target_yaw,
                                target_pitch,
                                target_roll,
                                target_lift,
                            );
                            comm_guard.send(&pkt).await;
                        } else {
                            let pkt = mode_change_requested.unwrap();
                            comm_guard.send(&pkt).await;
                        }
                        
                        if state.current_mode == FlightMode::YawControl || state.current_mode == FlightMode::FullControl || state.current_mode == FlightMode::RawSensorsFullControl || state.current_mode == FlightMode::HeightControlMode {
                            // Yaw P
                            if state.yaw_control_p_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::YawControlP, state.yaw_control_p_offset);
                                comm_guard.send(&pkt).await;
                                state.yaw_control_p_updated = false;
                            }

                            // Pitch P
                            if state.pitch_control_p_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::PitchControlP, state.pitch_control_p_offset);
                                comm_guard.send(&pkt).await;
                                state.pitch_control_p_updated = false;
                            }

                            // Pitch D
                            if state.pitch_control_d_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::PitchControlD, state.pitch_control_d_offset);
                                comm_guard.send(&pkt).await;
                                state.pitch_control_d_updated = false;
                            }

                            // Roll P
                            if state.roll_control_p_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::RollControlP, state.roll_control_p_offset);
                                comm_guard.send(&pkt).await;
                                state.roll_control_p_updated = false;
                            }

                            // Roll D
                            if state.roll_control_d_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::RollControlD, state.roll_control_d_offset);
                                comm_guard.send(&pkt).await;
                                state.roll_control_d_updated = false;
                            }
                            
                            // Height P
                            if state.height_control_p_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::HeightControlP, state.height_control_p_offset);
                                comm_guard.send(&pkt).await;
                                state.height_control_p_updated = false;
                            }

                            // Height D
                            if state.height_control_d_updated {
                                let pkt = change_pid_value_msg(PidAdjustmentType::HeightControlD, state.height_control_d_offset);
                                comm_guard.send(&pkt).await;
                                state.height_control_d_updated = false;
                            }
                        }
                        state.previous_lift = state.lift;
                    }
                }
            }
            last_ping = Instant::now();
        }
    }
}

fn wait_for_dongle(dongle_file: Option<String>, ui_state: Arc<Mutex<UI>>) -> PathBuf {
    loop {
        let maybe_port = run_quietly(|| {
            tudelft_serial_upload::upload_file(
                PortSelector::SearchAll,
                dongle_file.clone(),
            )
        });

        match maybe_port {
            Ok(Ok(port)) => return port,
            Ok(Err(e)) => {
                ui_state.lock().unwrap().push_log(format!("Waiting for dongle... ({})", e));
            }
            Err(_) => {
                ui_state.lock().unwrap().push_log("Unexpected shaddup error while waiting for dongle");
            }
        }

        thread::sleep(Duration::from_millis(500));
    }
}

fn send_mode_request_if_necessary(state: &MutexGuard<TargetControllerState>, ui_state_input: Arc<Mutex<UI>>) -> Option<[u8; 3]> {
    if state.current_mode == state.requested_mode {
        return None;
    }

    // Sanity check that transition is allowed
    if !state.current_mode.allowed_transition(state.requested_mode) {
        let mut ui_state = ui_state_input.lock().unwrap();
        ui_state.push_log(format!{"Machine is currently in {:?} mode. Changing to requested {:?} mode is not a valid transition. THIS CHECK FAILED IN send_mode_request_if_necessary.", state.current_mode, state.requested_mode});
        return None;
    }

    Some(mode_change_msg(state.requested_mode))
}

#[allow(unused)]
fn start_interface(port: &PathBuf) {
    let mut cmd = Command::new("python");
    cmd
        // there must be a `my_interface.py` file of course
        .arg("my_interface.py")
        // pass the serial port as a command line parameter to the python program
        .arg(port.to_str().unwrap());

    match cmd.output() {
        Err(e) => {
            eprintln!("{}", e);
            exit(1);
        }
        Ok(i) if !i.status.success() => exit(i.status.code().unwrap_or(1)),
        Ok(_) => {}
    }
}
