use crate::drone_message_handling::*;
use crate::yaw_pitch_roll::YawPitchRoll;
use common_lib::mode_fsm::*;
use micromath::F32Ext;
use tudelft_quadrupel::barometer::read_pressure;
use tudelft_quadrupel::battery::read_battery;
use tudelft_quadrupel::block;
use tudelft_quadrupel::led::Led::Blue;
use tudelft_quadrupel::motor::{get_motor_max, set_motors};
use tudelft_quadrupel::mpu::{read_dmp_bytes, read_raw};
use tudelft_quadrupel::time::{set_tick_frequency, wait_for_next_tick, Instant};
use common_lib::messaging::PidAdjustmentType;
use tudelft_quadrupel::mpu::structs::{Accel, Gyro};

const PANIC_MOTOR_REDUCTION: u16 = 4;
const RAW_YAW_MULTIPLIER: f32 = -10.0;
const MOTOR_MIN: u16 = 200;
const MOTOR_SCALE: f32 = 500.0;
const CARBON_DRONE: bool = false;
const HEARTBEAT_TIME_LIMIT: u128 = 750;

const B: f32 = 0.8;
const D: f32 = 0.2;

const ONE_OVER_B: f32 = 1.0 / B;
const TWO_OVER_B: f32 = ONE_OVER_B * 2.0;
const ONE_OVER_D: f32 = 1.0 / D;

// MPU-6050 default full scale ±250 deg/s → 131 LSB per deg/s
const GYRO_SCALE: f32 = 131.0;
const DEG_TO_RAD: f32 = core::f32::consts::PI / 180.0;

// This const disables the battery mode checks so we can test
const BATTERY_CHECK_OFF: bool = true;
const MIN_BATTERY_VOLTAGE: u16 = 1050;
// For now after 20 ticks of consecutive low battery values the drone should panic
const MAX_LOW_BATTERY_COUNT: u16 = 20;

// This const enables/disables the resetting of calibration data validity in panic mode
const RESET_CALIBRATION_IN_PANIC: bool = false;

// Consts for height calculations
const GRAVITY: f32 = 9.81;
const ACC_SCALE: f32 = 16384.0 * 9.81;
const DIV_ACC_SCALE: f32 = 1.0 / ACC_SCALE;

struct Motors {
    m0: u16,
    m1: u16,
    m2: u16,
    m3: u16,
}

impl Motors {
    const fn new() -> Self {
        Self {
            m0: 0,
            m1: 0,
            m2: 0,
            m3: 0,
        }
    }

    fn to_arr(&self) -> [u16; 4] {
        [self.m0, self.m1, self.m2, self.m3]
    }

    fn update_from_arr(&mut self, arr: &[u16; 4]) {
        self.m0 = arr[0];
        self.m1 = arr[1];
        self.m2 = arr[2];
        self.m3 = arr[3];
    }
}

pub struct CalibrationFinalOffsets {
    pub valid_dmp: bool,
    pub valid_raw: bool,
    pub yaw_offset: f32,
    pub pitch_offset: f32,
    pub roll_offset: f32,
    pub yaw_rate_offset: f32,
    pub pressure_offset: f32,
    pub raw_yaw_rate_offset: f32,
    pub raw_pitch_offset: f32,
    pub raw_roll_offset: f32,
}

impl CalibrationFinalOffsets {
    const fn new() -> Self {
        Self {
            valid_dmp: false,
            valid_raw: false,
            yaw_offset: 0.0,
            pitch_offset: 0.0,
            roll_offset: 0.0,
            yaw_rate_offset: 0.0,
            pressure_offset: 0.0,
            raw_yaw_rate_offset: 0.0,
            raw_pitch_offset: 0.0,
            raw_roll_offset: 0.0,
        }
    }

    pub const fn set(&mut self, calibration_accumulators: &CalibrationAccumulators) {
        if calibration_accumulators.cal_count_dmp > 0 {
            let n = calibration_accumulators.cal_count_dmp as f32;
            self.yaw_offset = calibration_accumulators.cal_sum_yaw / n;
            self.pitch_offset = calibration_accumulators.cal_sum_pitch / n;
            self.roll_offset = calibration_accumulators.cal_sum_roll / n;
            self.yaw_rate_offset = calibration_accumulators.cal_sum_yaw_rate / n;
            self.valid_dmp = true;
        }

        if calibration_accumulators.cal_count_raw > 0 {
            let n = calibration_accumulators.cal_count_raw as f32;
            self.raw_yaw_rate_offset = calibration_accumulators.cal_sum_yaw_rate_raw / n;
            self.raw_pitch_offset = calibration_accumulators.cal_sum_pitch_raw / n;
            self.raw_roll_offset = calibration_accumulators.cal_sum_roll_raw / n;
            self.valid_raw = true;
        }

        if calibration_accumulators.cal_count_pressure > 0 {
            let n = calibration_accumulators.cal_count_pressure as f32;
            self.pressure_offset = calibration_accumulators.cal_sum_pressure / n;
        }
    }
}

pub struct CalibrationAccumulators {
    pub cal_sum_yaw: f32,
    pub cal_sum_pitch: f32,
    pub cal_sum_roll: f32,
    pub cal_sum_yaw_rate: f32,
    pub cal_sum_pressure: f32,
    pub cal_sum_pitch_raw: f32,
    pub cal_sum_roll_raw: f32,
    pub cal_sum_yaw_rate_raw: f32,
    pub cal_count_dmp: u32,
    pub cal_count_raw: u32,
    pub cal_count_pressure: u32,
}

impl CalibrationAccumulators {
    const fn new() -> Self {
        Self {
            cal_sum_yaw: 0.0,
            cal_sum_pitch: 0.0,
            cal_sum_roll: 0.0,
            cal_sum_yaw_rate: 0.0,
            cal_sum_pressure: 0.0,
            cal_sum_pitch_raw: 0.0,
            cal_sum_roll_raw: 0.0,
            cal_sum_yaw_rate_raw: 0.0,
            cal_count_dmp: 0,
            cal_count_raw: 0,
            cal_count_pressure: 0,
        }
    }

    pub const fn reset(&mut self) {
        self.cal_sum_yaw = 0.0;
        self.cal_sum_pitch = 0.0;
        self.cal_sum_roll = 0.0;
        self.cal_sum_yaw_rate = 0.0;
        self.cal_sum_pressure = 0.0;
        self.cal_sum_pitch_raw = 0.0;
        self.cal_sum_roll_raw = 0.0;
        self.cal_sum_yaw_rate_raw =0.0;
        self.cal_count_dmp = 0;
        self.cal_count_raw = 0;
        self.cal_count_pressure = 0;
    }
}

pub enum PD {
    P = 0x01,
    D = 0x02,
}

pub struct MovingAverage<const N: usize> {
    buffer: [f32; N],
    index: usize,
    count: usize,
    sum: f32,
}

impl<const N: usize> MovingAverage<N> {
    pub const fn new() -> Self {
        Self {
            buffer: [0.0; N],
            index: 0,
            count: 0,
            sum: 0.0,
        }
    }

    pub fn reset(&mut self, sample: f32) {
        self.buffer = [sample; N];
        self.index = 0;
        self.count = N;
        self.sum = sample * N as f32;
    }

    pub fn update(&mut self, sample: f32) -> f32 {
        if self.count < N {
            self.buffer[self.index] = sample;
            self.sum += sample;
            self.count += 1;
            self.index = (self.index + 1) % N;
            self.sum / self.count as f32
        } else {
            self.sum -= self.buffer[self.index];
            self.buffer[self.index] = sample;
            self.sum += sample;
            self.index = (self.index + 1) % N;
            self.sum / N as f32
        }
    }
}


pub struct AngleKalman {
    phi: f32,
    bias: f32,
    c1: f32,
    c2: f32,
}

impl AngleKalman {
    pub const fn new(c1: f32, c2: f32) -> Self { // creates a new Kalman filter
        Self {
            phi: 0.0, // current best estimate of the angle
            bias: 0.0, // estimated gyro bias
            c1, // correction factor for the angle (how much we trust the accelerometer vs gyro)
            c2, // correction factor for the bias (how quickly we adapt to changes in gyro bias)
        }
    }

    pub fn reset(&mut self, angle: f32) { // resets the filter with an initial angle (useful for initialization)
        self.phi = angle;
        self.bias = 0.0;
    }

    pub fn update(&mut self, sensed_rate: f32, sensed_angle: f32, dt_s: f32) -> f32 {
        if dt_s <= 0.0 { // If no time has passed, just return the current angle estimate
            return self.phi;
        }
        // p = sp - b
        let unbiased_rate = sensed_rate - self.bias; 
        // phi = phi + p * dt
        self.phi += unbiased_rate * dt_s;
        // e = phi - sphi
        let error = self.phi - sensed_angle;
        // phi = phi - e / C1
        self.phi -= error / self.c1;
        // b = b + (e / dt) / C2
        self.bias += (error / dt_s) / self.c2;
        self.phi
    }
}

pub struct HeightKalman {
    z: f32,
    vz: f32,
    bias: f32,
    c1: f32,
    c2: f32,
    c3: f32,
}

impl HeightKalman {
    pub const fn new(c1: f32, c2: f32, c3: f32) -> Self { // creates a new Kalman filter
        Self {
            z: 0.0,
            vz: 0.0,
            bias: 0.0,
            c1,
            c2,
            c3,
        }
    }

    pub fn reset(&mut self, sensed_height: f32) { 
        self.z = sensed_height;
        self.bias = 0.0;
        self.vz = 0.0;
    }

    pub fn update(&mut self, world_accel_z: f32, sensed_height: f32, dt_s: f32) -> f32 {
        if dt_s <= 0.0 { // If no time has passed, just return the current angle estimate
            return sensed_height;
        }
        if !world_accel_z.is_finite() || !sensed_height.is_finite() {
            return self.z;
        }
        if !self.z.is_finite() || !self.vz.is_finite() || !self.bias.is_finite() {
            self.reset(sensed_height);
        }
        
        // p = sp - b;
        let unbiased_acc_z = world_accel_z - self.bias; 
        // phi = phi + p * dt
        self.vz += unbiased_acc_z * dt_s;
        // e = phi - sphi
        self.z += self.vz * dt_s;
        
        let error = self.z - sensed_height;
        // phi = phi - e / C1
        self.z -= error / self.c1;
        // b = b + (e / dt) / C2
        self.vz -= (error/dt_s) / self.c2;
        
        self.bias += (error / (dt_s*dt_s)) / self.c3;
        self.z
    }
}

// Simple PID controller for one DOF with anti-windup
pub struct Pid {
    kp_base: f32,
    kp: f32,
    kp_offset: f32,
    ki: f32,
    kd: f32,
    kd_base: f32,
    kd_offset: f32,
    i_limit: f32,
    integral: f32,
    prev_error: f32,
    pub p_changed: bool,
    pub d_changed: bool,
}

impl Pid {
    const fn new(kp: f32, ki: f32, kd: f32, i_limit: f32) -> Self {
        Self {
            kp_base: kp,
            kp,
            kp_offset:0.0,
            ki,
            kd_base: kd,
            kd,
            kd_offset: 0.0,
            i_limit,
            integral: 0.0,
            prev_error: 0.0,
            p_changed: true,
            d_changed: true,
        }
    }

    fn reset(&mut self) {
        self.integral = 0.0;
        self.prev_error = 0.0;
    }

    fn update(&mut self, setpoint: f32, measurement: f32, dt_s: f32) -> f32 {
        let error = setpoint - measurement;

        // Proportional
        let p = self.kp * error;

        // Integral with anti-windup clamping
        self.integral += error * dt_s;
        self.integral = clamp_f32(self.integral, -self.i_limit, self.i_limit);
        let i = self.ki * self.integral;

        // Derivative (on error)
        let d = if dt_s > 0.0 {
            self.kd * (error - self.prev_error) / dt_s
        } else {
            0.0
        };

        self.prev_error = error;

        p + i + d
    }

    pub fn apply_pid_offset_change(&mut self, adjustment_type: PD ,new_value: f32) {
        match adjustment_type {
            PD::P => {
                self.kp_offset = new_value;
                self.kp = self.kp_base + new_value;
                self.p_changed = true;
            }
            PD::D => {
                self.kd_offset = new_value;
                self.kd = self.kd_base + new_value;
                self.d_changed = true;
            }
        }
    }
}

pub struct PidControllers {
    pub yaw: Pid,
    pub pitch: Pid,
    pub roll: Pid,
    pub height: Pid,
}

impl PidControllers {
    const fn new() -> Self {
        if CARBON_DRONE {
            return Self {
                yaw: Pid::new(0.025, 0.0, 0.0, 50.0),
                pitch: Pid::new(0.1, 0.015, 0.015, 1.0),
                roll: Pid::new(0.1, 0.015, 0.015, 1.0),
                height: Pid::new(0.4, 0.0, 0.02, 50.0),
            }
        }
        // TODO:: Tune for aluminum drone
        Self {
            yaw: Pid::new(0.04, 0.0, 0.0, 50.0),
            pitch: Pid::new(0.09, 0.015, 0.01, 1.0),
            roll: Pid::new(0.09, 0.015, 0.01, 1.0),
            height: Pid::new(0.4, 0.0, 0.02, 50.0),
        }
    }

    pub fn reset(&mut self) {
        self.yaw.reset();
        self.pitch.reset();
        self.roll.reset();
        self.height.reset();
    }
}

fn clamp_f32(value: f32, min: f32, max: f32) -> f32 {
    if value < min {
        min
    } else if value > max {
        max
    } else {
        value
    }
}

pub fn control_loop() -> ! {
    // TODO:: For now I will place the message reading inside the control loop. If we do go with some kind of RTOS, then that should obviously be refactored
    // Set strictly to 100Hz
    set_tick_frequency(100);

    let mut low_battery_count: u16 = 0;

    let motor_max = get_motor_max();

    let mut last = Instant::now();

    // Initialize communication fsm
    let mut comm_interface = CommInterface::new();
    let mut uart_rx = RxContext::new();
    let mut heartbeat_started = false;

    // Initialize mode fsm
    let mut flight_fsm = FlightFsm::new();

    // Initialize targets to 0
    let mut yaw_target: f32 = 0.0;
    let mut pitch_target: f32 = 0.0;
    let mut roll_target: f32 = 0.0;
    let mut lift_target: f32 = 0.0;
    let mut height_target: Option<f32> = None;

    let mut previous_yaw: f32 = 0.0;

    // Calibration accumulator
    let mut calibration_accumulators = CalibrationAccumulators::new();

    // Final calibration offsets
    // Depending on the RESET_CALIBRATION_IN_PANIC const at the top, calibration will be marked as invalid when in panic mode (requiring re-calibration)
    let mut calibration_offsets = CalibrationFinalOffsets::new();

    // Initialize pid controllers
    let mut pid_controllers = PidControllers::new();
    let mut roll_filter = AngleKalman::new(20.0, 20_000.0);
    let mut pitch_filter = AngleKalman::new(20.0, 20_000.0);
    let mut yaw_filter = MovingAverage::<4>::new();
    let mut pressure_filter = MovingAverage::<20>::new();
    let mut height_filter = HeightKalman::new(10.0, 500.0, 100000.0);
    let mut kalman_initialized = false;
    let mut height_initialized = false;
    let mut press_initialized = false;
    let mut height_mode_predecessor: HeightControlPredecessor = HeightControlPredecessor::DMP;

    // Latest YPR
    let mut ypr: Option<YawPitchRoll> = None;

    // Latest Raw sensors and ypr estimations
    let mut accel: Option<Accel> = None;
    let mut gyro: Option<Gyro> = None;
    let mut pressure: Option<f32> = None;
    let mut yaw_est: Option<f32> = None;
    let mut pitch_est: Option<f32> = None;
    let mut roll_est: Option<f32> = None;
    let mut height_est: Option<f32> = None;

    // Keep track of tick frequency to know when to send telemetry (once every second)
    let mut tick_frequency: u64 = 100;

    let mut motors: Motors = Motors::new();

    for i in 0.. {
        process_comm(
            &mut comm_interface,
            &mut uart_rx,
            &mut flight_fsm,
            &mut height_mode_predecessor,
            &mut yaw_target,
            &mut pitch_target,
            &mut roll_target,
            &mut lift_target,
            &mut height_target,
            &mut calibration_accumulators,
            &mut calibration_offsets,
            &mut pid_controllers,
            &mut ypr,
            &mut accel,
            &mut gyro,
            &mut yaw_est,
            &mut pitch_est,
            &mut roll_est,
            &mut height_est,
            &mut tick_frequency,
            &mut heartbeat_started
        );

        let _ = Blue.toggle();
        let now = Instant::now();
        let dt = now.duration_since(last);
        last = now;

        let dt_s = dt.as_secs_f32();

        // Panic mode: spin down motors and tick FSM, ignore everything else
        if flight_fsm.mode() == FlightMode::Panic {
            let mut motor_arr = motors.to_arr();
            for i in 0..motor_arr.len() {
                if motor_arr[i] <= PANIC_MOTOR_REDUCTION {
                    motor_arr[i] = 0;
                }
                else {
                    motor_arr[i] -= PANIC_MOTOR_REDUCTION;
                }
            }
            set_motors(motor_arr);
            motors.update_from_arr(&motor_arr);

            let mode_changed = flight_fsm.handle_event(ModeEvent::Tick, calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
            if mode_changed.is_some() {
                change_mode_leds(mode_changed.unwrap());

                // Send panic complete message once we tick out of panic mode
                let pkt = panic_complete_msg();
                comm_interface.send(&pkt);
            }
            if RESET_CALIBRATION_IN_PANIC {
                calibration_offsets.valid_dmp = false;
                calibration_offsets.valid_raw = false;
            }
        } else {
            // If more than X microseconds have passed since the last heartbeat message, then we assume link was disconnected and we panic
            if heartbeat_started && now.duration_since(uart_rx.get_last_heartbeat()).as_millis() > HEARTBEAT_TIME_LIMIT {
                let pkt = panic_msg();
                comm_interface.send(&pkt);

                let mode_changed = flight_fsm.handle_event(ModeEvent::RequestMode(FlightMode::Panic), calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                if mode_changed.is_some() {
                    change_mode_leds(mode_changed.unwrap());
                }
            }

            let bat = read_battery();

            if !BATTERY_CHECK_OFF {
                // If battery is going below the minimum battery voltage threshold consecutively
                // for 20 ticks, the drone should go into panic mode.
                if bat <= MIN_BATTERY_VOLTAGE {
                    low_battery_count = low_battery_count.saturating_add(1);
                } else {
                    low_battery_count = 0;
                }
            }

            if low_battery_count >= MAX_LOW_BATTERY_COUNT {
                // TODO: Maybe add a specific mode for when the battery reaches below
                // the threshold value as we would not want the drone to be able to
                // fly until a charged battery is used (let me know if I should add
                // a new state to the state machine that cannot be left when having
                // a discharged battery)

                if flight_fsm.mode() != FlightMode::Panic {
                    let pkt = panic_msg();
                    comm_interface.send(&pkt);
                }
                flight_fsm.handle_event(ModeEvent::RequestMode(FlightMode::Panic), calibration_offsets.valid_dmp, calibration_offsets.valid_raw);
                change_mode_leds(flight_fsm.mode());
            }

            // Only read from DMP if you are in a mode that uses DMP
            if [FlightMode::Safe, FlightMode::Calibration, FlightMode::Manual, FlightMode::YawControl, FlightMode::FullControl].contains(&flight_fsm.mode())
                || (flight_fsm.mode() == FlightMode::HeightControlMode && height_mode_predecessor == HeightControlPredecessor::DMP)
            {
                let quaternion = block!(read_dmp_bytes()).unwrap();
                ypr = Option::from(YawPitchRoll::from(quaternion));
            }

            // Only read accel and gyro if we are in raw, calibration or height control (both because DMP still needs accel for height calculations)
            if [FlightMode::Calibration, FlightMode::RawSensorsFullControl, FlightMode::HeightControlMode].contains(&flight_fsm.mode()) {
                let (accel_loc, gyro_loc) = read_raw().unwrap();
                (accel, gyro) = (Some(accel_loc), Some(gyro_loc));
            }

            // Only read pressure if we are in height control mode or calibration
            if [FlightMode::Calibration, FlightMode::HeightControlMode].contains(&flight_fsm.mode()) {
                pressure = Option::from(read_pressure() as f32)
            }

            match flight_fsm.mode() {
                FlightMode::Safe => {
                    let new_motors = [0, 0, 0, 0];
                    motors.update_from_arr(&new_motors);
                    set_motors(new_motors);
                }

                FlightMode::Manual => {
                    // -Z/b
                    let thrust = -lift_target * ONE_OVER_B * 0.5;

                    // 2M/b
                    let roll_contribution = roll_target * TWO_OVER_B * 0.5;

                    // 2L/b
                    let pitch_contribution = pitch_target * TWO_OVER_B * 0.5;

                    // N/d
                    let yaw_contribution = yaw_target * ONE_OVER_D * 0.05;

                    set_motors_from_contributions(thrust, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                }

                FlightMode::Calibration => {
                    // Motors off — drone must be stationary and level
                    let new_motors = [0, 0, 0, 0];
                    motors.update_from_arr(&new_motors);
                    set_motors(new_motors);

                    // Accumulate every tick for a stable averaged estimate
                    // DMP calibration
                    if ypr.is_some() {
                        let ypr = ypr.unwrap();
                        calibration_accumulators.cal_sum_yaw += ypr.yaw;
                        calibration_accumulators.cal_sum_pitch += ypr.pitch;
                        calibration_accumulators.cal_sum_roll += ypr.roll;
                        let yaw_rate_err = (ypr.yaw - previous_yaw) / dt_s;
                        calibration_accumulators.cal_sum_yaw_rate += yaw_rate_err;
                        calibration_accumulators.cal_count_dmp += 1;
                    }


                    // Raw calibration
                    if accel.is_some() && gyro.is_some() {
                        let accel = accel.unwrap();
                        let gyro = gyro.unwrap();

                        let ax = accel.x as f32;
                        let ay = accel.y as f32;
                        let az = accel.z as f32;

                        let roll_acc = ay.atan2(az);
                        let pitch_acc = ax.atan2((ay * ay + az * az).sqrt());

                        let gyro_x = (gyro.x as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let gyro_y = (gyro.y as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let gyro_z = (gyro.z as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let raw_yaw_rate = RAW_YAW_MULTIPLIER * gyro_z;

                        if !kalman_initialized {
                            roll_filter.reset(roll_acc);
                            pitch_filter.reset(pitch_acc);
                            yaw_filter.reset(raw_yaw_rate.clone());
                            kalman_initialized = true;
                        }

                        roll_est = Some(roll_filter.update(gyro_x, roll_acc, dt_s));
                        pitch_est = Some(pitch_filter.update(gyro_y, pitch_acc, dt_s));
                        yaw_est = Some(yaw_filter.update(raw_yaw_rate));

                        calibration_accumulators.cal_sum_pitch_raw += pitch_est.unwrap();
                        calibration_accumulators.cal_sum_roll_raw += roll_est.unwrap();
                        calibration_accumulators.cal_sum_yaw_rate += yaw_est.unwrap();
                        calibration_accumulators.cal_count_raw += 1;
                    }

                    // Pressure calibration
                    if pressure.is_some() {
                        let pressure = pressure.unwrap();
                        calibration_accumulators.cal_sum_pressure += pressure;
                        calibration_accumulators.cal_count_pressure += 1;
                    }

                    // Record yaw position for yaw control
                    if ypr.is_some() {
                        previous_yaw = ypr.unwrap().yaw;
                    }

                }

                FlightMode::YawControl => {
                    let thrust = -lift_target * ONE_OVER_B;
                    let roll_contribution = roll_target * TWO_OVER_B;
                    let pitch_contribution = pitch_target * TWO_OVER_B;

                    // Only apply yaw control when there is enough lift
                    let yaw_contribution = if lift_target.abs() > 0.01 {
                        if ypr.is_some() {
                            let ypr = ypr.unwrap();
                            let yaw_rate_measured = ((ypr.yaw - previous_yaw) / dt_s) - calibration_offsets.yaw_rate_offset;
                            let yaw_output = pid_controllers.yaw.update(yaw_target, yaw_rate_measured, dt_s);
                            previous_yaw = ypr.yaw;
                            yaw_output * ONE_OVER_D
                        } else {
                            0.0
                        }
                    } else {
                        pid_controllers.yaw.reset();
                        0.0
                    };

                    set_motors_from_contributions(thrust, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                }

                FlightMode::FullControl => {
                    let thrust = -lift_target * ONE_OVER_B;

                    let mut yaw_contribution = 0.0;
                    let mut pitch_contribution = 0.0;
                    let mut roll_contribution = 0.0;

                    // Apply PID control if there is any lift present
                    if lift_target.abs() > 0.01 {
                        // Yaw rate
                        if ypr.is_some() {
                            let ypr = ypr.unwrap();
                            let yaw_rate_measured = ((ypr.yaw - previous_yaw) / dt_s) - calibration_offsets.yaw_rate_offset;
                            let yaw_output = pid_controllers.yaw.update(yaw_target, yaw_rate_measured, dt_s);
                            yaw_contribution = yaw_output * ONE_OVER_D;
                            previous_yaw = ypr.yaw;

                            // Pitch
                            let pitch_measurement = -1.0 * (ypr.pitch - calibration_offsets.pitch_offset);
                            let pitch_output = pid_controllers.pitch.update(pitch_target, pitch_measurement, dt_s);
                            pitch_contribution = pitch_output * TWO_OVER_B;

                            // Roll
                            let roll_measurement = ypr.roll - calibration_offsets.roll_offset;
                            let roll_output = pid_controllers.roll.update(roll_target, roll_measurement, dt_s);
                            roll_contribution = roll_output * TWO_OVER_B;
                        }
                    }
                    else {
                        pid_controllers.reset();
                    }

                    set_motors_from_contributions(thrust, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                }

                // Same control logic as FullControl but uses only raw sensor data — no DMP quaternion
                FlightMode::RawSensorsFullControl => {
                    let thrust = -lift_target * ONE_OVER_B;

                    if accel.is_some() && gyro.is_some() {
                        let accel = accel.unwrap();
                        let gyro = gyro.unwrap();

                        let ax = accel.x as f32;
                        let ay = accel.y as f32;
                        let az = accel.z as f32;

                        let roll_acc = ay.atan2(az);
                        let pitch_acc = ax.atan2((ay * ay + az * az).sqrt());

                        let gyro_x = (gyro.x as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let gyro_y = (gyro.y as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let gyro_z = (gyro.z as f32 / GYRO_SCALE) * DEG_TO_RAD;
                        let raw_yaw_rate = RAW_YAW_MULTIPLIER * gyro_z;

                        if !kalman_initialized {
                            roll_filter.reset(roll_acc);
                            pitch_filter.reset(pitch_acc);
                            yaw_filter.reset(raw_yaw_rate.clone());
                            kalman_initialized = true;
                        }

                        roll_est = Some(roll_filter.update(gyro_x, roll_acc, dt_s));
                        pitch_est = Some(pitch_filter.update(gyro_y, pitch_acc, dt_s));
                        yaw_est = Some(yaw_filter.update(raw_yaw_rate));

                        let mut yaw_contribution = 0.0;
                        let mut pitch_contribution = 0.0;
                        let mut roll_contribution = 0.0;

                        if lift_target.abs() > 0.01 {
                            // Yaw rate from raw gyro Z (no DMP)
                            let yaw_rate_measured = yaw_est.unwrap() - calibration_offsets.raw_yaw_rate_offset;
                            let yaw_output = pid_controllers.yaw.update(yaw_target, yaw_rate_measured, dt_s);
                            yaw_contribution = yaw_output * ONE_OVER_D;

                            // Pitch from Kalman filter (gyro + accelerometer)
                            let pitch_measurement = -1.0 * (pitch_est.unwrap() - calibration_offsets.raw_pitch_offset);
                            let pitch_output = pid_controllers.pitch.update(pitch_target, pitch_measurement, dt_s);
                            pitch_contribution = pitch_output * TWO_OVER_B;

                            // Roll from Kalman filter (gyro + accelerometer)
                            let roll_measurement = roll_est.unwrap() - calibration_offsets.raw_roll_offset;
                            let roll_output = pid_controllers.roll.update(roll_target, roll_measurement, dt_s);
                            roll_contribution = roll_output * TWO_OVER_B;
                        } else {
                            pid_controllers.reset();
                        }

                        set_motors_from_contributions(thrust, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                    }
                }

                FlightMode::HeightControlMode => {
                    let mut yaw_contribution = 0.0;
                    let mut pitch_contribution = 0.0;
                    let mut roll_contribution = 0.0;
                    let mut lift_contribution = 0.0;

                    if pressure.is_some() & accel.is_some() {
                        if height_mode_predecessor == HeightControlPredecessor::Raw {
                            let accel = accel.unwrap();
                            let gyro = gyro.unwrap();

                            let ax = accel.x as f32;
                            let ay = accel.y as f32;
                            let az = accel.z as f32;

                            let roll_acc = ay.atan2(az);
                            let pitch_acc = ax.atan2((ay * ay + az * az).sqrt());

                            let gyro_x = (gyro.x as f32 / GYRO_SCALE) * DEG_TO_RAD;
                            let gyro_y = (gyro.y as f32 / GYRO_SCALE) * DEG_TO_RAD;
                            let gyro_z = (gyro.z as f32 / GYRO_SCALE) * DEG_TO_RAD;
                            let raw_yaw_rate = RAW_YAW_MULTIPLIER * gyro_z;

                            if !kalman_initialized {
                                roll_filter.reset(roll_acc);
                                pitch_filter.reset(pitch_acc);
                                yaw_filter.reset(raw_yaw_rate.clone());
                                kalman_initialized = true;
                            }

                            roll_est = Some(roll_filter.update(gyro_x, roll_acc, dt_s));
                            pitch_est = Some(pitch_filter.update(gyro_y, pitch_acc, dt_s));
                            yaw_est = Some(yaw_filter.update(raw_yaw_rate));

                            // Height computations
                            if !press_initialized {
                                pressure_filter.reset(pressure.unwrap().clone());
                                press_initialized = true;
                            }

                            let pres_est = pressure_filter.update(pressure.unwrap());
                            let world_az = -pitch_est.unwrap().sin() * ax * DIV_ACC_SCALE + ay * DIV_ACC_SCALE  * pitch_est.unwrap().cos() * roll_est.unwrap().sin() + az * DIV_ACC_SCALE  * roll_est.unwrap().cos() * pitch_est.unwrap().cos() - GRAVITY;

                            let sensed_height: f32 = 44330.0 * (1.0 - (pres_est/calibration_offsets.pressure_offset).powf(0.1903));

                            if !height_initialized {
                                height_filter.reset(sensed_height);

                                height_initialized = true
                            }
                            height_est = Some(height_filter.update(world_az, sensed_height, dt_s));

                            // Take current height as target if we just entered
                            if height_target.is_none() {
                                height_target = Some(height_est.unwrap());
                            }

                            // Apply PID control if there is any lift present
                            if lift_target.abs() > 0.01 {
                                let height_output = pid_controllers.height.update(height_target.unwrap(), height_est.unwrap(), dt_s);
                                let thrust = -lift_target * ONE_OVER_B;
                                lift_contribution = thrust + height_output * ONE_OVER_B;

                                // Yaw rate
                                let yaw_rate_measured = yaw_target - calibration_offsets.yaw_rate_offset;
                                let yaw_output = pid_controllers.yaw.update(yaw_target, yaw_rate_measured, dt_s);
                                yaw_contribution = yaw_output * ONE_OVER_D;

                                // Pitch
                                let pitch_measurement = pitch_target - calibration_offsets.pitch_offset;
                                let pitch_output = pid_controllers.pitch.update(pitch_target, pitch_measurement, dt_s);
                                pitch_contribution = pitch_output * TWO_OVER_B;

                                // Roll
                                let roll_measurement = roll_target - calibration_offsets.roll_offset;
                                let roll_output = pid_controllers.roll.update(roll_target, roll_measurement, dt_s);
                                roll_contribution = roll_output * TWO_OVER_B;
                            }
                            else {
                                pid_controllers.reset();
                            }
                            set_motors_from_contributions(lift_contribution, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                        }
                        else {
                            if ypr.is_some() {
                                let ypr = ypr.unwrap();
                                let accel = accel.unwrap();

                                let ax = accel.x as f32;
                                let ay = accel.y as f32;
                                let az = accel.z as f32;

                                // Height computations
                                if !press_initialized {
                                    pressure_filter.reset(pressure.unwrap().clone());
                                    press_initialized = true;
                                }

                                let pres_est = pressure_filter.update(pressure.unwrap());
                                let world_az = -ypr.pitch.sin() * ax * DIV_ACC_SCALE + ay * DIV_ACC_SCALE  * ypr.pitch.cos() * ypr.roll.sin() + az * DIV_ACC_SCALE  * ypr.roll.cos() * ypr.pitch.cos() - GRAVITY;

                                let sensed_height: f32 = 44330.0 * (1.0 - (pres_est/calibration_offsets.pressure_offset).powf(0.1903));

                                if !height_initialized {
                                    height_filter.reset(sensed_height);
                                    height_initialized = true
                                }
                                height_est = Some(height_filter.update(world_az, sensed_height, dt_s));

                                // Take current height as target if we just entered
                                if height_target.is_none() {
                                    height_target = Some(height_est.unwrap());
                                }

                                // Apply PID control if there is any lift present
                                if lift_target.abs() > 0.01 {
                                    let height_output = pid_controllers.height.update(height_target.unwrap(), height_est.unwrap(), dt_s);
                                    let thrust = -lift_target * ONE_OVER_B;
                                    lift_contribution = thrust + height_output * ONE_OVER_B;

                                    // Yaw rate
                                    let yaw_rate_measured = ((ypr.yaw - previous_yaw) / dt_s) - calibration_offsets.yaw_rate_offset;
                                    let yaw_output = pid_controllers.yaw.update(yaw_target, yaw_rate_measured, dt_s);
                                    yaw_contribution = yaw_output * ONE_OVER_D;
                                    previous_yaw = ypr.yaw;

                                    // Pitch
                                    let pitch_measurement = -1.0 * (ypr.pitch - calibration_offsets.pitch_offset);
                                    let pitch_output = pid_controllers.pitch.update(pitch_target, pitch_measurement, dt_s);
                                    pitch_contribution = pitch_output * TWO_OVER_B;

                                    // Roll
                                    let roll_measurement = ypr.roll - calibration_offsets.roll_offset;
                                    let roll_output = pid_controllers.roll.update(roll_target, roll_measurement, dt_s);
                                    roll_contribution = roll_output * TWO_OVER_B;
                                }
                                else {
                                    pid_controllers.reset();
                                }

                                set_motors_from_contributions(lift_contribution, yaw_contribution, pitch_contribution, roll_contribution, &mut motors, motor_max);
                            }
                        }
                    }
                }

                FlightMode::Panic => {
                    // Should not be possible to be in panic mode here, earlier check should have caught it
                    //panic!("Unreachable panic mode!");
                }
            }
            
            // Send telemetry at 1Hz
            if i % tick_frequency == 0 {
                const DONT_KNOW_VALUE: f32 = -999.99;

                // If we have raw estimates then we will always send those (we only have both in calibration anyway)
                let (tel_yaw, tel_pitch, tel_roll) = match (yaw_est, pitch_est, roll_est) {
                    (Some(yaw), Some(pitch), Some(roll)) => (
                        yaw - calibration_offsets.yaw_rate_offset,
                        pitch - calibration_offsets.pitch_offset,
                        roll - calibration_offsets.roll_offset,
                    ),
                    _ => match ypr {
                        Some(ypr) => (
                            ypr.yaw  - calibration_offsets.yaw_offset,
                            ypr.pitch - calibration_offsets.pitch_offset,
                            ypr.roll  - calibration_offsets.roll_offset,
                        ),
                        None => (DONT_KNOW_VALUE, DONT_KNOW_VALUE, DONT_KNOW_VALUE),
                    },
                };

                // DMP angles if we have them
                let (dmp_yaw, dmp_pitch, dmp_roll) = match ypr {
                    Some(ypr) => (
                        ypr.yaw  - calibration_offsets.yaw_offset,
                        ypr.pitch - calibration_offsets.pitch_offset,
                        ypr.roll  - calibration_offsets.roll_offset,
                    ),
                    None => (DONT_KNOW_VALUE, DONT_KNOW_VALUE, DONT_KNOW_VALUE),
                };

                // Height fields
                let (tel_height_est, tel_height_target) = match (height_est, height_target) {
                    (Some(est), Some(target)) => (est, target),
                    _ => (DONT_KNOW_VALUE, DONT_KNOW_VALUE),
                };

                let pkt = telemetry_msg(
                    flight_fsm.mode(),
                    tel_yaw, tel_pitch, tel_roll,
                    yaw_target, pitch_target, roll_target, lift_target,
                    motors.m0, motors.m1, motors.m2, motors.m3,
                    dmp_yaw, dmp_pitch, dmp_roll,
                    tel_height_est, tel_height_target,
                    flight_fsm.take_unexpected_tick_count(),
                    uart_rx.take_hamming_error_count(),
                    uart_rx.take_bad_msg_type_count(),
                );
                comm_interface.send(&pkt);
            }

            // Check if PD values were changed and send a message if they were
            if pid_controllers.yaw.p_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::YawControlP, pid_controllers.yaw.kp);
                comm_interface.send(&pkt);
                pid_controllers.yaw.p_changed = false;
            }

            if pid_controllers.pitch.p_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::PitchControlP, pid_controllers.pitch.kp);
                comm_interface.send(&pkt);
                pid_controllers.pitch.p_changed = false;
            }

            if pid_controllers.pitch.d_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::PitchControlD, pid_controllers.pitch.kd);
                comm_interface.send(&pkt);
                pid_controllers.pitch.d_changed = false;
            }

            if pid_controllers.roll.p_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::RollControlP, pid_controllers.roll.kp);
                comm_interface.send(&pkt);
                pid_controllers.roll.p_changed = false;
            }

            if pid_controllers.roll.d_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::RollControlD, pid_controllers.roll.kd);
                comm_interface.send(&pkt);
                pid_controllers.roll.d_changed = false;
            }

            if pid_controllers.height.p_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::HeightControlP, pid_controllers.height.kp);
                comm_interface.send(&pkt);
                pid_controllers.height.p_changed = false;
            }

            if pid_controllers.height.d_changed {
                let pkt = kpd_values_msg(PidAdjustmentType::HeightControlD, pid_controllers.height.kd);
                comm_interface.send(&pkt);
                pid_controllers.height.d_changed = false;
            }
        }
        wait_for_next_tick();
    }
    unreachable!();
}

fn set_motors_from_contributions(thrust: f32, yaw_contribution: f32, pitch_contribution: f32, roll_contribution: f32, motors: &mut Motors, motor_max: u16) {
    // Add 0.0 here so that it does not become negative 0
    let m_right_2 = thrust + 0.0 + 0.0 - roll_contribution + yaw_contribution;
    let m_left_2 = thrust + roll_contribution + yaw_contribution;
    let m_front_2 = thrust - pitch_contribution - yaw_contribution;
    let m_back_2 = thrust + pitch_contribution - yaw_contribution;

    let mut m_front: u16 = 0;
    let mut m_right: u16 = 0;
    let mut m_back: u16 = 0;
    let mut m_left: u16 = 0;

    if thrust > 0.2 {
        m_front = 180;
        m_right = 180;
        m_back = 180;
        m_left = 180;
    }

    if m_front_2 > 0.0 {
        m_front =
            ((m_front_2.sqrt() * MOTOR_SCALE) as u16).clamp(MOTOR_MIN, motor_max);
    }
    if m_right_2 > 0.0 {
        m_right =
            ((m_right_2.sqrt() * MOTOR_SCALE) as u16).clamp(MOTOR_MIN, motor_max);
    }
    if m_back_2 > 0.0 {
        m_back =
            ((m_back_2.sqrt() * MOTOR_SCALE) as u16).clamp(MOTOR_MIN, motor_max);
    }
    if m_left_2 > 0.0 {
        m_left =
            ((m_left_2.sqrt() * MOTOR_SCALE) as u16).clamp(MOTOR_MIN, motor_max);
    }

    let new_motors = [m_front, m_right, m_back, m_left];
    motors.update_from_arr(&new_motors);
    set_motors(new_motors);
}
