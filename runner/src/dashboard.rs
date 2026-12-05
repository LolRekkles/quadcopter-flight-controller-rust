use std::collections::VecDeque;
use std::io;
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

use crossterm::execute;
use crossterm::terminal::{EnterAlternateScreen, LeaveAlternateScreen};
use ratatui::backend::CrosstermBackend;
use ratatui::layout::{Constraint, Layout, Rect};
use ratatui::style::{Color, Modifier, Style};
use ratatui::symbols;
use ratatui::text::Line;
use ratatui::widgets::{Axis, Block, Borders, Cell, Chart, Dataset, GraphType, Row, Table};
use ratatui::Terminal;

use common_lib::mode_fsm::FlightMode;
use crate::runner_message_handling::CommTransport;

const VALUES_VECTOR_LEN: usize = 240;

#[derive(Debug, Clone, Copy)]
pub struct DashboardValues {
    pub mode: FlightMode,
    pub comm_mode: CommTransport,
    pub yaw: Option<f32>,
    pub filter_yaw: Option<f32>,
    pub dmp_yaw: Option<f32>,
    pub pitch: Option<f32>,
    pub roll: Option<f32>,
    pub dmp_pitch: Option<f32>,
    pub dmp_roll: Option<f32>,
    pub target_yaw: Option<f32>,
    pub target_pitch: Option<f32>,
    pub target_roll: Option<f32>,
    pub target_lift: Option<f32>,
    pub motor_1: Option<u16>,
    pub motor_2: Option<u16>,
    pub motor_3: Option<u16>,
    pub motor_4: Option<u16>,
    pub height_est: Option<f32>,
    pub height_target: Option<f32>,
    pub yaw_control_p: Option<f32>,
    pub pitch_control_p: Option<f32>,
    pub pitch_control_d: Option<f32>,
    pub roll_control_p: Option<f32>,
    pub roll_control_d: Option<f32>,
    pub height_control_p: Option<f32>,
    pub height_control_d: Option<f32>,
}


impl Default for DashboardValues {
    fn default() -> Self {
        Self {
            mode: FlightMode::Safe,
            comm_mode: CommTransport::Uart,
            yaw: None,
            filter_yaw: None,
            dmp_yaw: None,
            pitch: None,
            roll: None,
            dmp_pitch: None,
            dmp_roll: None,
            target_yaw: None,
            target_pitch: None,
            target_roll: None,
            target_lift: None,
            motor_1: None,
            motor_2: None,
            motor_3: None,
            motor_4: None,
            height_est: None,
            height_target: None,
            yaw_control_p: None,
            pitch_control_p: None,
            pitch_control_d: None,
            roll_control_p: None,
            roll_control_d: None,
            height_control_p: None,
            height_control_d: None,
        }
    }
}

#[derive(Debug)]
pub struct UI {
    pub telemetry: DashboardValues,
    pub received_packets: u64,
    pub hamming_error_count: u64,
    pub bad_msg_type_count: u64,
    pub drone_hamming_error_count: u64,
    pub drone_bad_msg_type_count: u64,
    pub unexpected_tick_count: u64,
    pub last_update: Option<Instant>,
    pub yaw_actual_hist: VecDeque<f64>,
    pub yaw_target_hist: VecDeque<f64>,
    pub pitch_actual_hist: VecDeque<f64>,
    pub pitch_target_hist: VecDeque<f64>,
    pub roll_actual_hist: VecDeque<f64>,
    pub roll_target_hist: VecDeque<f64>,
    pub log_lines: VecDeque<String>,
}

impl UI {
    pub fn new() -> Self {
        Self {
            telemetry: DashboardValues::default(),
            received_packets: 0,
            hamming_error_count: 0,
            bad_msg_type_count: 0,
            drone_hamming_error_count: 0,
            drone_bad_msg_type_count: 0,
            unexpected_tick_count: 0,
            last_update: None,
            yaw_actual_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            yaw_target_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            pitch_actual_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            pitch_target_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            roll_actual_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            roll_target_hist: VecDeque::with_capacity(VALUES_VECTOR_LEN),
            log_lines: VecDeque::with_capacity(10),
        }
    }

    pub fn push_sample(
        &mut self,
        yaw_actual: Option<f32>,
        yaw_target: Option<f32>,
        pitch_actual: Option<f32>,
        pitch_target: Option<f32>,
        roll_actual: Option<f32>,
        roll_target: Option<f32>,
    ) {
        self.yaw_actual_hist
            .push_back(yaw_actual.unwrap_or(0.0) as f64); // if value exists push it, otherwise push 0.0
        self.yaw_target_hist
            .push_back(yaw_target.unwrap_or(0.0) as f64);
        self.pitch_actual_hist
            .push_back(pitch_actual.unwrap_or(0.0) as f64);
        self.pitch_target_hist
            .push_back(pitch_target.unwrap_or(0.0) as f64);
        self.roll_actual_hist
            .push_back(roll_actual.unwrap_or(0.0) as f64);
        self.roll_target_hist
            .push_back(roll_target.unwrap_or(0.0) as f64);

        while self.yaw_actual_hist.len() > VALUES_VECTOR_LEN {
            let _ = self.yaw_actual_hist.pop_front(); // if we exceed the max length, remove the oldest value to make room for the new one
            let _ = self.yaw_target_hist.pop_front();
            let _ = self.pitch_actual_hist.pop_front();
            let _ = self.pitch_target_hist.pop_front();
            let _ = self.roll_actual_hist.pop_front();
            let _ = self.roll_target_hist.pop_front();
        }
    }

    pub fn push_log<S: Into<String>>(&mut self, message: S) {
        let message_string: String = message.into(); // convert message into a string

        self.log_lines.push_back(message_string); // add the log message to the end of the list

        while self.log_lines.len() > 15 { // keep only 15 most recent log messages
            self.log_lines.pop_front();
        }
    }
}

fn fmt_opt_f32(value: Option<f32>) -> String { // takes optional f32 value and converts it to a string
    match value {
        Some(v) => format!("{v:.3}"),
        None => "N/A".to_string(),
    }
}

fn fmt_opt_u16(value: Option<u16>) -> String { // takes optional u16 value and converts it to a string
    match value {
        Some(v) => v.to_string(),
        None => "N/A".to_string(),
    }
}

fn fmt_opt_u32(value: Option<u32>) -> String { // takes optional u32 value and converts it to a string
    match value {
        Some(v) => v.to_string(),
        None => "N/A".to_string(),
    }
}

fn fmt_opt_f64(v: Option<f64>) -> String { // takes optional f64 value and converts it to a string
    match v {
        Some(x) => format!("{x:.4}"),
        None => "N/A".to_string(),
    }
}

fn to_coordinates(series: &VecDeque<f64>) -> Vec<(f64, f64)> { // takes values (1.0, 1.5, 2.0) and converts them to coordinates (0.0, 1.0), (1.0, 1.5), (2.0, 2.0)
    let mut points: Vec<(f64, f64)> = Vec::new();

    for (i, y) in series.iter().enumerate() {
        points.push((i as f64, *y));
    }

    points
}

fn y_bounds(actual: &VecDeque<f64>, target: &VecDeque<f64>) -> [f64; 2] { // calculates min and max y values for bounds for graphs
    let mut min_val = 0.0_f64;
    let mut max_val = 1.0_f64;

    for value in actual.iter() {
        if *value < min_val {
            min_val = *value;
        }
        if *value > max_val {
            max_val = *value;
        }
    }

    for value in target.iter() {
        if *value < min_val {
            min_val = *value;
        }
        if *value > max_val {
            max_val = *value;
        }
    }

    if (max_val - min_val).abs() < 1e-6 {
        [min_val - 1.0, max_val + 1.0]
    } else {
        [min_val, max_val]
    }
}

fn avg_abs_error(actual: &VecDeque<f64>, target: &VecDeque<f64>) -> Option<f64> { // calculates average absolute error between target and actual
    let n = actual.len().min(target.len());
    if n == 0 {
        return None;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = actual[i];
        let t = target[i];

        let error = (a - t).abs();
        sum += error;
    }
    let average = sum / n as f64;
    Some(average)
}


fn render_pair_chart(
    frame: &mut ratatui::Frame,
    area: Rect,
    title: &str,
    actual: &VecDeque<f64>,
    target: &VecDeque<f64>,
    actual_color: Color,
    current_target: Option<f32>,
) {
    let x_len = actual.len().max(1) as f64;
    let y_axis_bounds = y_bounds(actual, target);
    let actual_points = to_coordinates(actual);
    let target_points = to_coordinates(target);

    let datasets = vec![
        Dataset::default()
            .name("Actual")
            .marker(symbols::Marker::Braille)
            .graph_type(GraphType::Line)
            .style(Style::default().fg(actual_color))
            .data(&actual_points),
        Dataset::default()
            .name("Target")
            .marker(symbols::Marker::Braille)
            .graph_type(GraphType::Line)
            .style(Style::default().fg(Color::White))
            .data(&target_points),
    ];

    let chart = Chart::new(datasets)
        .block(
            Block::default()
                .title(title)
                .title(Line::from(format!("target {}", fmt_opt_f32(current_target))).right_aligned())
                .borders(Borders::ALL),
        )
        .x_axis(Axis::default().title("Samples").bounds([0.0, x_len]))
        .y_axis(Axis::default().bounds(y_axis_bounds));

    frame.render_widget(chart, area);
}

pub fn start_dashboard_thread(state: Arc<Mutex<UI>>) -> thread::JoinHandle<()> {
    thread::spawn(move || {
        if let Err(e) = dashboard_loop(state) {
            eprintln!("Dashboard error: {e}");
        }
    })
}

fn dashboard_loop(state: Arc<Mutex<UI>>) -> io::Result<()> {
    let mut stdout = io::stdout();
    execute!(stdout, EnterAlternateScreen)?;

    let backend = CrosstermBackend::new(stdout);
    let mut terminal = Terminal::new(backend)?;
    terminal.clear()?;

    loop {
        let (
            telemetry,
            received_packets,
            hamming_error_count,
            bad_msg_type_count,
            drone_hamming_error_count,
            drone_bad_msg_type_count,
            unexpected_tick_count,
            yaw_actual_hist,
            yaw_target_hist,
            pitch_actual_hist,
            pitch_target_hist,
            roll_actual_hist,
            roll_target_hist,
            log_lines,
        ) = {
            let guard = state.lock().unwrap();
            (
                guard.telemetry,
                guard.received_packets,
                guard.hamming_error_count,
                guard.bad_msg_type_count,
                guard.drone_hamming_error_count,
                guard.drone_bad_msg_type_count,
                guard.unexpected_tick_count,
                guard.yaw_actual_hist.clone(),
                guard.yaw_target_hist.clone(),
                guard.pitch_actual_hist.clone(),
                guard.pitch_target_hist.clone(),
                guard.roll_actual_hist.clone(),
                guard.roll_target_hist.clone(),
                guard.log_lines.clone(),
            )
        };

        terminal.draw(|frame| {
            let outer =
                Layout::vertical([Constraint::Length(16), Constraint::Min(1)]).split(frame.area());
            let top = Layout::horizontal([Constraint::Percentage(55), Constraint::Percentage(45)])
                .split(outer[0]);

            let yaw_avg_err = avg_abs_error(&yaw_actual_hist, &yaw_target_hist);
            let pitch_avg_err = avg_abs_error(&pitch_actual_hist, &pitch_target_hist);
            let roll_avg_err = avg_abs_error(&roll_actual_hist, &roll_target_hist);


            let rows = [
                Row::new(vec!["Mode".to_string(), format!("{:?}", telemetry.mode)]),
                Row::new(vec!["Communication Mode".to_string(), format!("{:?}", telemetry.comm_mode)]),
                Row::new(vec![
                    "Avg. Error Y/P/R".to_string(),
                    format!(
                        "{}/{}/{}",
                        fmt_opt_f64(yaw_avg_err),
                        fmt_opt_f64(pitch_avg_err),
                        fmt_opt_f64(roll_avg_err),
                    ),
                ]),
                Row::new(vec![
                    "Filter vs DMP Y".to_string(),
                    format!(
                        "{}/{}",
                        fmt_opt_f32(telemetry.filter_yaw),
                        fmt_opt_f32(telemetry.dmp_yaw),
                    ),
                ]),
                Row::new(vec![
                    "Filter vs DMP P".to_string(),
                    format!(
                        "{}/{}",
                        fmt_opt_f32(telemetry.pitch),
                        fmt_opt_f32(telemetry.dmp_pitch),
                    ),
                ]),
                Row::new(vec![
                    "Filter vs DMP R".to_string(),
                    format!(
                        "{}/{}",
                        fmt_opt_f32(telemetry.roll),
                        fmt_opt_f32(telemetry.dmp_roll),
                    ),
                ]),
                Row::new(vec![
                    "Motors F/R/B/L".to_string(),
                    format!(
                        "{}/{}/{}/{}",
                        fmt_opt_u16(telemetry.motor_1),
                        fmt_opt_u16(telemetry.motor_2),
                        fmt_opt_u16(telemetry.motor_3),
                        fmt_opt_u16(telemetry.motor_4)
                    ),
                ]),
                Row::new(vec![
                    "Yaw Kp".to_string(),
                    fmt_opt_f32(telemetry.yaw_control_p),
                ]),
                Row::new(vec![
                    "Pitch Kp/Kd".to_string(),
                    format!("{} / {}", fmt_opt_f32(telemetry.pitch_control_p), fmt_opt_f32(telemetry.pitch_control_d)),
                ]),
                Row::new(vec![
                    "Roll Kp/Kd".to_string(),
                    format!("{} / {}", fmt_opt_f32(telemetry.roll_control_p), fmt_opt_f32(telemetry.roll_control_d)),
                ]),
                Row::new(vec![
                    "Packets".to_string(),
                    format!("{received_packets}"),
                ]),

                Row::new(vec![
                    "Height Est. / Target".to_string(),
                    format!("{} / {}", fmt_opt_f32(telemetry.height_est), fmt_opt_f32(telemetry.height_target)),
                ]),

                Row::new(vec![
                    "Height Control P / D".to_string(),
                    format!("{} / {}", fmt_opt_f32(telemetry.height_control_p), fmt_opt_f32(telemetry.height_control_d)),
                ]),

                Row::new(vec![
                    "Errs R(H/T) D(H/T) FSM".to_string(),
                    format!("{hamming_error_count}/{bad_msg_type_count}  {drone_hamming_error_count}/{drone_bad_msg_type_count}  {unexpected_tick_count}"),
                ]),
            ];

            let table = Table::new(
                rows,
                [Constraint::Percentage(40), Constraint::Percentage(60)],
            )
            .header(
                Row::new(vec![Cell::from("Field"), Cell::from("Value")]).style(
                    Style::default()
                        .fg(Color::Yellow)
                        .add_modifier(Modifier::BOLD),
                ),
            )
            .block(
                Block::default()
                    .title("Drone Dashboard")
                    .borders(Borders::ALL),
            );
            frame.render_widget(table, top[0]);

            let mut log_rows: Vec<Row> = Vec::new();

            for line in log_lines.iter().rev() { // we want to show the most recent log messages at the top, so we iterate in reverse order, and create a table
                let row = Row::new(vec![line.clone()]);
                log_rows.push(row);
            }
            let log_table = Table::new(log_rows, [Constraint::Percentage(100)])
                .block(
                    Block::default()
                        .title("Events")
                        .borders(Borders::ALL),
                );
            frame.render_widget(log_table, top[1]);

            let chart_rows = Layout::vertical([
                Constraint::Percentage(33),
                Constraint::Percentage(33),
                Constraint::Percentage(34),
            ])
            .split(outer[1]);

            render_pair_chart(
                frame,
                chart_rows[0],
                "Yaw (Actual vs Target)",
                &yaw_actual_hist,
                &yaw_target_hist,
                Color::Cyan,
                telemetry.target_yaw,
            );
            render_pair_chart(
                frame,
                chart_rows[1],
                "Pitch (Actual vs Target)",
                &pitch_actual_hist,
                &pitch_target_hist,
                Color::Green,
                telemetry.target_pitch,
            );
            render_pair_chart(
                frame,
                chart_rows[2],
                "Roll (Actual vs Target)",
                &roll_actual_hist,
                &roll_target_hist,
                Color::Magenta,
                telemetry.target_roll,
            );
        })?;

        thread::sleep(Duration::from_millis(100));
    }

    #[allow(unreachable_code)]
    {
        execute!(terminal.backend_mut(), LeaveAlternateScreen)?;
        Ok(())
    }
}
