pub const SYNC_BYTE: u8 = 0xFF;
#[derive(Clone, Copy, Debug)]
pub enum RxState {
    WaitSync,
    WaitMessageType,
    WaitForCompletePayload
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RunnerToDroneMessageType {
    // Do not use 0x0F as to reduce risk of potentially confounding with start byte
    // Only use lower 4 bits for message types. If more are needed, we can extend the protocol.
    ModeChange = 0x01,
    YPRLiftTargetChange = 0x02,
    ModeRequestRetransmit = 0x03,
    Heartbeat = 0x04,
    AdjustPidValue = 0x05,
    ToggleCommType = 0x06,
    Invalid = 0x0F
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DroneToRunnerMessageType {
    // Do not use 0x0F as to reduce risk of potentially confounding with start byte
    // Only use lower 4 bits for message types. If more are needed, we can extend the protocol.
    ModeChangeAck = 0x01,
    YPRLiftTargetChangeAck = 0x02,
    TelemetryData = 0x03,
    ModeRetransmit = 0x04,
    KPDValuesChanged = 0x05,
    ToggleCommTypeAck = 0x06,
    ToggleCommTypeRejected = 0x07,
    PanicComplete = 0x0A,
    ErrorMessage = 0x0B,
    ModeChangeRejected = 0x0C,
    Panic = 0x0D,
    Invalid = 0x0F
}

impl TryFrom<u8> for RunnerToDroneMessageType {
    type Error = ();

    fn try_from(v: u8) -> Result<Self, Self::Error> {
        match v {
            0x01 => Ok(Self::ModeChange),
            0x02 => Ok(Self::YPRLiftTargetChange),
            0x03 => Ok(Self::ModeRequestRetransmit),
            0x04 => Ok(Self::Heartbeat),
            0x05 => Ok(Self::AdjustPidValue),
            0x06 => Ok(Self::ToggleCommType),
            _ => Err(()),
        }
    }
}

impl TryFrom<u8> for DroneToRunnerMessageType {
    type Error = ();

    fn try_from(v: u8) -> Result<Self, Self::Error> {
        match v {
            0x01 => Ok(Self::ModeChangeAck),
            0x02 => Ok(Self::YPRLiftTargetChangeAck),
            0x03 => Ok(Self::TelemetryData),
            0x04 => Ok(Self::ModeRetransmit),
            0x05 => Ok(Self::KPDValuesChanged),
            0x06 => Ok(Self::ToggleCommTypeAck),
            0x07 => Ok(Self::ToggleCommTypeRejected),
            0x0A => Ok(Self::PanicComplete),
            0x0B => Ok(Self::ErrorMessage),
            0x0C => Ok(Self::ModeChangeRejected),
            0x0D => Ok(Self::Panic),
            _ => Err(()),
        }
    }
}

impl RunnerToDroneMessageType {
    pub fn payload_bytes(&self) -> usize {
        match self {
            Self::ModeChange => 1,
            Self::YPRLiftTargetChange => 20,
            Self::ModeRequestRetransmit => 0,
            Self::Heartbeat => 0,
            Self::AdjustPidValue => 6,
            Self::ToggleCommType => 0,
            Self::Invalid => 0,
        }
    }
}

impl DroneToRunnerMessageType {
    pub fn payload_bytes(&self) -> usize {
        match self {
            Self::ModeChangeAck => 1,
            Self::YPRLiftTargetChangeAck => 0, // TODO:: Maybe we want to send the values back?
            Self::TelemetryData => 82, // Mode(1) + YPR(15) + YPRL targets(20) + Motors 4×u16(12) + FSM tick(3) + Drone Hamming errs(3) + Drone bad msg type(3) + DMP YPR(15) + Height target & est (10)
            Self::ModeRetransmit => 1,
            Self::KPDValuesChanged => 6,
            Self::ToggleCommTypeAck => 0,
            Self::ToggleCommTypeRejected => 0,
            Self::PanicComplete => 0,
            Self::ErrorMessage => 253,
            Self::ModeChangeRejected => 1, // TODO:: For now just sending mode the drone is in. Maybe we want to bundle some kind of explanation?
            Self::Panic => 0,
            Self::Invalid => 0,
        }
    }
}

pub enum PidAdjustmentType {
    YawControlP = 0x01,
    PitchControlP = 0x02,
    PitchControlD = 0x03,
    RollControlP = 0x04,
    RollControlD = 0x05,
    HeightControlP = 0x06,
    HeightControlD = 0x07,
}

impl TryFrom<u8> for PidAdjustmentType {
    type Error = ();

    fn try_from(v: u8) -> Result<Self, Self::Error> {
        match v {
            0x01 => Ok(Self::YawControlP),
            0x02 => Ok(Self::PitchControlP),
            0x03 => Ok(Self::PitchControlD),
            0x04 => Ok(Self::RollControlP),
            0x05 => Ok(Self::RollControlD),
            0x06 => Ok(Self::HeightControlP),
            0x07 => Ok(Self::HeightControlD),
            _ => Err(()),
        }
    }
}
