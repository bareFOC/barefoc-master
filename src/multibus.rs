//! 4-byte-aligned SimpleFOC MultiBus register profile and host client.
//!
//! Mirrors `barefoc-drivers/src/comms/registers.rs` (`RegisterId`,
//! `ALIGNED_OFFSETS`, `aligned_offset()`) and
//! `barefoc-comms/barefoc-multibus/src/profile.rs` (`reg_offset`,
//! `REG_MOTOR_SELECT`, `REG_CALIB_CMD`, `REG_SAVE_CONFIG`,
//! `REG_COUPLING_MASK_OFFSET`) without pulling motor-control math or driver crates
//! into a host MCU binary.
//!
//! Every register in [`RegisterId::ALL`] occupies a strict 4-byte-aligned,
//! non-overlapping slot at [`RegisterId::aligned_offset`].

use crate::registers::CMD_SAVE_CONFIG;
use crate::transport::{Transport, TransportError};

/// SimpleFOC universal register identifiers matching `barefoc-drivers` 1:1 (`0x00`..`0xB4`).
///
/// Upstream: `barefoc-drivers/barefoc-drivers/src/comms/registers.rs` (`RegisterId`).
#[allow(non_camel_case_types)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
#[repr(u8)]
pub enum RegisterId {
    /// Motor status (lifecycle state machine) - RO (1 byte).
    Status = 0x00,
    /// Target setpoint (angle, velocity, or torque) - R/W (float, 4 bytes).
    Target = 0x01,
    /// Global enable command for all motors - WO (1 byte).
    EnableAll = 0x03,
    /// Motor enabled state - R/W (1 byte).
    Enable = 0x04,
    /// Motion control mode - R/W (1 byte).
    ControlMode = 0x05,
    /// Torque control mode - R/W (1 byte).
    TorqueMode = 0x06,
    /// PWM modulation strategy - R/W (1 byte).
    ModulationMode = 0x07,
    /// Current shaft angle - RO (float, 4 bytes).
    Angle = 0x09,
    /// Shaft position (rotations + angle in radians) - RO (8 bytes).
    Position = 0x10,
    /// Shaft velocity in rad/s - RO (float, 4 bytes).
    Velocity = 0x11,
    /// Raw sensor angle in radians - RO (float, 4 bytes).
    SensorAngle = 0x12,
    /// Mechanical sensor angle in radians - RO (float, 4 bytes).
    SensorMechanicalAngle = 0x13,
    /// Sensor velocity in rad/s - RO (float, 4 bytes).
    SensorVelocity = 0x14,
    /// Sensor measurement timestamp (microseconds) - RO (u32, 4 bytes).
    SensorTimestamp = 0x15,
    /// Three-phase voltages (Ua, Ub, Uc) - R/W (12 bytes).
    PhaseVoltage = 0x16,
    /// Three-phase drive states - R/W (3 bytes).
    PhaseState = 0x17,
    /// Driver stage enable flag - WO (1 byte).
    DriverEnable = 0x18,
    /// Telemetry configuration register - R/W (1 byte).
    TelemetryReg = 0x1A,
    /// Selected telemetry channel index - R/W (1 byte).
    TelemetryCtrl = 0x1B,
    /// Telemetry downsample rate - R/W (u32, 4 bytes).
    TelemetryDownsample = 0x1C,
    /// Control loop iterations per second - RO (u32, 4 bytes).
    IterationsSec = 0x1D,
    /// Q-axis voltage - RO (float, 4 bytes).
    VoltageQ = 0x20,
    /// D-axis voltage - RO (float, 4 bytes).
    VoltageD = 0x21,
    /// Q-axis current - RO (float, 4 bytes).
    CurrentQ = 0x22,
    /// D-axis current - RO (float, 4 bytes).
    CurrentD = 0x23,
    /// Phase A current - RO (float, 4 bytes).
    CurrentA = 0x24,
    /// Phase B current - RO (float, 4 bytes).
    CurrentB = 0x25,
    /// Phase C current - RO (float, 4 bytes).
    CurrentC = 0x26,
    /// Three-phase currents (Ia, Ib, Ic) - RO (12 bytes).
    CurrentABC = 0x27,
    /// DC bus current - RO (float, 4 bytes).
    CurrentDC = 0x28,
    /// Velocity PID proportional gain - R/W (float, 4 bytes).
    VelPidP = 0x30,
    /// Velocity PID integral gain - R/W (float, 4 bytes).
    VelPidI = 0x31,
    /// Velocity PID derivative gain - R/W (float, 4 bytes).
    VelPidD = 0x32,
    /// Velocity PID output limit - R/W (float, 4 bytes).
    VelPidLim = 0x33,
    /// Velocity PID output ramp limit - R/W (float, 4 bytes).
    VelPidRamp = 0x34,
    /// Velocity low-pass filter time constant Tf - R/W (float, 4 bytes).
    VelLpfT = 0x35,
    /// Angle PID proportional gain - R/W (float, 4 bytes).
    AngPidP = 0x36,
    /// Angle PID integral gain - R/W (float, 4 bytes).
    AngPidI = 0x37,
    /// Angle PID derivative gain - R/W (float, 4 bytes).
    AngPidD = 0x38,
    /// Angle PID output limit - R/W (float, 4 bytes).
    AngPidLim = 0x39,
    /// Angle PID output ramp limit - R/W (float, 4 bytes).
    AngPidRamp = 0x3A,
    /// Angle low-pass filter time constant Tf - R/W (float, 4 bytes).
    AngLpfT = 0x3B,
    /// Q-axis current PID proportional gain - R/W (float, 4 bytes).
    CurQPidP = 0x40,
    /// Q-axis current PID integral gain - R/W (float, 4 bytes).
    CurQPidI = 0x41,
    /// Q-axis current PID derivative gain - R/W (float, 4 bytes).
    CurQPidD = 0x42,
    /// Q-axis current PID output limit - R/W (float, 4 bytes).
    CurQPidLim = 0x43,
    /// Q-axis current PID output ramp limit - R/W (float, 4 bytes).
    CurQPidRamp = 0x44,
    /// Q-axis current low-pass filter time constant Tf - R/W (float, 4 bytes).
    CurQLpfT = 0x45,
    /// D-axis current PID proportional gain - R/W (float, 4 bytes).
    CurDPidP = 0x46,
    /// D-axis current PID integral gain - R/W (float, 4 bytes).
    CurDPidI = 0x47,
    /// D-axis current PID derivative gain - R/W (float, 4 bytes).
    CurDPidD = 0x48,
    /// D-axis current PID output limit - R/W (float, 4 bytes).
    CurDPidLim = 0x49,
    /// D-axis current PID output ramp limit - R/W (float, 4 bytes).
    CurDPidRamp = 0x4A,
    /// D-axis current low-pass filter time constant Tf - R/W (float, 4 bytes).
    CurDLpfT = 0x4B,
    /// Global voltage limit - R/W (float, 4 bytes).
    VoltageLimit = 0x50,
    /// Global current limit - R/W (float, 4 bytes).
    CurrentLimit = 0x51,
    /// Global velocity limit - R/W (float, 4 bytes).
    VelocityLimit = 0x52,
    /// Driver voltage limit - R/W (float, 4 bytes).
    DriverVoltageLimit = 0x53,
    /// Driver PWM switching frequency - R/W (u32, 4 bytes).
    PwmFrequency = 0x54,
    /// Driver power supply voltage - R/W (float, 4 bytes).
    DriverVoltagePsu = 0x55,
    /// Sensor alignment voltage - R/W (float, 4 bytes).
    VoltageSensorAlign = 0x56,
    /// Minimum soft position limit (rad) - R/W (float, 4 bytes).
    MinPositionLimit = 0x57,
    /// Maximum soft position limit (rad) - R/W (float, 4 bytes).
    MaxPositionLimit = 0x58,
    /// Kinematic stall timeout (ms) - R/W (u32, 4 bytes).
    StallTimeoutMs = 0x59,
    /// Latched hardware error status bitmask - RO (u16, 2 bytes).
    HardwareErrorStatus = 0x5A,
    /// Measured DC bus supply voltage (V) - RO (float, 4 bytes).
    PresentBusVoltage = 0x5B,
    /// Measured stage/motor temperature (deg C) - RO (float, 4 bytes).
    PresentTemperature = 0x5C,
    /// Motion control loop decimation - R/W (1 byte).
    MotionDownsample = 0x5F,
    /// Absolute zero electric angle - R/W (float, 4 bytes).
    ZeroElectricAngle = 0x60,
    /// Sensor rotation direction - R/W (1 byte).
    SensorDirection = 0x61,
    /// Sensor zero offset in radians - R/W (float, 4 bytes).
    ZeroOffset = 0x62,
    /// Number of motor pole pairs - R/W (1 byte).
    PolePairs = 0x63,
    /// Motor phase resistance in ohms - R/W (float, 4 bytes).
    PhaseResistance = 0x64,
    /// Motor KV rating (rpm/V) - R/W (float, 4 bytes).
    KV = 0x65,
    /// Motor phase inductance in henries - R/W (float, 4 bytes).
    Inductance = 0x66,
    /// Phase A current sense gain - R/W (float, 4 bytes).
    CurAGain = 0x67,
    /// Phase B current sense gain - R/W (float, 4 bytes).
    CurBGain = 0x68,
    /// Phase C current sense gain - R/W (float, 4 bytes).
    CurCGain = 0x69,
    /// Phase A current sense offset - R/W (float, 4 bytes).
    CurAOffset = 0x6A,
    /// Phase B current sense offset - R/W (float, 4 bytes).
    CurBOffset = 0x6B,
    /// Phase C current sense offset - R/W (float, 4 bytes).
    CurCOffset = 0x6C,
    /// Selected motor index in multi-motor actuator - R/W (1 byte).
    MotorSelect = 0x70,
    /// Number of motors attached - RO (1 byte).
    NumMotors = 0x71,
    /// System uptime / timestamp (milliseconds) - RO (u32, 4 bytes).
    SysTime = 0x72,
    /// Motor communication address - R/W (1 byte).
    MotorAddress = 0x7F,
    /// Kinematics: transmission type discriminator - R/W (1 byte).
    TransmissionType = 0x80,
    /// Kinematics: gear ratio - R/W (float, 4 bytes).
    GearRatio = 0x81,
    /// Kinematics: backlash delta - R/W (float, 4 bytes).
    BacklashDelta = 0x82,
    /// Kinematics: omega threshold - R/W (float, 4 bytes).
    OmegaThresh = 0x83,
    /// Kinematics: torsional stiffness - R/W (float, 4 bytes).
    TorsionalStiffness = 0x84,
    /// Kinematics: joint zero offset for axis Alpha - R/W (float, 4 bytes).
    JointOffsetAlpha = 0x85,
    /// Kinematics: joint zero offset for axis Beta - R/W (float, 4 bytes).
    JointOffsetBeta = 0x86,
    /// Kinematics: target joint angle for axis Alpha - R/W (float, 4 bytes).
    JointTargetAlpha = 0x87,
    /// Kinematics: target joint angle for axis Beta - R/W (float, 4 bytes).
    JointTargetBeta = 0x88,
    /// Kinematics: measured joint angle for axis Alpha - RO (float, 4 bytes).
    JointAngleAlpha = 0x89,
    /// Kinematics: measured joint angle for axis Beta - RO (float, 4 bytes).
    JointAngleBeta = 0x8A,
    /// Kinematics: measured joint velocity for axis Alpha - RO (float, 4 bytes).
    JointVelocityAlpha = 0x8B,
    /// Kinematics: measured joint velocity for axis Beta - RO (float, 4 bytes).
    JointVelocityBeta = 0x8C,
    /// Kinematics: outer position loop downsample ratio - R/W (1 byte).
    OuterDownsample = 0x8D,
    /// Kinematics: calibration state - RO (1 byte).
    CalibState = 0x8E,
    /// Kinematics: calibration progress - RO (1 byte).
    CalibProgress = 0x8F,
    /// Kinematics: outer PID proportional gain for axis Alpha - R/W (float, 4 bytes).
    OuterPidAlpha_P = 0x90,
    /// Kinematics: outer PID integral gain for axis Alpha - R/W (float, 4 bytes).
    OuterPidAlpha_I = 0x91,
    /// Kinematics: outer PID derivative gain for axis Alpha - R/W (float, 4 bytes).
    OuterPidAlpha_D = 0x92,
    /// Kinematics: outer PID output limit for axis Alpha - R/W (float, 4 bytes).
    OuterPidAlpha_Lim = 0x93,
    /// Kinematics: outer PID output ramp limit for axis Alpha - R/W (float, 4 bytes).
    OuterPidAlpha_Ramp = 0x94,
    /// Kinematics: outer PID proportional gain for axis Beta - R/W (float, 4 bytes).
    OuterPidBeta_P = 0x95,
    /// Kinematics: outer PID integral gain for axis Beta - R/W (float, 4 bytes).
    OuterPidBeta_I = 0x96,
    /// Kinematics: outer PID derivative gain for axis Beta - R/W (float, 4 bytes).
    OuterPidBeta_D = 0x97,
    /// Kinematics: outer PID output limit for axis Beta - R/W (float, 4 bytes).
    OuterPidBeta_Lim = 0x98,
    /// Kinematics: outer PID output ramp limit for axis Beta - R/W (float, 4 bytes).
    OuterPidBeta_Ramp = 0x99,
    /// Kinematics: coupled differential matrix element T11 - R/W (float, 4 bytes).
    DiffMatrix_T11 = 0x9A,
    /// Kinematics: coupled differential matrix element T12 - R/W (float, 4 bytes).
    DiffMatrix_T12 = 0x9B,
    /// Kinematics: coupled differential matrix element T21 - R/W (float, 4 bytes).
    DiffMatrix_T21 = 0x9C,
    /// Kinematics: coupled differential matrix element T22 - R/W (float, 4 bytes).
    DiffMatrix_T22 = 0x9D,
    /// Kinematics: analytical linkage ground frame length L1 - R/W (float, 4 bytes).
    LinkageL1 = 0x9E,
    /// Kinematics: analytical linkage lengths [L2, L3, L4] - R/W (12 bytes).
    LinkageL2_L4 = 0x9F,
    /// Kinematics: LUT minimum motor angle - R/W (float, 4 bytes).
    LutMotMin = 0xA0,
    /// Kinematics: LUT maximum motor angle - R/W (float, 4 bytes).
    LutMotMax = 0xA1,
    /// Kinematics: LUT capacity / number of points - RO (u16, 2 bytes).
    LutPoints = 0xA2,
    /// Kinematics: LUT sample point index pointer - R/W (u16, 2 bytes).
    LutPointIndex = 0xA3,
    /// Kinematics: LUT sample point value at current index - R/W (float, 4 bytes).
    LutPointValue = 0xA4,
    /// Kinematics: LUT monotonicity status - RO (1 byte).
    LutStatus = 0xA5,
    /// Kinematics: calibration trigger command - R/W (1 byte).
    CalibCommand = 0xB0,
    /// Kinematics: calibration hard-stop search torque/current limit - R/W (float, 4 bytes).
    CalibProbeLimit = 0xB1,
    /// Kinematics: calibration sweep velocity - R/W (float, 4 bytes).
    CalibSweepVel = 0xB2,
    /// Kinematics: calibration stall detection threshold - R/W (float, 4 bytes).
    CalibStallThresh = 0xB3,
    /// Kinematics: flash storage status - RO (1 byte).
    FlashStatus = 0xB4,
    /// Kinematics: alpha-axis ADRC controller bandwidth ωc - R/W (float, 4 bytes).
    AdrcAlphaOmegaC = 0xE5,
    /// Kinematics: alpha-axis ADRC observer bandwidth ωo - R/W (float, 4 bytes).
    AdrcAlphaOmegaO = 0xE6,
    /// Kinematics: alpha-axis ADRC nominal control gain b0 - R/W (float, 4 bytes).
    AdrcAlphaB0 = 0xE7,
    /// Kinematics: alpha-axis ADRC symmetric output limit - R/W (float, 4 bytes).
    AdrcAlphaLim = 0xE8,
    /// Kinematics: beta-axis ADRC controller bandwidth ωc - R/W (float, 4 bytes).
    AdrcBetaOmegaC = 0xE9,
    /// Kinematics: beta-axis ADRC observer bandwidth ωo - R/W (float, 4 bytes).
    AdrcBetaOmegaO = 0xEA,
    /// Kinematics: beta-axis ADRC nominal control gain b0 - R/W (float, 4 bytes).
    AdrcBetaB0 = 0xEB,
    /// Kinematics: beta-axis ADRC symmetric output limit - R/W (float, 4 bytes).
    AdrcBetaLim = 0xEC,
    /// Kinematics: alpha-axis outer-controller selector (`0`=PID, `1`=ADRC) - R/W (1 byte).
    OuterControllerAlpha = 0xED,
    /// Kinematics: beta-axis outer-controller selector (`0`=PID, `1`=ADRC) - R/W (1 byte).
    OuterControllerBeta = 0xEE,
}

impl RegisterId {
    /// Complete ordered list of all 138 [`RegisterId`] variants.
    pub const ALL: [RegisterId; 138] = [
        RegisterId::Status,
        RegisterId::Target,
        RegisterId::EnableAll,
        RegisterId::Enable,
        RegisterId::ControlMode,
        RegisterId::TorqueMode,
        RegisterId::ModulationMode,
        RegisterId::Angle,
        RegisterId::Position,
        RegisterId::Velocity,
        RegisterId::SensorAngle,
        RegisterId::SensorMechanicalAngle,
        RegisterId::SensorVelocity,
        RegisterId::SensorTimestamp,
        RegisterId::PhaseVoltage,
        RegisterId::PhaseState,
        RegisterId::DriverEnable,
        RegisterId::TelemetryReg,
        RegisterId::TelemetryCtrl,
        RegisterId::TelemetryDownsample,
        RegisterId::IterationsSec,
        RegisterId::VoltageQ,
        RegisterId::VoltageD,
        RegisterId::CurrentQ,
        RegisterId::CurrentD,
        RegisterId::CurrentA,
        RegisterId::CurrentB,
        RegisterId::CurrentC,
        RegisterId::CurrentABC,
        RegisterId::CurrentDC,
        RegisterId::VelPidP,
        RegisterId::VelPidI,
        RegisterId::VelPidD,
        RegisterId::VelPidLim,
        RegisterId::VelPidRamp,
        RegisterId::VelLpfT,
        RegisterId::AngPidP,
        RegisterId::AngPidI,
        RegisterId::AngPidD,
        RegisterId::AngPidLim,
        RegisterId::AngPidRamp,
        RegisterId::AngLpfT,
        RegisterId::CurQPidP,
        RegisterId::CurQPidI,
        RegisterId::CurQPidD,
        RegisterId::CurQPidLim,
        RegisterId::CurQPidRamp,
        RegisterId::CurQLpfT,
        RegisterId::CurDPidP,
        RegisterId::CurDPidI,
        RegisterId::CurDPidD,
        RegisterId::CurDPidLim,
        RegisterId::CurDPidRamp,
        RegisterId::CurDLpfT,
        RegisterId::VoltageLimit,
        RegisterId::CurrentLimit,
        RegisterId::VelocityLimit,
        RegisterId::DriverVoltageLimit,
        RegisterId::PwmFrequency,
        RegisterId::DriverVoltagePsu,
        RegisterId::VoltageSensorAlign,
        RegisterId::MinPositionLimit,
        RegisterId::MaxPositionLimit,
        RegisterId::StallTimeoutMs,
        RegisterId::HardwareErrorStatus,
        RegisterId::PresentBusVoltage,
        RegisterId::PresentTemperature,
        RegisterId::MotionDownsample,
        RegisterId::ZeroElectricAngle,
        RegisterId::SensorDirection,
        RegisterId::ZeroOffset,
        RegisterId::PolePairs,
        RegisterId::PhaseResistance,
        RegisterId::KV,
        RegisterId::Inductance,
        RegisterId::CurAGain,
        RegisterId::CurBGain,
        RegisterId::CurCGain,
        RegisterId::CurAOffset,
        RegisterId::CurBOffset,
        RegisterId::CurCOffset,
        RegisterId::MotorSelect,
        RegisterId::NumMotors,
        RegisterId::SysTime,
        RegisterId::MotorAddress,
        RegisterId::TransmissionType,
        RegisterId::GearRatio,
        RegisterId::BacklashDelta,
        RegisterId::OmegaThresh,
        RegisterId::TorsionalStiffness,
        RegisterId::JointOffsetAlpha,
        RegisterId::JointOffsetBeta,
        RegisterId::JointTargetAlpha,
        RegisterId::JointTargetBeta,
        RegisterId::JointAngleAlpha,
        RegisterId::JointAngleBeta,
        RegisterId::JointVelocityAlpha,
        RegisterId::JointVelocityBeta,
        RegisterId::OuterDownsample,
        RegisterId::CalibState,
        RegisterId::CalibProgress,
        RegisterId::OuterPidAlpha_P,
        RegisterId::OuterPidAlpha_I,
        RegisterId::OuterPidAlpha_D,
        RegisterId::OuterPidAlpha_Lim,
        RegisterId::OuterPidAlpha_Ramp,
        RegisterId::OuterPidBeta_P,
        RegisterId::OuterPidBeta_I,
        RegisterId::OuterPidBeta_D,
        RegisterId::OuterPidBeta_Lim,
        RegisterId::OuterPidBeta_Ramp,
        RegisterId::DiffMatrix_T11,
        RegisterId::DiffMatrix_T12,
        RegisterId::DiffMatrix_T21,
        RegisterId::DiffMatrix_T22,
        RegisterId::LinkageL1,
        RegisterId::LinkageL2_L4,
        RegisterId::LutMotMin,
        RegisterId::LutMotMax,
        RegisterId::LutPoints,
        RegisterId::LutPointIndex,
        RegisterId::LutPointValue,
        RegisterId::LutStatus,
        RegisterId::CalibCommand,
        RegisterId::CalibProbeLimit,
        RegisterId::CalibSweepVel,
        RegisterId::CalibStallThresh,
        RegisterId::FlashStatus,
        RegisterId::AdrcAlphaOmegaC,
        RegisterId::AdrcAlphaOmegaO,
        RegisterId::AdrcAlphaB0,
        RegisterId::AdrcAlphaLim,
        RegisterId::AdrcBetaOmegaC,
        RegisterId::AdrcBetaOmegaO,
        RegisterId::AdrcBetaB0,
        RegisterId::AdrcBetaLim,
        RegisterId::OuterControllerAlpha,
        RegisterId::OuterControllerBeta,
    ];

    /// Return the expected binary payload size in bytes for this register.
    pub const fn expected_size(&self) -> usize {
        match self {
            RegisterId::Status
            | RegisterId::EnableAll
            | RegisterId::Enable
            | RegisterId::ControlMode
            | RegisterId::TorqueMode
            | RegisterId::ModulationMode
            | RegisterId::DriverEnable
            | RegisterId::TelemetryCtrl
            | RegisterId::TelemetryReg
            | RegisterId::MotionDownsample
            | RegisterId::SensorDirection
            | RegisterId::PolePairs
            | RegisterId::MotorAddress
            | RegisterId::MotorSelect
            | RegisterId::NumMotors
            | RegisterId::TransmissionType
            | RegisterId::OuterDownsample
            | RegisterId::CalibState
            | RegisterId::CalibProgress
            | RegisterId::LutStatus
            | RegisterId::CalibCommand
            | RegisterId::FlashStatus
            | RegisterId::OuterControllerAlpha
            | RegisterId::OuterControllerBeta => 1,

            RegisterId::LutPoints | RegisterId::LutPointIndex | RegisterId::HardwareErrorStatus => {
                2
            }

            RegisterId::PhaseState => 3,

            RegisterId::Position => 8,

            RegisterId::PhaseVoltage | RegisterId::CurrentABC | RegisterId::LinkageL2_L4 => 12,

            _ => 4,
        }
    }

    /// Precomputed 4-byte-aligned, non-overlapping byte offsets for [`RegisterId::ALL`].
    pub const ALIGNED_OFFSETS: [u16; 138] = {
        let mut offsets = [0u16; 138];
        let mut cursor = 0usize;
        let mut i = 0usize;
        while i < 138 {
            offsets[i] = cursor as u16;
            let size = Self::ALL[i].expected_size();
            let stride = (size + 3) & !3;
            cursor += stride;
            i += 1;
        }
        offsets
    };

    /// Total byte span occupied by all registers in [`RegisterId::ALL`], 4-byte aligned.
    pub const ALIGNED_SPAN: u16 = {
        let last_idx = 137usize;
        let last_off = Self::ALIGNED_OFFSETS[last_idx] as usize;
        let last_stride = (Self::ALL[last_idx].expected_size() + 3) & !3;
        (last_off + last_stride) as u16
    };

    /// Return the 4-byte-aligned, non-overlapping byte offset for this register
    /// in a MultiBus `RegMap`.
    pub const fn aligned_offset(self) -> u16 {
        let mut i = 0usize;
        while i < 138 {
            if Self::ALL[i] as u8 == self as u8 {
                return Self::ALIGNED_OFFSETS[i];
            }
            i += 1;
        }
        0
    }

    /// Resolve a 4-byte-aligned byte offset back to its [`RegisterId`].
    pub const fn from_aligned_offset(offset: u16) -> Option<Self> {
        let mut i = 0usize;
        while i < 138 {
            if Self::ALIGNED_OFFSETS[i] == offset {
                return Some(Self::ALL[i]);
            }
            i += 1;
        }
        None
    }
}

/// Return the 4-byte-aligned, non-overlapping byte offset for `id`.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/profile.rs` (`reg_offset`).
#[inline]
pub const fn reg_offset(id: RegisterId) -> u16 {
    id.aligned_offset()
}

/// Universal register offset for the multi-motor selector (`MotorSelect`, 4-byte aligned).
pub const REG_MOTOR_SELECT: u16 = RegisterId::MotorSelect.aligned_offset();

/// Universal register offset for `CalibCommand` (4-byte aligned).
pub const REG_CALIB_CMD: u16 = RegisterId::CalibCommand.aligned_offset();

/// Universal register offset for SaveConfig command trigger (non-overlapping, 4-byte aligned).
pub const REG_SAVE_CONFIG: u16 = RegisterId::ALIGNED_SPAN;

/// Byte offset of `CouplingMask` in the generic MultiBus register profile.
///
/// The logical control-table address is `REG_COUPLING_MASK` (`0xE3`); the generic
/// profile uses 4-byte-aligned byte offsets, so the extension slot is used here.
pub const REG_COUPLING_MASK_OFFSET: u16 = RegisterId::ALIGNED_SPAN + 4;

/// Clamp a coupling bitmask to non-overlapping 1-DOF/2-DOF combinations.
const fn clamp_coupling_mask(mask: u8) -> u8 {
    const PAIRS: [(u8, u8, u8); 6] = [
        (0x01, 0, 1),
        (0x02, 2, 3),
        (0x04, 1, 2),
        (0x08, 0, 2),
        (0x10, 0, 3),
        (0x20, 1, 3),
    ];
    let mut out = 0u8;
    let mut used = 0u8;
    let mut i = 0;
    while i < PAIRS.len() {
        let (bit, a, b) = PAIRS[i];
        if (mask & bit) != 0 {
            let pair_motors = (1u8 << a) | (1u8 << b);
            if (used & pair_motors) == 0 {
                out |= bit;
                used |= pair_motors;
            }
        }
        i += 1;
    }
    out
}

/// Host-side client for a node running the 4-byte-aligned SimpleFOC MultiBus profile.
///
/// Every register access resolves [`RegisterId::aligned_offset`] (`reg_offset`)
/// rather than legacy 1-byte-spaced enum discriminants.
///
/// Upstream: `barefoc-comms/barefoc-multibus/src/profile.rs` (`simplefoc_profile`,
/// `multi_motor_profile`).
pub struct SimpleFocClient<T> {
    node: u8,
    transport: T,
}

impl<T> SimpleFocClient<T> {
    /// Bind a client to `node` on `transport`.
    pub const fn new(node: u8, transport: T) -> Self {
        Self { node, transport }
    }

    /// Node address this client is bound to.
    pub const fn node(&self) -> u8 {
        self.node
    }

    /// Borrow the underlying transport.
    pub fn transport(&self) -> &T {
        &self.transport
    }

    /// Mutably borrow the underlying transport.
    pub fn transport_mut(&mut self) -> &mut T {
        &mut self.transport
    }

    /// Consume the client and return the underlying transport.
    pub fn into_inner(self) -> T {
        self.transport
    }
}

impl<T: Transport> SimpleFocClient<T> {
    /// Read a `u8` register by [`RegisterId`].
    pub fn read_u8(&mut self, id: RegisterId) -> Result<u8, TransportError<T::Error>> {
        let mut buf = [0u8; 1];
        self.transport.read(self.node, reg_offset(id), &mut buf)?;
        Ok(buf[0])
    }

    /// Write a `u8` register by [`RegisterId`].
    pub fn write_u8(&mut self, id: RegisterId, value: u8) -> Result<(), TransportError<T::Error>> {
        self.transport.write(self.node, reg_offset(id), &[value])
    }

    /// Read a little-endian `u16` register by [`RegisterId`].
    pub fn read_u16(&mut self, id: RegisterId) -> Result<u16, TransportError<T::Error>> {
        let mut buf = [0u8; 2];
        self.transport.read(self.node, reg_offset(id), &mut buf)?;
        Ok(u16::from_le_bytes(buf))
    }

    /// Write a little-endian `u16` register by [`RegisterId`].
    pub fn write_u16(&mut self, id: RegisterId, value: u16) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, reg_offset(id), &value.to_le_bytes())
    }

    /// Read a little-endian `u32` register by [`RegisterId`].
    pub fn read_u32(&mut self, id: RegisterId) -> Result<u32, TransportError<T::Error>> {
        let mut buf = [0u8; 4];
        self.transport.read(self.node, reg_offset(id), &mut buf)?;
        Ok(u32::from_le_bytes(buf))
    }

    /// Write a little-endian `u32` register by [`RegisterId`].
    pub fn write_u32(&mut self, id: RegisterId, value: u32) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, reg_offset(id), &value.to_le_bytes())
    }

    /// Read a little-endian `f32` register by [`RegisterId`].
    pub fn read_f32(&mut self, id: RegisterId) -> Result<f32, TransportError<T::Error>> {
        let mut buf = [0u8; 4];
        self.transport.read(self.node, reg_offset(id), &mut buf)?;
        Ok(f32::from_le_bytes(buf))
    }

    /// Write a little-endian `f32` register by [`RegisterId`].
    pub fn write_f32(&mut self, id: RegisterId, value: f32) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, reg_offset(id), &value.to_le_bytes())
    }

    /// Set the motion control mode (`RegisterId::ControlMode`).
    pub fn set_control_mode(&mut self, mode: u8) -> Result<(), TransportError<T::Error>> {
        self.write_u8(RegisterId::ControlMode, mode)
    }

    /// Read the motion control mode (`RegisterId::ControlMode`).
    pub fn control_mode(&mut self) -> Result<u8, TransportError<T::Error>> {
        self.read_u8(RegisterId::ControlMode)
    }

    /// Enable or disable the motor (`RegisterId::Enable`).
    pub fn set_enable(&mut self, enable: bool) -> Result<(), TransportError<T::Error>> {
        self.write_u8(RegisterId::Enable, u8::from(enable))
    }

    /// Command the target setpoint (`RegisterId::Target`).
    pub fn set_target(&mut self, target: f32) -> Result<(), TransportError<T::Error>> {
        self.write_f32(RegisterId::Target, target)
    }

    /// Set both soft position travel limits (`MinPositionLimit`, `MaxPositionLimit`) in radians.
    pub fn set_position_limits(
        &mut self,
        min_rad: f32,
        max_rad: f32,
    ) -> Result<(), TransportError<T::Error>> {
        self.write_f32(RegisterId::MinPositionLimit, min_rad)?;
        self.write_f32(RegisterId::MaxPositionLimit, max_rad)
    }

    /// Read the minimum soft position limit in radians (`RegisterId::MinPositionLimit`).
    pub fn min_position_limit(&mut self) -> Result<f32, TransportError<T::Error>> {
        self.read_f32(RegisterId::MinPositionLimit)
    }

    /// Read the maximum soft position limit in radians (`RegisterId::MaxPositionLimit`).
    pub fn max_position_limit(&mut self) -> Result<f32, TransportError<T::Error>> {
        self.read_f32(RegisterId::MaxPositionLimit)
    }

    /// Set the kinematic stall timeout in milliseconds (`RegisterId::StallTimeoutMs`).
    pub fn set_stall_timeout_ms(&mut self, timeout_ms: u32) -> Result<(), TransportError<T::Error>> {
        self.write_u32(RegisterId::StallTimeoutMs, timeout_ms)
    }

    /// Read the kinematic stall timeout in milliseconds (`RegisterId::StallTimeoutMs`).
    pub fn stall_timeout_ms(&mut self) -> Result<u32, TransportError<T::Error>> {
        self.read_u32(RegisterId::StallTimeoutMs)
    }

    /// Read the latched 16-bit hardware error bitmask (`RegisterId::HardwareErrorStatus`).
    pub fn hardware_error_status(&mut self) -> Result<u16, TransportError<T::Error>> {
        self.read_u16(RegisterId::HardwareErrorStatus)
    }

    /// Read the measured DC bus supply voltage in volts (`RegisterId::PresentBusVoltage`).
    pub fn present_bus_voltage(&mut self) -> Result<f32, TransportError<T::Error>> {
        self.read_f32(RegisterId::PresentBusVoltage)
    }

    /// Read the measured stage/motor temperature in degrees Celsius (`RegisterId::PresentTemperature`).
    pub fn present_temperature(&mut self) -> Result<f32, TransportError<T::Error>> {
        self.read_f32(RegisterId::PresentTemperature)
    }

    /// Trigger a calibration command (`RegisterId::CalibCommand`).
    pub fn set_calib_command(&mut self, cmd: u8) -> Result<(), TransportError<T::Error>> {
        self.write_u8(RegisterId::CalibCommand, cmd)
    }

    /// Select the active motor index in a multi-motor node (`REG_MOTOR_SELECT`).
    pub fn select_motor(&mut self, motor_index: u8) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, REG_MOTOR_SELECT, &[motor_index])
    }

    /// Trigger Flash persistence (`REG_SAVE_CONFIG` = `CMD_SAVE_CONFIG`).
    pub fn save_config(&mut self) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, REG_SAVE_CONFIG, &[CMD_SAVE_CONFIG])
    }

    /// Write the 1-DOF/2-DOF coupling bitmask (`REG_COUPLING_MASK`, `0xE3`).
    ///
    /// Unsupported bits and the conflicting `0x04` combination are clamped on
    /// the host side before transmission.
    pub fn set_coupling_mask(&mut self, mask: u8) -> Result<(), TransportError<T::Error>> {
        self.transport
            .write(self.node, REG_COUPLING_MASK_OFFSET, &[clamp_coupling_mask(mask)])
    }

    /// Read the current coupling bitmask (`REG_COUPLING_MASK`, `0xE3`).
    pub fn coupling_mask(&mut self) -> Result<u8, TransportError<T::Error>> {
        let mut buf = [0u8; 1];
        self.transport
            .read(self.node, REG_COUPLING_MASK_OFFSET, &mut buf)?;
        Ok(buf[0])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::transport::I2cTransport;
    use embedded_hal_mock::eh1::i2c::{Mock as I2cMock, Transaction as I2cTx};

    const NODE: u8 = 0x30;

    #[test]
    fn aligned_offsets_are_4_byte_aligned_and_bijective() {
        let mut prev_end = 0u16;
        for id in RegisterId::ALL {
            let off = reg_offset(id);
            assert_eq!(off % 4, 0, "Register {id:?} offset {off:#x} is not 4-byte aligned");
            assert!(off >= prev_end, "Register {id:?} overlaps previous slot");
            assert_eq!(RegisterId::from_aligned_offset(off), Some(id));
            prev_end = off + id.expected_size() as u16;
        }
        assert_eq!(REG_MOTOR_SELECT, reg_offset(RegisterId::MotorSelect));
        assert_eq!(REG_CALIB_CMD, reg_offset(RegisterId::CalibCommand));
        assert_eq!(REG_SAVE_CONFIG, RegisterId::ALIGNED_SPAN);
        assert_eq!(REG_COUPLING_MASK_OFFSET, RegisterId::ALIGNED_SPAN + 4);
    }

    #[test]
    fn simplefoc_client_uses_aligned_offsets_for_safety_and_telemetry() {
        let min_off = reg_offset(RegisterId::MinPositionLimit).to_be_bytes();
        let max_off = reg_offset(RegisterId::MaxPositionLimit).to_be_bytes();
        let stall_off = reg_offset(RegisterId::StallTimeoutMs).to_be_bytes();
        let mode_off = reg_offset(RegisterId::ControlMode).to_be_bytes();
        let calib_off = reg_offset(RegisterId::CalibCommand).to_be_bytes();
        let err_off = reg_offset(RegisterId::HardwareErrorStatus).to_be_bytes();
        let busv_off = reg_offset(RegisterId::PresentBusVoltage).to_be_bytes();
        let temp_off = reg_offset(RegisterId::PresentTemperature).to_be_bytes();
        let save_off = REG_SAVE_CONFIG.to_be_bytes();

        let min_bytes = (-1.25f32).to_le_bytes();
        let max_bytes = 1.75f32.to_le_bytes();
        let stall_bytes = 250u32.to_le_bytes();
        let busv_bytes = 11.8f32.to_le_bytes();
        let temp_bytes = 42.5f32.to_le_bytes();

        let expectations = [
            I2cTx::write(NODE, std::vec![min_off[0], min_off[1], min_bytes[0], min_bytes[1], min_bytes[2], min_bytes[3]]),
            I2cTx::write(NODE, std::vec![max_off[0], max_off[1], max_bytes[0], max_bytes[1], max_bytes[2], max_bytes[3]]),
            I2cTx::write(NODE, std::vec![stall_off[0], stall_off[1], stall_bytes[0], stall_bytes[1], stall_bytes[2], stall_bytes[3]]),
            I2cTx::write(NODE, std::vec![mode_off[0], mode_off[1], 0x02]),
            I2cTx::write(NODE, std::vec![calib_off[0], calib_off[1], 0x01]),
            I2cTx::write_read(NODE, std::vec![err_off[0], err_off[1]], std::vec![0x04, 0x08]),
            I2cTx::write_read(NODE, std::vec![busv_off[0], busv_off[1]], busv_bytes.to_vec()),
            I2cTx::write_read(NODE, std::vec![temp_off[0], temp_off[1]], temp_bytes.to_vec()),
            I2cTx::write(NODE, std::vec![save_off[0], save_off[1], CMD_SAVE_CONFIG]),
        ];

        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = SimpleFocClient::new(NODE, I2cTransport::<_, 18>::new(&mut bus));
            client.set_position_limits(-1.25, 1.75).unwrap();
            client.set_stall_timeout_ms(250).unwrap();
            client.set_control_mode(2).unwrap();
            client.set_calib_command(1).unwrap();
            assert_eq!(client.hardware_error_status().unwrap(), 0x0804);
            assert_eq!(client.present_bus_voltage().unwrap(), 11.8);
            assert_eq!(client.present_temperature().unwrap(), 42.5);
            client.save_config().unwrap();
        }
        bus.done();
    }

    #[test]
    fn simplefoc_client_coupling_mask_roundtrip() {
        let off = REG_COUPLING_MASK_OFFSET.to_be_bytes();
        let expectations = [
            I2cTx::write(NODE, std::vec![off[0], off[1], 0x03]),
            I2cTx::write(NODE, std::vec![off[0], off[1], 0x01]),
            I2cTx::write(NODE, std::vec![off[0], off[1], 0x08]),
            I2cTx::write_read(NODE, std::vec![off[0], off[1]], std::vec![0x08]),
        ];
        let mut bus = I2cMock::new(&expectations);
        {
            let mut client = SimpleFocClient::new(NODE, I2cTransport::<_, 18>::new(&mut bus));
            client.set_coupling_mask(0x03).unwrap();
            // 0x05 conflicts (bit 2 with bit 0) and is clamped to 0x01.
            client.set_coupling_mask(0x05).unwrap();
            client.set_coupling_mask(0x08).unwrap();
            assert_eq!(client.coupling_mask().unwrap(), 0x08);
        }
        bus.done();
    }
}
