use crate::logic::{Quat, QuatPack4};
use crate::precision::{Fixed32, GearRatio};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepCmd {
    Hold,
    StepCw,
    StepCcw,
    Brake,
}

impl StepCmd {
    #[inline(always)]
    pub const fn from_quat(q: Quat) -> Self {
        match q {
            Quat::Zero => Self::Hold,
            Quat::One => Self::StepCw,
            Quat::Two => Self::StepCcw,
            Quat::Three => Self::Brake,
        }
    }

    #[inline(always)]
    pub const fn to_quat(self) -> Quat {
        match self {
            Self::Hold => Quat::Zero,
            Self::StepCw => Quat::One,
            Self::StepCcw => Quat::Two,
            Self::Brake => Quat::Three,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct LimitFlags {
    pub min_limit: bool,
    pub max_limit: bool,
    pub fault: bool,
}

impl LimitFlags {
    pub const fn clear() -> Self {
        Self {
            min_limit: false,
            max_limit: false,
            fault: false,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepperError {
    InvalidChannel,
    AxisFaulted,
    LimitReached,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RampConfig {
    pub max_speed_q32: i64,
    pub accel_step_q32: i64,
    pub min_step_pos: i64,
    pub max_step_pos: i64,
}

impl RampConfig {
    pub const fn new(
        max_speed_q32: i64,
        accel_step_q32: i64,
        min_step_pos: i64,
        max_step_pos: i64,
    ) -> Self {
        Self {
            max_speed_q32,
            accel_step_q32,
            min_step_pos,
            max_step_pos,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct StepperAxis {
    pub position_steps: i64,
    pub phase_q32: i64,
    pub velocity_q32: i64,
    pub output_pos: Fixed32,
    pub gear: GearRatio,
    pub ramp: RampConfig,
    pub braking: bool,
    pub limits: LimitFlags,
}

impl StepperAxis {
    pub const fn new(gear: GearRatio, ramp: RampConfig) -> Self {
        Self {
            position_steps: 0,
            phase_q32: 0,
            velocity_q32: 0,
            output_pos: Fixed32::ZERO,
            gear,
            ramp,
            braking: false,
            limits: LimitFlags::clear(),
        }
    }

    #[inline(always)]
    pub fn latch_fault(&mut self) {
        self.limits.fault = true;
        self.velocity_q32 = 0;
        self.braking = true;
    }

    #[inline(always)]
    pub fn clear_fault(&mut self) {
        self.limits = LimitFlags::clear();
        self.braking = false;
    }

    #[inline(always)]
    fn slew_toward(&mut self, target_vel: i64) {
        let accel = self.ramp.accel_step_q32.max(0);
        if self.velocity_q32 < target_vel {
            self.velocity_q32 = self
                .velocity_q32
                .saturating_add(accel)
                .min(target_vel);
        } else if self.velocity_q32 > target_vel {
            self.velocity_q32 = self
                .velocity_q32
                .saturating_sub(accel)
                .max(target_vel);
        }
    }

    #[inline(always)]
    pub fn step_tick(&mut self, cmd: StepCmd) -> Result<(), StepperError> {
        if self.limits.fault {
            self.velocity_q32 = 0;
            self.braking = true;
            return Err(StepperError::AxisFaulted);
        }

        let max_v = self.ramp.max_speed_q32.max(0);
        match cmd {
            StepCmd::Hold => {
                self.braking = false;
                self.slew_toward(0);
            }
            StepCmd::StepCw => {
                self.braking = false;
                if self.position_steps >= self.ramp.max_step_pos {
                    self.limits.max_limit = true;
                    self.velocity_q32 = 0;
                    return Err(StepperError::LimitReached);
                }
                self.limits.max_limit = false;
                self.slew_toward(max_v);
            }
            StepCmd::StepCcw => {
                self.braking = false;
                if self.position_steps <= self.ramp.min_step_pos {
                    self.limits.min_limit = true;
                    self.velocity_q32 = 0;
                    return Err(StepperError::LimitReached);
                }
                self.limits.min_limit = false;
                self.slew_toward(-max_v);
            }
            StepCmd::Brake => {
                self.velocity_q32 = 0;
                self.phase_q32 = 0;
                self.braking = true;
            }
        }

        self.phase_q32 = self.phase_q32.saturating_add(self.velocity_q32);
        while self.phase_q32 >= Fixed32::ONE {
            self.phase_q32 -= Fixed32::ONE;
            if self.position_steps < self.ramp.max_step_pos {
                self.position_steps += 1;
            } else {
                self.limits.max_limit = true;
                self.velocity_q32 = 0;
                break;
            }
        }
        while self.phase_q32 <= -Fixed32::ONE {
            self.phase_q32 += Fixed32::ONE;
            if self.position_steps > self.ramp.min_step_pos {
                self.position_steps -= 1;
            } else {
                self.limits.min_limit = true;
                self.velocity_q32 = 0;
                break;
            }
        }

        self.output_pos = self.gear.pulses_to_output(self.position_steps);
        Ok(())
    }
}

/// 4-channel quaternary stepper bank driven by a single packed byte (`QuatPack4`).
pub struct QuatStepperBank {
    pub axes: [StepperAxis; 4],
    pub last_pack: QuatPack4,
    pub last_errors: [Option<StepperError>; 4],
}

impl QuatStepperBank {
    pub const fn new(gear: GearRatio, ramp: RampConfig) -> Self {
        let axis = StepperAxis::new(gear, ramp);
        Self {
            axes: [axis; 4],
            last_pack: QuatPack4(0),
            last_errors: [None; 4],
        }
    }

    #[inline(always)]
    pub fn emergency_brake_all(&mut self) {
        self.last_pack = QuatPack4::splat(Quat::Three);
        let mut i = 0;
        while i < 4 {
            self.axes[i].latch_fault();
            i += 1;
        }
    }

    #[inline(always)]
    pub fn tick_packed(&mut self, pack: QuatPack4) -> bool {
        self.last_pack = pack;
        let mut all_ok = true;
        let mut i = 0u8;
        while i < 4 {
            let cmd = StepCmd::from_quat(pack.get(i));
            match self.axes[i as usize].step_tick(cmd) {
                Ok(()) => self.last_errors[i as usize] = None,
                Err(e) => {
                    self.last_errors[i as usize] = Some(e);
                    all_ok = false;
                }
            }
            i += 1;
        }
        all_ok
    }
}


/// Motion profile execution phase encoded as a 2-bit quaternary symbol (`Quat`):
/// - `Quat::Zero`  -> Idle / target reached
/// - `Quat::One`   -> Accelerating or cruising toward target
/// - `Quat::Two`   -> Decelerating into target
/// - `Quat::Three` -> Aborted / faulted
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TrapezoidProfile {
    pub target_steps: i64,
    pub cruise_speed_q32: i64,
    pub accel_step_q32: i64,
    pub decel_step_q32: i64,
    pub current_vel_q32: i64,
    pub phase_quat: Quat,
    pub active: bool,
}

impl TrapezoidProfile {
    pub const fn new(
        target_steps: i64,
        cruise_speed_q32: i64,
        accel_step_q32: i64,
        decel_step_q32: i64,
    ) -> Self {
        Self {
            target_steps,
            cruise_speed_q32: if cruise_speed_q32 < 0 {
                -cruise_speed_q32
            } else {
                cruise_speed_q32
            },
            accel_step_q32: if accel_step_q32 < 0 {
                -accel_step_q32
            } else {
                accel_step_q32
            },
            decel_step_q32: if decel_step_q32 < 0 {
                -decel_step_q32
            } else {
                decel_step_q32
            },
            current_vel_q32: 0,
            phase_quat: Quat::Zero,
            active: true,
        }
    }

    /// Computes next velocity command (`q32` per tick) and step command (`StepCmd`)
    /// given `current_steps`.
    pub fn next_cmd(&mut self, current_steps: i64) -> StepCmd {
        if !self.active {
            self.current_vel_q32 = 0;
            self.phase_quat = Quat::Zero;
            return StepCmd::Hold;
        }

        let remaining = self.target_steps.saturating_sub(current_steps);
        if remaining == 0 && self.current_vel_q32 == 0 {
            self.active = false;
            self.phase_quat = Quat::Zero;
            return StepCmd::Hold;
        }

        let dir: i64 = if remaining > 0 {
            1
        } else if remaining < 0 {
            -1
        } else {
            0
        };

        let abs_rem = remaining.unsigned_abs() as i128;
        let step_q32 = self.decel_step_q32.max(1) as i128;
        let abs_vel_q32 = self.current_vel_q32.unsigned_abs() as i128;

        // Stopping distance in steps under constant deceleration `decel_step_q32` per tick.
        // `vel` is Q32.32, so `vel^2 / (2 * decel * 2^32)` approximates remaining steps needed.
        let stopping_steps = (abs_vel_q32 * abs_vel_q32)
            .checked_div((2 * step_q32) << 32)
            .unwrap_or(i128::MAX);

        if dir == 0 || abs_rem <= stopping_steps {
            self.phase_quat = Quat::Two;
            let decel = self.decel_step_q32;
            if self.current_vel_q32 > 0 {
                self.current_vel_q32 = self.current_vel_q32.saturating_sub(decel).max(0);
            } else if self.current_vel_q32 < 0 {
                self.current_vel_q32 = self.current_vel_q32.saturating_add(decel).min(0);
            }
        } else {
            let desired_vel = dir.saturating_mul(self.cruise_speed_q32);
            let accel = self.accel_step_q32.max(1);
            if self.current_vel_q32 < desired_vel {
                self.current_vel_q32 = self
                    .current_vel_q32
                    .saturating_add(accel)
                    .min(desired_vel);
                self.phase_quat = Quat::One;
            } else if self.current_vel_q32 > desired_vel {
                self.current_vel_q32 = self
                    .current_vel_q32
                    .saturating_sub(accel)
                    .max(desired_vel);
                self.phase_quat = Quat::One;
            } else {
                self.phase_quat = Quat::One;
            }
        }

        if self.current_vel_q32 > 0 {
            StepCmd::StepCw
        } else if self.current_vel_q32 < 0 {
            StepCmd::StepCcw
        } else {
            StepCmd::Hold
        }
    }
}

/// Homing routine state machine encoded as a quaternary symbol (`Quat`):
/// - `Quat::Zero`  -> Idle / homed
/// - `Quat::One`   -> Seeking reference/limit switch
/// - `Quat::Two`   -> Backing off to zero reference
/// - `Quat::Three` -> Timeout or fault
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HomingController {
    pub state_quat: Quat,
    pub seek_cmd: StepCmd,
    pub backoff_steps: i64,
    pub ticks_elapsed: u64,
    pub max_ticks: u64,
}

impl HomingController {
    pub const fn new(seek_cmd: StepCmd, backoff_steps: i64, max_ticks: u64) -> Self {
        Self {
            state_quat: Quat::One,
            seek_cmd,
            backoff_steps,
            ticks_elapsed: 0,
            max_ticks,
        }
    }

    pub fn tick(
        &mut self,
        home_sensor_triggered: bool,
        current_steps: &mut i64,
    ) -> Result<StepCmd, StepperError> {
        if self.state_quat == Quat::Three {
            return Err(StepperError::AxisFaulted);
        }
        if self.state_quat == Quat::Zero {
            return Ok(StepCmd::Hold);
        }

        self.ticks_elapsed = self.ticks_elapsed.saturating_add(1);
        if self.max_ticks > 0 && self.ticks_elapsed > self.max_ticks {
            self.state_quat = Quat::Three;
            return Err(StepperError::AxisFaulted);
        }

        match self.state_quat {
            Quat::One => {
                if home_sensor_triggered {
                    *current_steps = 0;
                    self.state_quat = Quat::Two;
                    Ok(StepCmd::Hold)
                } else {
                    Ok(self.seek_cmd)
                }
            }
            Quat::Two => {
                if self.backoff_steps == 0 || *current_steps == self.backoff_steps {
                    *current_steps = 0;
                    self.state_quat = Quat::Zero;
                    Ok(StepCmd::Hold)
                } else if *current_steps < self.backoff_steps {
                    Ok(StepCmd::StepCw)
                } else {
                    Ok(StepCmd::StepCcw)
                }
            }
            _ => Ok(StepCmd::Hold),
        }
    }
}

/// Compensates mechanical backlash (`backlash_steps >= 0`) when direction reverses.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct BacklashCompensator {
    pub backlash_steps: i64,
    pub last_dir: i8, // -1 = CCW, 0 = none, +1 = CW
    pub pending_comp_steps: i64,
}

impl BacklashCompensator {
    pub const fn new(backlash_steps: i64) -> Self {
        Self {
            backlash_steps: if backlash_steps < 0 {
                0
            } else {
                backlash_steps
            },
            last_dir: 0,
            pending_comp_steps: 0,
        }
    }

    /// Injects extra compensation steps on direction reversal before advancing
    /// effective mechanical output steps.
    pub fn apply(&mut self, cmd: StepCmd) -> StepCmd {
        let dir: i8 = match cmd {
            StepCmd::StepCw => 1,
            StepCmd::StepCcw => -1,
            StepCmd::Hold | StepCmd::Brake => return cmd,
        };

        if self.last_dir != 0 && self.last_dir != dir && self.backlash_steps > 0 {
            self.pending_comp_steps = self.backlash_steps;
        }
        self.last_dir = dir;

        if self.pending_comp_steps > 0 {
            self.pending_comp_steps -= 1;
            // Consume backlash slack without moving the output load yet.
            return StepCmd::Hold;
        }

        cmd
    }
}

/// Compact diagnostic snapshot for a 4-axis stepper bank.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct StepperBankTelemetry {
    pub last_pack: QuatPack4,
    pub positions: [i64; 4],
    pub velocities_q32: [i64; 4],
    pub faults: [bool; 4],
}

impl QuatStepperBank {
    pub fn telemetry(&self) -> StepperBankTelemetry {
        StepperBankTelemetry {
            last_pack: self.last_pack,
            positions: [
                self.axes[0].position_steps,
                self.axes[1].position_steps,
                self.axes[2].position_steps,
                self.axes[3].position_steps,
            ],
            velocities_q32: [
                self.axes[0].velocity_q32,
                self.axes[1].velocity_q32,
                self.axes[2].velocity_q32,
                self.axes[3].velocity_q32,
            ],
            faults: [
                self.axes[0].limits.fault,
                self.axes[1].limits.fault,
                self.axes[2].limits.fault,
                self.axes[3].limits.fault,
            ],
        }
    }

    /// Packs current per-axis motion state (`Hold`, `StepCw`, `StepCcw`, `Brake`)
    /// into a `QuatPack4` frame.
    pub fn encode_state_pack(&self) -> QuatPack4 {
        let mut pack = QuatPack4(0);
        let mut i = 0u8;
        while i < 4 {
            let ax = &self.axes[i as usize];
            let cmd = if ax.limits.fault || ax.braking {
                StepCmd::Brake
            } else if ax.velocity_q32 > 0 {
                StepCmd::StepCw
            } else if ax.velocity_q32 < 0 {
                StepCmd::StepCcw
            } else {
                StepCmd::Hold
            };
            pack = pack.set(i, cmd.to_quat());
            i += 1;
        }
        pack
    }
}