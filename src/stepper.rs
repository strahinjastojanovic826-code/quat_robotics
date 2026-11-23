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