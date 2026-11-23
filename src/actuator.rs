use crate::logic::{LogicError, Quat, QuatPack4, SpscQuatRing};
use crate::precision::{Fixed32, RtBudget};
use crate::stepper::{QuatStepperBank, StepperError};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActuatorCmd {
    Idle,
    Forward,
    Reverse,
    HoldBrake,
}

impl ActuatorCmd {
    #[inline(always)]
    pub const fn from_quat(q: Quat) -> Self {
        match q {
            Quat::Zero => Self::Idle,
            Quat::One => Self::Forward,
            Quat::Two => Self::Reverse,
            Quat::Three => Self::HoldBrake,
        }
    }
}

/// Fixed-point PID controller parameters (Q32.32) with integral clamp.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PidConfig {
    pub kp: Fixed32,
    pub ki: Fixed32,
    pub kd: Fixed32,
    pub integral_limit: Fixed32,
    pub output_limit: Fixed32,
}

impl PidConfig {
    pub const fn new(
        kp: Fixed32,
        ki: Fixed32,
        kd: Fixed32,
        integral_limit: Fixed32,
        output_limit: Fixed32,
    ) -> Self {
        Self {
            kp,
            ki,
            kd,
            integral_limit,
            output_limit,
        }
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct PidState {
    pub integral: Fixed32,
    pub prev_error: Fixed32,
}

impl PidState {
    pub const fn new() -> Self {
        Self {
            integral: Fixed32::ZERO,
            prev_error: Fixed32::ZERO,
        }
    }

    #[inline(always)]
    pub fn reset(&mut self) {
        self.integral = Fixed32::ZERO;
        self.prev_error = Fixed32::ZERO;
    }

    #[inline(always)]
    pub fn compute(&mut self, cfg: PidConfig, setpoint: Fixed32, measurement: Fixed32) -> Fixed32 {
        let error = setpoint.saturating_sub(measurement);

        let neg_int_lim = Fixed32(cfg.integral_limit.0.saturating_neg());
        self.integral = self
            .integral
            .saturating_add(error)
            .clamp(neg_int_lim, cfg.integral_limit);

        let deriv = error.saturating_sub(self.prev_error);
        self.prev_error = error;

        let p_term = cfg.kp.saturating_mul_q32(error);
        let i_term = cfg.ki.saturating_mul_q32(self.integral);
        let d_term = cfg.kd.saturating_mul_q32(deriv);

        let sum = p_term
            .saturating_add(i_term)
            .saturating_add(d_term);

        let neg_out_lim = Fixed32(cfg.output_limit.0.saturating_neg());
        sum.clamp(neg_out_lim, cfg.output_limit)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ClosedLoopActuator {
    pub cmd: ActuatorCmd,
    pub target_pos: Fixed32,
    pub position: Fixed32,
    pub velocity: Fixed32,
    pub step_delta: Fixed32,
    pub damping_shift: u8,
    pub pid_cfg: PidConfig,
    pub pid_state: PidState,
    pub closed_loop_enabled: bool,
}

impl ClosedLoopActuator {
    pub const fn new(
        step_delta: Fixed32,
        damping_shift: u8,
        pid_cfg: PidConfig,
        closed_loop_enabled: bool,
    ) -> Self {
        Self {
            cmd: ActuatorCmd::Idle,
            target_pos: Fixed32::ZERO,
            position: Fixed32::ZERO,
            velocity: Fixed32::ZERO,
            step_delta,
            damping_shift,
            pid_cfg,
            pid_state: PidState::new(),
            closed_loop_enabled,
        }
    }

    #[inline(always)]
    pub fn step_tick(&mut self, q: Quat) {
        self.cmd = ActuatorCmd::from_quat(q);
        match self.cmd {
            ActuatorCmd::Idle => {
                let shift = self.damping_shift.min(15);
                self.velocity = Fixed32(self.velocity.0 / (1i64 << shift));
            }
            ActuatorCmd::Forward => {
                self.target_pos = self.target_pos.saturating_add(self.step_delta);
            }
            ActuatorCmd::Reverse => {
                self.target_pos = self.target_pos.saturating_sub(self.step_delta);
            }
            ActuatorCmd::HoldBrake => {
                self.target_pos = self.position;
                self.velocity = Fixed32::ZERO;
                self.pid_state.reset();
            }
        }

        if self.closed_loop_enabled && self.cmd != ActuatorCmd::HoldBrake {
            self.velocity = self.pid_state.compute(self.pid_cfg, self.target_pos, self.position);
        } else if self.cmd == ActuatorCmd::Forward {
            self.velocity = self.step_delta;
        } else if self.cmd == ActuatorCmd::Reverse {
            self.velocity = Fixed32(self.step_delta.0.saturating_neg());
        }

        self.position = self.position.saturating_add(self.velocity);
    }
}

pub struct MultiActuatorBank {
    pub actuators: [ClosedLoopActuator; 4],
    pub last_pack: QuatPack4,
}

impl MultiActuatorBank {
    pub const fn new(
        step_delta: Fixed32,
        damping_shift: u8,
        pid_cfg: PidConfig,
        closed_loop_enabled: bool,
    ) -> Self {
        let act = ClosedLoopActuator::new(step_delta, damping_shift, pid_cfg, closed_loop_enabled);
        Self {
            actuators: [act; 4],
            last_pack: QuatPack4(0),
        }
    }

    #[inline(always)]
    pub fn brake_all(&mut self) {
        self.last_pack = QuatPack4::splat(Quat::Three);
        let mut i = 0u8;
        while i < 4 {
            self.actuators[i as usize].step_tick(Quat::Three);
            i += 1;
        }
    }

    #[inline(always)]
    pub fn tick_packed(&mut self, pack: QuatPack4) {
        self.last_pack = pack;
        let mut i = 0u8;
        while i < 4 {
            self.actuators[i as usize].step_tick(pack.get(i));
            i += 1;
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EngineStatus {
    Nominal,
    QueueStarved,
    MotionFault,
    DeadlineOverrun,
    FailSafeLatched,
}

/// Sub-millisecond lock-free hard-real-time engine with automatic fail-safe braking.
pub struct HardRtEngine<const RING_CAP: usize> {
    pub budget: RtBudget,
    pub ring: SpscQuatRing<RING_CAP>,
    pub steppers: QuatStepperBank,
    pub actuators: MultiActuatorBank,
    pub active_pack: QuatPack4,
    pub max_overrun_streak: u32,
    pub fail_safe_active: bool,
}

impl<const RING_CAP: usize> HardRtEngine<RING_CAP> {
    pub const fn new(
        period_ns: u64,
        max_overrun_streak: u32,
        steppers: QuatStepperBank,
        actuators: MultiActuatorBank,
    ) -> Self {
        Self {
            budget: RtBudget::new(period_ns),
            ring: SpscQuatRing::new(),
            steppers,
            actuators,
            active_pack: QuatPack4(0),
            max_overrun_streak,
            fail_safe_active: false,
        }
    }

    #[inline(always)]
    pub fn submit_pack(&self, pack: QuatPack4) -> Result<(), LogicError> {
        self.ring.push(pack)
    }

    pub fn reset_fail_safe(&mut self) {
        self.fail_safe_active = false;
        self.budget.overrun_streak = 0;
        let mut i = 0;
        while i < 4 {
            self.steppers.axes[i].clear_fault();
            i += 1;
        }
    }

    /// Runs one deterministic sub-ms control tick using external monotonic `elapsed_ns`.
    #[inline(always)]
    pub fn tick(&mut self, elapsed_ns: u64) -> EngineStatus {
        if self.fail_safe_active {
            self.steppers.emergency_brake_all();
            self.actuators.brake_all();
            let _ = self.budget.record_tick(elapsed_ns);
            return EngineStatus::FailSafeLatched;
        }

        let mut starved = false;
        match self.ring.pop() {
            Ok(pack) => self.active_pack = pack,
            Err(LogicError::BufferEmpty) => starved = true,
            Err(_) => {}
        }

        let steppers_ok = self.steppers.tick_packed(self.active_pack);
        self.actuators.tick_packed(self.active_pack);
        let on_time = self.budget.record_tick(elapsed_ns);

        if self.max_overrun_streak > 0 && self.budget.overrun_streak >= self.max_overrun_streak {
            self.fail_safe_active = true;
            self.steppers.emergency_brake_all();
            self.actuators.brake_all();
            return EngineStatus::FailSafeLatched;
        }

        if !on_time {
            EngineStatus::DeadlineOverrun
        } else if !steppers_ok {
            EngineStatus::MotionFault
        } else if starved {
            EngineStatus::QueueStarved
        } else {
            EngineStatus::Nominal
        }
    }

    #[inline(always)]
    pub fn last_stepper_error(&self, lane: usize) -> Option<StepperError> {
        self.steppers.last_errors.get(lane).copied().flatten()
    }
}