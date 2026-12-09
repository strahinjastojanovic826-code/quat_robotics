
/// Signed Q32.32 fixed-point type for high-precision deterministic motion math.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub struct Fixed32(pub i64);

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RoundingMode {
    Trunc,
    Floor,
    RoundNearest,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PrecisionError {
    DivisionByZero,
    Overflow,
}

const fn div_i128_rounded(num: i128, den: i128, mode: RoundingMode) -> i128 {
    match mode {
        RoundingMode::Trunc => num / den,
        RoundingMode::Floor => {
            let q = num / den;
            let r = num % den;
            if r != 0 && ((r < 0 && den > 0) || (r > 0 && den < 0)) {
                q - 1
            } else {
                q
            }
        }
        RoundingMode::RoundNearest => {
            let q = num / den;
            let r = num % den;
            if (r.unsigned_abs() << 1) >= den.unsigned_abs() {
                if num >= 0 {
                    q + 1
                } else {
                    q - 1
                }
            } else {
                q
            }
        }
    }
}

impl Fixed32 {
    pub const FRAC_BITS: u8 = 32;
    pub const ONE: i64 = 1i64 << Self::FRAC_BITS;
    pub const ZERO: Self = Self(0);

    #[inline(always)]
    pub const fn from_int(v: i32) -> Self {
        Self((v as i64) << Self::FRAC_BITS)
    }

    #[inline(always)]
    pub const fn to_int_trunc(self) -> i32 {
        (self.0 >> Self::FRAC_BITS) as i32
    }

    #[inline(always)]
    pub const fn from_ratio(num: i64, den: i64) -> Self {
        if den == 0 {
            return Self::ZERO;
        }
        let scaled = (num as i128) << Self::FRAC_BITS;
        Self::clamp_i128(scaled / (den as i128))
    }

    pub const fn deadband(self, band: Self) -> Self {
        let b = band.abs_sat().0;
        if self.0 > -b && self.0 < b {
            Self::ZERO
        } else {
            self
        }
    }

    #[inline(always)]
    const fn clamp_i128(val: i128) -> Self {
        if val > i64::MAX as i128 {
            Self(i64::MAX)
        } else if val < i64::MIN as i128 {
            Self(i64::MIN)
        } else {
            Self(val as i64)
        }
    }

    #[inline(always)]
    pub const fn clamp(self, min: Self, max: Self) -> Self {
        if self.0 < min.0 {
            min
        } else if self.0 > max.0 {
            max
        } else {
            self
        }
    }

    #[inline(always)]
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    #[inline(always)]
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    #[inline(always)]
    pub const fn saturating_mul_q32(self, rhs: Self) -> Self {
        let prod = (self.0 as i128) * (rhs.0 as i128);
        Self::clamp_i128(prod >> Self::FRAC_BITS)
    }

    #[inline(always)]
    pub const fn saturating_div_q32(self, rhs: Self) -> Self {
        if rhs.0 == 0 {
            return Self::ZERO;
        }
        let num = (self.0 as i128) << Self::FRAC_BITS;
        Self::clamp_i128(num / (rhs.0 as i128))
    }

    /// Linear interpolation: `a + t * (b - a)` where `t` is Q32.32 (typically `[0, 1.0]`).
    #[inline(always)]
    pub const fn lerp(self, target: Self, t_q32: Self) -> Self {
        let delta = Self(target.0.saturating_sub(self.0));
        self.saturating_add(delta.saturating_mul_q32(t_q32))
    }
    
    /// Saturating absolute value (`i64::MIN` saturates to `i64::MAX`).
    #[inline(always)]
    pub const fn abs_sat(self) -> Self {
        if self.0 == i64::MIN {
            Self(i64::MAX)
        } else if self.0 < 0 {
            Self(-self.0)
        } else {
            self
        }
    }

    pub const fn rate_limit(self, prev: Self, max_step: Self) -> Self {
        let step = max_step.abs_sat();
        let diff = self.0.saturating_sub(prev.0);
        if diff > step.0 {
            Self(prev.0.saturating_add(step.0))
        } else if diff < -step.0 {
            Self(prev.0.saturating_sub(step.0))
        } else {
            self
        }
    }

    pub const fn mul_q32_rounded(self, rhs: Self, mode: RoundingMode) -> Self {
        let prod = (self.0 as i128) * (rhs.0 as i128);
        let shift = Self::FRAC_BITS as u32;
        let scaled = match mode {
            RoundingMode::Trunc => prod >> shift,
            _ => div_i128_rounded(prod, 1i128 << shift, mode),
        };
        Self::clamp_i128(scaled)
    }

}

/// Bidirectional mechanical gear ratio between motor/step pulses and output units (Q32.32).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct GearRatio {
    pub input_pulses: i64,
    pub output_units_q32: Fixed32,
}

impl GearRatio {
    #[inline(always)]
    pub const fn new(input_pulses: i64, output_units_q32: Fixed32) -> Self {
        Self {
            input_pulses,
            output_units_q32,
        }
    }

    #[inline(always)]
    pub const fn pulses_to_output(self, pulses: i64) -> Fixed32 {
        if self.input_pulses == 0 {
            return Fixed32::ZERO;
        }
        let total = (self.output_units_q32.0 as i128) * (pulses as i128);
        Fixed32::clamp_i128(total / (self.input_pulses as i128))
    }

    #[inline(always)]
    pub const fn output_to_pulses(self, output: Fixed32) -> i64 {
        if self.output_units_q32.0 == 0 {
            return 0;
        }
        let num = (output.0 as i128) * (self.input_pulses as i128);
        let pulses = num / (self.output_units_q32.0 as i128);
        if pulses > i64::MAX as i128 {
            i64::MAX
        } else if pulses < i64::MIN as i128 {
            i64::MIN
        } else {
            pulses as i64
        }
    }

    pub const fn try_pulses_to_output(
        self,
        pulses: i64,
        mode: RoundingMode,
    ) -> Result<Fixed32, PrecisionError> {
        if self.input_pulses == 0 {
            return Err(PrecisionError::DivisionByZero);
        }
        let num = (self.output_units_q32.0 as i128) * (pulses as i128);
        let out = div_i128_rounded(num, self.input_pulses as i128, mode);
        if out > (i64::MAX as i128) || out < (i64::MIN as i128) {
            return Err(PrecisionError::Overflow);
        }
        Ok(Fixed32(out as i64))
    }

    pub const fn try_output_to_pulses(
        self,
        output: Fixed32,
        mode: RoundingMode,
    ) -> Result<i64, PrecisionError> {
        if self.output_units_q32.0 == 0 {
            return Err(PrecisionError::DivisionByZero);
        }
        let num = (output.0 as i128) * (self.input_pulses as i128);
        let pulses = div_i128_rounded(num, self.output_units_q32.0 as i128, mode);
        if pulses > (i64::MAX as i128) || pulses < (i64::MIN as i128) {
            return Err(PrecisionError::Overflow);
        }
        Ok(pulses as i64)
    }

}

/// Hard-real-time sub-millisecond timing and jitter tracker in nanoseconds.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RtBudget {
    pub period_ns: u64,
    pub last_exec_ns: u64,
    pub min_exec_ns: u64,
    pub max_exec_ns: u64,
    pub avg_exec_ns: u64,
    pub total_ticks: u64,
    pub overrun_count: u32,
    pub overrun_streak: u32,
    pub max_overrun_streak: u32,
}

impl RtBudget {
    pub const fn new(period_ns: u64) -> Self {
        Self {
            period_ns,
            last_exec_ns: 0,
            min_exec_ns: u64::MAX,
            max_exec_ns: 0,
            avg_exec_ns: 0,
            total_ticks: 0,
            overrun_count: 0,
            overrun_streak: 0,
            max_overrun_streak: 0,
        }
    }

    /// Records a single tick duration in nanoseconds. Returns `true` if within deadline.
    #[inline(always)]
    pub fn record_tick(&mut self, elapsed_ns: u64) -> bool {
        self.last_exec_ns = elapsed_ns;
        self.total_ticks = self.total_ticks.saturating_add(1);

        if elapsed_ns < self.min_exec_ns {
            self.min_exec_ns = elapsed_ns;
        }
        if elapsed_ns > self.max_exec_ns {
            self.max_exec_ns = elapsed_ns;
        }

        // Fixed-weight IIR smoothing (alpha = 1/16) for O(1) zero-division/no-float average.
        if self.total_ticks == 1 {
            self.avg_exec_ns = elapsed_ns;
        } else {
            let diff = (elapsed_ns as i128) - (self.avg_exec_ns as i128);
            self.avg_exec_ns = ((self.avg_exec_ns as i128) + (diff >> 4)) as u64;
        }

        if elapsed_ns > self.period_ns {
            self.overrun_count = self.overrun_count.saturating_add(1);
            self.overrun_streak = self.overrun_streak.saturating_add(1);
            if self.overrun_streak > self.max_overrun_streak {
                self.max_overrun_streak = self.overrun_streak;
            }
            false
        } else {
            self.overrun_streak = 0;
            true
        }
    }

    #[inline(always)]
    pub const fn jitter_span_ns(&self) -> u64 {
        if self.min_exec_ns == u64::MAX {
            0
        } else {
            self.max_exec_ns.saturating_sub(self.min_exec_ns)
        }
    }

    #[inline(always)]
    pub const fn headroom_ns(&self) -> i128 {
        (self.period_ns as i128) - (self.last_exec_ns as i128)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct JitterWindow<const W: usize> {
    samples: [u64; W],
    idx: usize,
    count: usize,
    sum_ns: u128,
}

impl<const W: usize> JitterWindow<W> {
    pub const fn new() -> Self {
        Self {
            samples: [0; W],
            idx: 0,
            count: 0,
            sum_ns: 0,
        }
    }

    pub fn push(&mut self, sample_ns: u64) {
        if W == 0 {
            return;
        }
        if self.count == W {
            self.sum_ns = self.sum_ns.saturating_sub(self.samples[self.idx] as u128);
        } else {
            self.count += 1;
        }
        self.samples[self.idx] = sample_ns;
        self.sum_ns = self.sum_ns.saturating_add(sample_ns as u128);
        self.idx = (self.idx + 1) % W;
    }

    pub fn avg_ns(&self) -> u64 {
        if W == 0 || self.count == 0 {
            0
        } else {
            (self.sum_ns / (self.count as u128)) as u64
        }
    }

    pub fn window_jitter_ns(&self) -> u64 {
        if W == 0 || self.count == 0 {
            return 0;
        }
        let mut min_v = u64::MAX;
        let mut max_v = 0u64;
        let mut i = 0usize;
        while i < self.count {
            let v = self.samples[i];
            if v < min_v {
                min_v = v;
            }
            if v > max_v {
                max_v = v;
            }
            i += 1;
        }
        max_v.saturating_sub(min_v)
    }
}

impl<const W: usize> Default for JitterWindow<W> {
    fn default() -> Self {
        Self::new()
    }
}