#![no_std]

pub mod actuator;
pub mod logic;
pub mod precision;
pub mod stepper;

pub use actuator::{
    ActuatorCmd, ClosedLoopActuator, EngineStatus, HardRtEngine, MultiActuatorBank, PidConfig,
    PidState,
};
pub use logic::{LogicError, Quat, QuatPack4, QuatStream, QuatWord32, SpscQuatRing};
pub use precision::{Fixed32, GearRatio, RtBudget};
pub use stepper::{LimitFlags, QuatStepperBank, RampConfig, StepCmd, StepperAxis, StepperError};

#[cfg(test)]
mod tests {
    extern crate std;

    use super::*;
    use std::println;
    use std::time::Instant;
    use crate::actuator::{EngineTelemetry, FailSafeSupervisor};
    use crate::logic::FramedQuatPack4;
    use crate::precision::{JitterWindow,RoundingMode};
    use crate::stepper::{BacklashCompensator, HomingController, TrapezoidProfile};

    struct BenchResult {
        total_ns: u128,
        avg_ns: u128,
        max_ns: u128,
        iters: u128,
    }

    impl BenchResult {
        fn print(&self, test_name: &str) {
            println!(
                "[BENCH] {:<42} | iters={:<7} | total={:>9} ns | avg={:>5} ns | max={:>6} ns",
                test_name, self.iters, self.total_ns, self.avg_ns, self.max_ns
            );
        }
    }

    fn run_bench<F>(iters: usize, mut op: F) -> BenchResult
    where
        F: FnMut(usize),
    {
        let mut total_ns: u128 = 0;
        let mut max_ns: u128 = 0;
        let count = iters.max(1);

        for i in 0..count {
            let start = Instant::now();
            op(i);
            let elapsed = start.elapsed().as_nanos();
            total_ns += elapsed;
            if elapsed > max_ns {
                max_ns = elapsed;
            }
        }

        let avg_ns = total_ns / (count as u128);
        BenchResult {
            total_ns,
            avg_ns,
            max_ns,
            iters: count as u128,
        }
    }

    // 1. Easiest: basic 2-bit quaternary state encoding & modular algebra.
    #[test]
    fn test_01_quat_basic_algebra() {
        let iters = 50_000;
        let bench = run_bench(iters, |i| {
            let q = Quat::from_bits((i & 0b11) as u8);
            let inv = q.invert();
            assert_eq!(inv.invert(), q);
            assert_eq!(q.inc().dec(), q);
        });
        bench.print("test_01_quat_basic_algebra");
    }

    // 2. Easy: packing 4 quats into 1 byte (75% size reduction vs 4 bytes).
    #[test]
    fn test_02_quat_pack4_75_percent_savings() {
        let iters = 50_000;
        let bench = run_bench(iters, |_| {
            let pack = QuatPack4::new(Quat::Zero, Quat::One, Quat::Two, Quat::Three);
            assert_eq!(core::mem::size_of::<QuatPack4>(), 1);
            assert_eq!(pack.get(0), Quat::Zero);
            assert_eq!(pack.get(1), Quat::One);
            assert_eq!(pack.get(2), Quat::Two);
            assert_eq!(pack.get(3), Quat::Three);
        });
        bench.print("test_02_quat_pack4_75_percent_savings");
    }

    // 3. Easy: Fixed32 basic arithmetic and saturation.
    #[test]
    fn test_03_fixed32_basic_math() {
        let iters = 50_000;
        let bench = run_bench(iters, |i| {
            let a = Fixed32::from_int((i % 1000) as i32);
            let b = Fixed32::from_int(250);
            let sum = a.saturating_add(b);
            let diff = sum.saturating_sub(b);
            assert_eq!(diff.to_int_trunc(), a.to_int_trunc());
        });
        bench.print("test_03_fixed32_basic_math");
    }

    // 4. Easy-Medium: vector operations on QuatPack4 lanes.
    #[test]
    fn test_04_quat_pack4_vector_ops() {
        let iters = 40_000;
        let bench = run_bench(iters, |_| {
            let base = QuatPack4::new(Quat::Zero, Quat::One, Quat::Two, Quat::Three);
            let inc = base.inc_all();
            let dec = inc.dec_all();
            assert_eq!(dec, base);
            assert_eq!(base.invert_all().invert_all(), base);
        });
        bench.print("test_04_quat_pack4_vector_ops");
    }

    // 5. Medium: QuatWord32 holding 16 quaternary symbols in 4 bytes.
    #[test]
    fn test_05_quat_word32_16_lanes() {
        let iters = 40_000;
        let bench = run_bench(iters, |i| {
            let lane = (i & 0x0F) as u8;
            let val = Quat::from_bits((i & 0b11) as u8);
            let w = QuatWord32(0).set_quat(lane, val);
            assert_eq!(core::mem::size_of::<QuatWord32>(), 4);
            assert_eq!(w.get_quat(lane), val);
        });
        bench.print("test_05_quat_word32_16_lanes");
    }

    // 6. Medium: stream packing/unpacking with 75% byte savings.
    #[test]
    fn test_06_quat_stream_pack_unpack() {
        let input = [
            Quat::Zero, Quat::One, Quat::Two, Quat::Three,
            Quat::One, Quat::Two, Quat::Three, Quat::Zero,
            Quat::Two, Quat::Three, Quat::Zero, Quat::One,
            Quat::Three, Quat::Zero, Quat::One, Quat::Two,
        ];
        let mut packed = [0u8; 4];
        let mut unpacked = [Quat::Zero; 16];

        let iters = 30_000;
        let bench = run_bench(iters, |_| {
            let bytes_written = QuatStream::pack_slice(&input, &mut packed).unwrap();
            assert_eq!(bytes_written, 4); // 16 quats -> 4 bytes (75% smaller than 16 bytes)
            let quats_read = QuatStream::unpack_slice(&packed, &mut unpacked).unwrap();
            assert_eq!(quats_read, 16);
            assert_eq!(unpacked, input);
        });
        bench.print("test_06_quat_stream_pack_unpack");
    }

    // 7. Medium: GearRatio forward and reverse conversion in Q32.32.
    #[test]
    fn test_07_gear_ratio_bidirectional() {
        let gear = GearRatio::new(200, Fixed32::from_int(1));
        let iters = 30_000;
        let bench = run_bench(iters, |i| {
            let pulses = ((i % 4000) as i64) - 2000;
            let out_pos = gear.pulses_to_output(pulses);
            let back_pulses = gear.output_to_pulses(out_pos);
            assert!((back_pulses - pulses).abs() <= 1);
        });
        bench.print("test_07_gear_ratio_bidirectional");
    }

    // 8. Medium-Hard: single StepperAxis ramping and step accumulation.
    #[test]
    fn test_08_stepper_axis_ramping() {
        let gear = GearRatio::new(1600, Fixed32::from_int(1));
        let ramp = RampConfig::new(Fixed32::ONE >> 1, Fixed32::ONE >> 4, -100_000, 100_000);
        let mut axis = StepperAxis::new(gear, ramp);

        let iters = 25_000;
        let bench = run_bench(iters, |_| {
            axis.step_tick(StepCmd::StepCw).unwrap();
            assert!(!axis.braking);
        });
        assert!(axis.position_steps > 0);
        bench.print("test_08_stepper_axis_ramping");
    }

    // 9. Hard: ClosedLoopActuator PID position tracking.
    #[test]
    fn test_09_closed_loop_actuator_pid() {
        let pid_cfg = PidConfig::new(
            Fixed32::from_ratio(1, 2),
            Fixed32::from_ratio(1, 16),
            Fixed32::from_ratio(1, 8),
            Fixed32::from_int(100),
            Fixed32::from_int(10),
        );
        let mut act = ClosedLoopActuator::new(
            Fixed32::from_ratio(1, 100),
            2,
            pid_cfg,
            true,
        );

        let iters = 25_000;
        let bench = run_bench(iters, |i| {
            let cmd = if i % 2 == 0 { Quat::One } else { Quat::Zero };
            act.step_tick(cmd);
        });
        bench.print("test_09_closed_loop_actuator_pid");
    }

    // 10. Hard: Lock-free SpscQuatRing producer/consumer throughput.
    #[test]
    fn test_10_spsc_quat_ring_throughput() {
        let ring: SpscQuatRing<64> = SpscQuatRing::new();
        let pack = QuatPack4::new(Quat::One, Quat::Two, Quat::Zero, Quat::Three);

        let iters = 25_000;
        let bench = run_bench(iters, |_| {
            ring.push(pack).unwrap();
            let popped = ring.pop().unwrap();
            assert_eq!(popped, pack);
        });
        bench.print("test_10_spsc_quat_ring_throughput");
    }

    // 11. Stress: HardRtEngine sub-millisecond timing budget & fail-safe latch.
    #[test]
    fn test_11_hard_rt_engine_overrun_failsafe() {
        let gear = GearRatio::new(800, Fixed32::from_int(1));
        let ramp = RampConfig::new(Fixed32::ONE, Fixed32::ONE >> 2, -50_000, 50_000);
        let steppers = QuatStepperBank::new(gear, ramp);
        let pid_cfg = PidConfig::new(
            Fixed32::from_ratio(1, 2),
            Fixed32::from_ratio(1, 32),
            Fixed32::from_ratio(1, 8),
            Fixed32::from_int(500),
            Fixed32::from_int(20),
        );
        let actuators = MultiActuatorBank::new(Fixed32::from_ratio(1, 50), 2, pid_cfg, true);

        // 250_000 ns = 0.25 ms hard-real-time period; latch fail-safe after 3 overruns.
        let mut engine: HardRtEngine<32> = HardRtEngine::new(250_000, 3, steppers, actuators);

        let iters = 20_000;
        let bench = run_bench(iters, |i| {
            let _ = engine.submit_pack(QuatPack4::new(
                Quat::One,
                Quat::One,
                Quat::Two,
                Quat::Zero,
            ));
            let elapsed_ns = if i == 10_000 || i == 10_001 || i == 10_002 {
                400_000 // > 250_000 ns overrun
            } else {
                45_000 // well under 0.25 ms
            };
            let status = engine.tick(elapsed_ns);
            if i >= 10_002 {
                assert_eq!(status, EngineStatus::FailSafeLatched);
                assert!(engine.fail_safe_active);
            }
        });
        bench.print("test_11_hard_rt_engine_overrun_failsafe");
    }

    // 12. Stress: High-frequency 4-axis stepper + 4-actuator sub-ms storm.
    #[test]
    fn test_12_full_4x4_motion_stress_storm() {
        let gear = GearRatio::new(1600, Fixed32::from_int(1));
        let ramp = RampConfig::new(Fixed32::ONE >> 1, Fixed32::ONE >> 3, -200_000, 200_000);
        let steppers = QuatStepperBank::new(gear, ramp);
        let pid_cfg = PidConfig::new(
            Fixed32::from_ratio(3, 4),
            Fixed32::from_ratio(1, 16),
            Fixed32::from_ratio(1, 4),
            Fixed32::from_int(1000),
            Fixed32::from_int(50),
        );
        let actuators = MultiActuatorBank::new(Fixed32::from_ratio(1, 20), 2, pid_cfg, true);

        // 100_000 ns = 0.10 ms (10 kHz) hard-real-time loop budget.
        let mut engine: HardRtEngine<128> = HardRtEngine::new(100_000, 5, steppers, actuators);

        let iters = 50_000;
        let bench = run_bench(iters, |i| {
            let q0 = Quat::from_bits((i & 0b11) as u8);
            let q1 = Quat::from_bits(((i >> 2) & 0b11) as u8);
            let q2 = Quat::from_bits(((i >> 4) & 0b11) as u8);
            let q3 = Quat::from_bits(((i >> 6) & 0b11) as u8);
            let pack = QuatPack4::new(q0, q1, q2, q3);

            let _ = engine.submit_pack(pack);
            let status = engine.tick(30_000);
            assert!(
                status == EngineStatus::Nominal || status == EngineStatus::MotionFault,
                "unexpected status: {:?}",
                status
            );
        });
        assert_eq!(engine.budget.overrun_count, 0);
        bench.print("test_12_full_4x4_motion_stress_storm");
    }

    // 13. Medium: Quaternary modular algebra, lane ops, and QuatWord32 checks.
    #[test]
    fn test_13_quat_mod4_and_lane_ops() {
        let iters = 40_000;
        let bench = run_bench(iters, |i| {
            let a = Quat::from_bits((i & 0b11) as u8);
            let b = Quat::from_bits(((i >> 2) & 0b11) as u8);
            let sum = a.add_mod4(b);
            assert_eq!(sum.sub_mod4(b), a);
            assert_eq!(a.add_mod4(a.neg_mod4()), Quat::Zero);

            let pack = QuatPack4::new(a, b, sum, Quat::Three);
            let swapped = pack.swap_lanes(0, 2).unwrap();
            assert_eq!(swapped.get(0), sum);
            assert_eq!(swapped.get(2), a);

            let rot = pack.rotl_lanes(1);
            assert_eq!(rot.get(0), b);

            let word = QuatWord32::from_packs(pack, swapped, rot, QuatPack4::splat(Quat::One));
            assert_eq!(word.try_get_quat(0).unwrap(), a);
            assert!(word.try_get_quat(16).is_err());
        });
        bench.print("test_13_quat_mod4_and_lane_ops");
    }

    // 14. Medium: FramedQuatPack4 checksum encoding and corruption detection.
    #[test]
    fn test_14_framed_quat_pack4_integrity() {
        let iters = 40_000;
        let bench = run_bench(iters, |i| {
            let seq = Quat::from_bits((i & 0b11) as u8);
            let payload = QuatPack4::new(
                Quat::from_bits((i & 0b11) as u8),
                Quat::One,
                Quat::Two,
                Quat::Three,
            );
            let frame = FramedQuatPack4::encode(payload, seq);
            assert_eq!(frame.seq(), seq);
            assert_eq!(frame.decode_verified().unwrap(), payload);

            // Flip 1 bit inside the packed payload to force checksum mismatch.
            let corrupted = FramedQuatPack4(frame.0 ^ 0x0001);
            assert_eq!(
                corrupted.decode_verified(),
                Err(LogicError::ParityMismatch)
            );
        });
        bench.print("test_14_framed_quat_pack4_integrity");
    }

    // 15. Medium: SpscQuatRing cache-aligned telemetry counters and overflow/underflow.
    #[test]
    fn test_15_spsc_ring_telemetry_and_bounds() {
        let iters = 25_000;
        let bench = run_bench(iters, |i| {
            let ring = SpscQuatRing::<4>::new();
            assert_eq!(ring.capacity(), 3);
            assert_eq!(ring.pop(), Err(LogicError::BufferEmpty));

            let p0 = QuatPack4::splat(Quat::from_bits((i & 0b11) as u8));
            let p1 = QuatPack4::splat(Quat::One);
            let p2 = QuatPack4::splat(Quat::Two);
            let p3 = QuatPack4::splat(Quat::Three);

            assert!(ring.push(p0).is_ok());
            assert!(ring.push(p1).is_ok());
            assert!(ring.push(p2).is_ok());
            assert_eq!(ring.push(p3), Err(LogicError::BufferFull));

            assert_eq!(ring.pop().unwrap(), p0);
            assert_eq!(ring.pop().unwrap(), p1);
            assert_eq!(ring.pop().unwrap(), p2);
            assert_eq!(ring.pop(), Err(LogicError::BufferEmpty));

            let (drops, empties, high_water) = ring.telemetry();
            assert_eq!(drops, 1);
            assert_eq!(empties, 2);
            assert_eq!(high_water, 3);
        });
        bench.print("test_15_spsc_ring_telemetry_and_bounds");
    }

    // 16. Medium-Hard: Fixed32 rounding modes, deadband/rate_limit, GearRatio, and JitterWindow.
    #[test]
    fn test_16_precision_rounding_and_jitter_window() {
        let iters = 30_000;
        let bench = run_bench(iters, |i| {
            let half = Fixed32::from_ratio(1, 2);
            let one = Fixed32::from_int(1);
            let rounded = half.mul_q32_rounded(one, RoundingMode::RoundNearest);
            assert_eq!(rounded, half);

            let band = Fixed32::from_ratio(1, 10);
            let tiny = Fixed32::from_ratio(1, 20);
            assert_eq!(tiny.deadband(band), Fixed32::ZERO);

            let step_max = Fixed32::from_ratio(1, 4);
            let limited = Fixed32::from_int(5).rate_limit(Fixed32::ZERO, step_max);
            assert_eq!(limited, step_max);

            let gear = GearRatio::new(100, Fixed32::from_int(1));
            let out = gear.try_pulses_to_output(50, RoundingMode::RoundNearest).unwrap();
            assert_eq!(out, half);
            assert_eq!(
                gear.try_output_to_pulses(out, RoundingMode::RoundNearest).unwrap(),
                50
            );

            let mut win = JitterWindow::<8>::new();
            win.push((100 + (i % 20)).try_into().unwrap());
            win.push(200);
            assert!(win.window_jitter_ns() >= (100 - (i % 20)).try_into().unwrap());
            assert!(win.avg_ns() > 0);
        });
        bench.print("test_16_precision_rounding_and_jitter_window");
    }

    // 17. Hard: TrapezoidProfile, HomingController, and BacklashCompensator.
    #[test]
    fn test_17_motion_profile_homing_and_backlash() {
        let iters = 20_000;
        let bench = run_bench(iters, |_i| {
            let mut profile = TrapezoidProfile::new(20, Fixed32::ONE, Fixed32::ONE >> 2, Fixed32::ONE >> 2);
            let mut pos = 0i64;
            let mut ticks = 0u32;
            while profile.active && ticks < 2_000 {
                let cmd = profile.next_cmd(pos);
                match cmd {
                    StepCmd::StepCw => pos += 1,
                    StepCmd::StepCcw => pos -= 1,
                    StepCmd::Hold | StepCmd::Brake => {}
                }
                ticks += 1;
            }
            assert!(!profile.active);
            assert_eq!(pos, 20);

            let mut homed_pos = 15i64;
            let mut home = HomingController::new(StepCmd::StepCcw, 0, 500);
            let mut h_ticks = 0u32;
            while home.state_quat != Quat::Zero && h_ticks < 600 {
                let triggered = homed_pos <= 0;
                let cmd = home.tick(triggered, &mut homed_pos).unwrap();
                if cmd == StepCmd::StepCcw {
                    homed_pos -= 1;
                }
                h_ticks += 1;
            }
            assert_eq!(home.state_quat, Quat::Zero);
            assert_eq!(homed_pos, 0);

            let mut backlash = BacklashCompensator::new(2);
            assert_eq!(backlash.apply(StepCmd::StepCw), StepCmd::StepCw);
            assert_eq!(backlash.apply(StepCmd::StepCcw), StepCmd::Hold);
            assert_eq!(backlash.apply(StepCmd::StepCcw), StepCmd::Hold);
            assert_eq!(backlash.apply(StepCmd::StepCcw), StepCmd::StepCcw);
        });
        bench.print("test_17_motion_profile_homing_and_backlash");
    }

    // 18. Stress: FailSafeSupervisor feedback check and unsafe raw telemetry write.
    #[test]
    fn test_18_failsafe_supervisor_and_raw_telemetry() {
        let iters = 25_000;
        let bench = run_bench(iters, |i| {
            let mut sup = FailSafeSupervisor::new(Fixed32::from_int(2));
            let lvl_ok = sup.evaluate_feedback(Fixed32::from_int(10), Fixed32::from_int(9));
            assert_eq!(lvl_ok, Quat::Zero);

            let lvl_latch = sup.evaluate_feedback(Fixed32::from_int(10), Fixed32::from_int(5));
            assert_eq!(lvl_latch, Quat::Three);
            assert!(sup.latched);
            sup.clear_latch();
            assert!(!sup.latched);

            let gear = GearRatio::new(800, Fixed32::from_int(1));
            let ramp = RampConfig::new(Fixed32::ONE, Fixed32::ONE >> 2, -10_000, 10_000);
            let steppers = QuatStepperBank::new(gear, ramp);
            let pid_cfg = PidConfig::new(
                Fixed32::from_ratio(1, 2),
                Fixed32::from_ratio(1, 16),
                Fixed32::from_ratio(1, 8),
                Fixed32::from_int(100),
                Fixed32::from_int(10),
            );
            let actuators = MultiActuatorBank::new(Fixed32::from_ratio(1, 50), 2, pid_cfg, true);
            let mut engine = HardRtEngine::<16>::new(100_000, 4, steppers, actuators);
            let _ = engine.tick((20_000 + (i % 500)).try_into().unwrap());

            let mut raw_snap = EngineTelemetry {
                status: EngineStatus::Nominal,
                active_pack: QuatPack4(0),
                fail_safe_active: false,
                total_ticks: 0,
                last_exec_ns: 0,
                min_exec_ns: 0,
                max_exec_ns: 0,
                avg_exec_ns: 0,
                overrun_count: 0,
                overrun_streak: 0,
                max_overrun_streak: 0,
            };

            // SAFETY: `raw_snap` is a valid, properly aligned local `EngineTelemetry` on the
            // stack, and no other reference or pointer aliases `raw_snap` during `write_telemetry_raw`.
            unsafe {
                engine.write_telemetry_raw(EngineStatus::Nominal, &mut raw_snap as *mut EngineTelemetry);
            }
            assert_eq!(raw_snap.total_ticks, engine.budget.total_ticks);
        });
        bench.print("test_18_failsafe_supervisor_and_raw_telemetry");
    }
}