use proptest::prelude::*;
use quat_robotics::actuator::{FailSafeSupervisor, PidConfig, ClosedLoopActuator};
use quat_robotics::logic::{FramedQuatPack4, LogicError, Quat, QuatPack4, QuatStream, QuatWord32, SpscQuatRing};
use quat_robotics::precision::{Fixed32, GearRatio, JitterWindow, RoundingMode};
use quat_robotics::stepper::{BacklashCompensator, HomingController, RampConfig, StepCmd, StepperAxis, TrapezoidProfile};

fn arb_quat() -> impl Strategy<Value = Quat> {
    (0u8..4).prop_map(Quat::from_bits)
}

fn arb_quat_pack4() -> impl Strategy<Value = QuatPack4> {
    (arb_quat(), arb_quat(), arb_quat(), arb_quat())
        .prop_map(|(a, b, c, d)| QuatPack4::new(a, b, c, d))
}

proptest! {
    #[test]
    fn prop_quat_mod4_group_laws(a in arb_quat(), b in arb_quat()) {
        // Adding `b` and subtracting `b` mod 4 recovers `a`.
        prop_assert_eq!(a.add_mod4(b).sub_mod4(b), a);
        // Adding modular inverse `neg_mod4` yields `Quat::Zero`.
        prop_assert_eq!(a.add_mod4(a.neg_mod4()), Quat::Zero);
        // Double bitwise/quaternary inversion is an involution.
        prop_assert_eq!(a.invert().invert(), a);
    }

    #[test]
    fn prop_quat_pack4_lanes_and_rotation(
        pack in arb_quat_pack4(),
        lane in 0u8..4,
        val in arb_quat(),
        rot_steps in 0u8..16,
    ) {
        let updated = pack.try_set(lane, val).unwrap();
        prop_assert_eq!(updated.try_get(lane).unwrap(), val);
        prop_assert!(pack.try_get(4).is_err());

        // Rotating 4 times by `rot_steps` returns to original pack.
        let r1 = pack.rotl_lanes(rot_steps);
        let r2 = r1.rotl_lanes(rot_steps);
        let r3 = r2.rotl_lanes(rot_steps);
        let r4 = r3.rotl_lanes(rot_steps);
        prop_assert_eq!(r4, pack);
    }

    #[test]
    fn prop_framed_quat_pack4_checksum(payload in arb_quat_pack4(), seq in arb_quat()) {
        let frame = FramedQuatPack4::encode(payload, seq);
        prop_assert_eq!(frame.seq(), seq);
        prop_assert_eq!(frame.decode_verified(), Ok(payload));

        // Corrupting the checksum nibble (bits 8..9) must be detected.
        let bad_csum = FramedQuatPack4(frame.0 ^ (0b11u16 << 8));
        prop_assert_eq!(bad_csum.decode_verified(), Err(LogicError::ParityMismatch));
    }

    #[test]
    fn prop_quat_stream_roundtrip(quats in prop::collection::vec(arb_quat(), 0..256)) {
        let needed = QuatStream::packed_len(quats.len());
        let mut packed = vec![0u8; needed];
        let written_bytes = QuatStream::pack_slice(&quats, &mut packed).unwrap();
        prop_assert_eq!(written_bytes, needed);

        let mut unpacked = vec![Quat::Zero; written_bytes * 4];
        let written_quats = QuatStream::unpack_slice(&packed, &mut unpacked).unwrap();
        prop_assert_eq!(written_quats, written_bytes * 4);
        prop_assert_eq!(&unpacked[..quats.len()], quats.as_slice());
    }

    #[test]
    fn prop_spsc_ring_fifo_order(items in prop::collection::vec(arb_quat_pack4(), 0..64)) {
        let ring = SpscQuatRing::<16>::new();
        let mut pushed = Vec::new();

        for item in items {
            if ring.push(item).is_ok() {
                pushed.push(item);
            }
        }

        let mut popped = Vec::new();
        while let Ok(val) = ring.pop() {
            popped.push(val);
        }

        prop_assert_eq!(popped, pushed);
        prop_assert!(ring.is_empty());
    }

    #[test]
    fn prop_fixed32_deadband_and_rate_limit(
        val_raw in -1_000_000_000i64..1_000_000_000i64,
        prev_raw in -1_000_000_000i64..1_000_000_000i64,
        band_raw in 0i64..100_000_000i64,
        step_raw in 0i64..100_000_000i64,
    ) {
        let x = Fixed32(val_raw);
        let prev = Fixed32(prev_raw);
        let band = Fixed32(band_raw);
        let step = Fixed32(step_raw);

        let db = x.deadband(band);
        if x.0 > -band.0 && x.0 < band.0 {
            prop_assert_eq!(db, Fixed32::ZERO);
        } else {
            prop_assert_eq!(db, x);
        }

        let rl = x.rate_limit(prev, step);
        let delta = rl.0.saturating_sub(prev.0).abs();
        prop_assert!(delta <= step.0);
    }

    #[test]
    fn prop_gear_ratio_roundtrip_within_one_step(pulses in -100_000i64..100_000i64) {
        let gear = GearRatio::new(200, Fixed32::from_int(1));
        let out = gear.try_pulses_to_output(pulses, RoundingMode::RoundNearest).unwrap();
        let back = gear.try_output_to_pulses(out, RoundingMode::RoundNearest).unwrap();
        prop_assert!((back - pulses).abs() <= 1);
    }

    #[test]
    fn prop_jitter_window_bounds(samples in prop::collection::vec(0u64..1_000_000u64, 1..64)) {
        let mut win = JitterWindow::<8>::new();
        for s in samples {
            win.push(s);
        }
        prop_assert!(win.window_jitter_ns() <= 1_000_000u64);
    }

    #[test]
    fn prop_stepper_axis_respects_limits(
        cmds in prop::collection::vec(0u8..4, 1..500),
    ) {
        let gear = GearRatio::new(1600, Fixed32::from_int(1));
        let ramp = RampConfig::new(Fixed32::ONE >> 1, Fixed32::ONE >> 3, -50, 50);
        let mut axis = StepperAxis::new(gear, ramp);

        for c in cmds {
            let cmd = match c {
                0 => StepCmd::Hold,
                1 => StepCmd::StepCw,
                2 => StepCmd::StepCcw,
                _ => StepCmd::Brake,
            };
            let _ = axis.step_tick(cmd);
            prop_assert!(axis.position_steps >= ramp.min_step_pos);
            prop_assert!(axis.position_steps <= ramp.max_step_pos);
        }
    }

    #[test]
    fn prop_failsafe_latches_on_large_error(
        cmd_pos in -1000i32..1000i32,
        err_steps in 0i32..20i32,
    ) {
        let limit = Fixed32::from_int(5);
        let mut sup = FailSafeSupervisor::new(limit);
        let c = Fixed32::from_int(cmd_pos);
        let m = Fixed32::from_int(cmd_pos + err_steps);
        let lvl = sup.evaluate_feedback(c, m);

        if err_steps > 5 {
            prop_assert_eq!(lvl, Quat::Three);
            prop_assert!(sup.latched);
        } else {
            prop_assert!(sup.latched == false);
        }
    }
}