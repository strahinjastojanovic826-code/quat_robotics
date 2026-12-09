use quat_robotics::actuator::{EngineStatus, FailSafeSupervisor, HardRtEngine, MultiActuatorBank, PidConfig};
use quat_robotics::logic::{Quat, QuatPack4};
use quat_robotics::precision::{Fixed32, GearRatio};
use quat_robotics::stepper::{QuatStepperBank, RampConfig};

fn main() {
    println!("=== 4. FailSafeSupervisor, HardRtEngine & Raw Telemetry Example ===");

    let mut supervisor = FailSafeSupervisor::new(Fixed32::from_int(3));
    let scenarios = [
        (Fixed32::from_int(10), Fixed32::from_int(10)),
        (Fixed32::from_int(10), Fixed32::from_int(8)),
        (Fixed32::from_int(10), Fixed32::from_int(5)),
        (Fixed32::from_int(10), Fixed32::from_int(10)),
    ];

    for (idx, &(cmd_pos, meas_pos)) in scenarios.iter().enumerate() {
        let level = supervisor.evaluate_feedback(cmd_pos, meas_pos);
        println!(
            "  Supervisor check #{}: cmd={}, meas={}, level={:?}, latched={}, warnings={}",
            idx,
            cmd_pos.0,
            meas_pos.0,
            level,
            supervisor.latched,
            supervisor.warning_count
        );
    }

    supervisor.clear_latch();
    println!(
        "Supervisor cleared: level={:?}, latched={}",
        supervisor.level_quat, supervisor.latched
    );

    let gear = GearRatio::new(1600, Fixed32::from_int(1));
    let ramp = RampConfig::new(Fixed32::ONE >> 1, Fixed32::ONE >> 2, -50_000, 50_000);
    let steppers = QuatStepperBank::new(gear, ramp);
    let pid_cfg = PidConfig::new(
        Fixed32::from_ratio(1, 2),
        Fixed32::from_ratio(1, 16),
        Fixed32::from_ratio(1, 8),
        Fixed32::from_int(100),
        Fixed32::from_int(10),
    );
    let actuators = MultiActuatorBank::new(Fixed32::from_ratio(1, 50), 2, pid_cfg, true);
    let mut engine = HardRtEngine::<32>::new(100_000, 3, steppers, actuators);

    let pack = QuatPack4::new(Quat::One, Quat::Two, Quat::Zero, Quat::One);
    engine.submit_pack(pack).expect("submit_pack ok");

    for t in 0..5u64 {
        let elapsed_ns = if t == 3 { 140_000 } else { 38_000 };
        let status = engine.tick(elapsed_ns);
        let telem = engine.telemetry(status);
        println!(
            "  Engine tick #{}: elapsed={}ns -> status={:?}, total_ticks={}, avg={}ns, max={}ns, overruns={}, streak={}",
            t,
            elapsed_ns,
            telem.status,
            telem.total_ticks,
            telem.avg_exec_ns,
            telem.max_exec_ns,
            telem.overrun_count,
            telem.overrun_streak
        );
    }

    let mut raw_telemetry = engine.telemetry(EngineStatus::Nominal);
    // SAFETY: `raw_telemetry` is a valid, aligned mutable local variable on the stack,
    // and no other reference or pointer aliases `raw_telemetry` while `write_telemetry_raw` executes.
    unsafe {
        engine.write_telemetry_raw(EngineStatus::Nominal, &mut raw_telemetry as *mut _);
    }
    println!(
        "Raw telemetry snapshot copied: total_ticks={}, last_exec_ns={}, fail_safe_active={}",
        raw_telemetry.total_ticks, raw_telemetry.last_exec_ns, raw_telemetry.fail_safe_active
    );
}