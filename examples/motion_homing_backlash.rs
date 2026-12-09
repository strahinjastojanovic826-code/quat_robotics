use quat_robotics::logic::Quat;
use quat_robotics::precision::Fixed32;
use quat_robotics::stepper::{BacklashCompensator, HomingController, StepCmd, TrapezoidProfile};

fn main() {
    println!("=== 3. TrapezoidProfile, HomingController & Backlash Example ===");

    let mut profile = TrapezoidProfile::new(
        16,
        Fixed32::ONE,
        Fixed32::ONE >> 2,
        Fixed32::ONE >> 2,
    );
    let mut pos = 0i64;
    let mut tick = 0u32;

    println!("-- Trapezoid Profile to target=16 --");
    while profile.active && tick < 200 {
        let cmd = profile.next_cmd(pos);
        match cmd {
            StepCmd::StepCw => pos += 1,
            StepCmd::StepCcw => pos -= 1,
            StepCmd::Hold | StepCmd::Brake => {}
        }
        if tick % 2 == 0 || !profile.active {
            println!(
                "  tick={:2} cmd={:?} phase={:?} vel_q32={} pos={}",
                tick, cmd, profile.phase_quat, profile.current_vel_q32, pos
            );
        }
        tick += 1;
    }
    println!(
        "Profile finished: active={}, final_pos={}, total_ticks={}",
        profile.active, pos, tick
    );

    println!("-- Homing Sequence from pos=8 --");
    let mut home_pos = 8i64;
    let mut homing = HomingController::new(StepCmd::StepCcw, 0, 100);
    let mut h_tick = 0u32;
    while homing.state_quat != Quat::Zero && h_tick < 120 {
        let home_switch = home_pos <= 0;
        let cmd = homing
            .tick(home_switch, &mut home_pos)
            .expect("homing should not fault");
        if cmd == StepCmd::StepCcw {
            home_pos -= 1;
        }
        println!(
            "  h_tick={:2} switch={} cmd={:?} state={:?} pos={}",
            h_tick, home_switch, cmd, homing.state_quat, home_pos
        );
        h_tick += 1;
    }
    println!(
        "Homing complete: state={:?}, pos={}, ticks_elapsed={}",
        homing.state_quat, home_pos, homing.ticks_elapsed
    );

    println!("-- Backlash Compensation (3 slack steps on reversal) --");
    let mut backlash = BacklashCompensator::new(3);
    let seq = [
        StepCmd::StepCw,
        StepCmd::StepCw,
        StepCmd::StepCcw,
        StepCmd::StepCcw,
        StepCmd::StepCcw,
        StepCmd::StepCcw,
    ];
    let mut load_pos = 0i64;
    for (i, &req_cmd) in seq.iter().enumerate() {
        let effective = backlash.apply(req_cmd);
        match effective {
            StepCmd::StepCw => load_pos += 1,
            StepCmd::StepCcw => load_pos -= 1,
            StepCmd::Hold | StepCmd::Brake => {}
        }
        println!(
            "  step #{}: req={:?} -> effective={:?}, pending_slack={}, load_pos={}",
            i, req_cmd, effective, backlash.pending_comp_steps, load_pos
        );
    }
}