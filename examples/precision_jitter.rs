use quat_robotics::precision::{Fixed32, GearRatio, JitterWindow, RoundingMode};

fn main() {
    println!("=== 2. Fixed32 Precision, GearRatio & JitterWindow Example ===");

    let a = Fixed32::from_ratio(3, 4);
    let b = Fixed32::from_ratio(1, 3);
    let prod_nearest = a.mul_q32_rounded(b, RoundingMode::RoundNearest);
    let prod_trunc = a.mul_q32_rounded(b, RoundingMode::Trunc);
    println!(
        "mul_q32_rounded: a.raw={}, b.raw={}, nearest.raw={}, trunc.raw={}",
        a.0, b.0, prod_nearest.0, prod_trunc.0
    );

    let band = Fixed32::from_ratio(1, 20);
    let raw_samples = [
        Fixed32::from_ratio(1, 100),
        Fixed32::from_ratio(1, 2),
        Fixed32::from_int(4),
    ];
    let max_step = Fixed32::from_ratio(1, 4);
    let mut prev = Fixed32::ZERO;

    for (idx, &sample) in raw_samples.iter().enumerate() {
        let filtered = sample.deadband(band);
        let limited = filtered.rate_limit(prev, max_step);
        println!(
            "  Sample #{}: raw.raw={} -> deadband.raw={} -> rate_limited.raw={} (prev.raw={})",
            idx, sample.0, filtered.0, limited.0, prev.0
        );
        prev = limited;
    }

    let gear = GearRatio::new(200, Fixed32::from_int(1));
    let test_pulses = [0i64, 50, 100, -75, 200];
    for &p in &test_pulses {
        let out = gear
            .try_pulses_to_output(p, RoundingMode::RoundNearest)
            .expect("pulses_to_output ok");
        let back = gear
            .try_output_to_pulses(out, RoundingMode::RoundNearest)
            .expect("output_to_pulses ok");
        println!(
            "  GearRatio: pulses={} -> output.raw={} -> back_pulses={} (diff={})",
            p,
            out.0,
            back,
            back - p
        );
    }

    let mut jitter = JitterWindow::<8>::new();
    let exec_times_ns = [42_000u64, 48_500, 51_200, 64_000, 44_100, 46_800, 79_500, 45_000];
    for (i, &t_ns) in exec_times_ns.iter().enumerate() {
        jitter.push(t_ns);
        println!(
            "  Jitter tick #{}: sample={}ns, avg={}ns, window_jitter={}ns",
            i,
            t_ns,
            jitter.avg_ns(),
            jitter.window_jitter_ns()
        );
    }
}