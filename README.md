# quat_robotics

`quat_robotics` is a `no_std`, zero-heap-allocation Rust library designed for sub-millisecond hard-real-time motion control, stepper driver banks, and closed-loop rotary actuators. It uses 2-bit quaternary logic (`00`, `01`, `10`, `11`) to pack states compactly while keeping timing and fixed-point precision cleanly separated from state logic.

## Features

- **75% State Compression**: Packs four 2-bit quaternary states (`Quat`) into a single byte (`QuatPack4`) and sixteen states into a `u32` (`QuatWord32`), reducing state storage and transfer overhead by 75% compared to one byte per state.
- **Separated Logic and Precision**: Isolates quaternary algebra, stream packing (`QuatStream`), and lock-free `SpscQuatRing` queues in `logic` from `Fixed32` (Q32.32) math, `GearRatio` conversions, and nanosecond `RtBudget` timing checks in `precision`.
- **Sub-Millisecond Hard-Real-Time Control**: Runs deterministic control ticks in `stepper` and `actuator` without heap allocations or blocking calls, supporting trapezoidal step ramping, limit/fault latching, fixed-point PID control, and fail-safe braking on deadline overrun streaks.
- **Modular `no_std` Architecture**: Organizes functionality across dedicated modules (`logic`, `precision`, `stepper`, `actuator`) with a clean public re-export surface in `lib.rs`.
- **Quaternary Framing & Cache-Aligned SPSC Ring**: Adds `FramedQuatPack4` checksum/sequence framing, `QuatWord32` checked lane access and checksums, and cache-line-aligned `SpscQuatRing` telemetry (`drop_count`, `empty_count`, `high_water`) without heap allocations.
- **Configurable Fixed-Point Rounding & Motion Shaping**: Supports `RoundingMode` (`Trunc`, `Floor`, `RoundNearest`) on `Fixed32` and `GearRatio` conversions, along with `abs_sat`, `deadband`, `rate_limit`, `TrapezoidProfile`, `HomingController`, and `BacklashCompensator` for deterministic axis control.
- **Feedback Supervision & Diagnostic Telemetry**: Provides `FailSafeSupervisor` for following-error monitoring and fail-safe latching, `JitterWindow` sliding-window timing analysis, and structured telemetry snapshots (`StepperBankTelemetry`, `ActuatorTelemetry`, `EngineTelemetry`) with documented `unsafe` raw memory helpers.

### Lock-Free SPSC Ring Buffer Safety Overview

`quat_robotics/src/logic.rs` implements `SpscQuatRing<const N: usize>`, a lock-free, allocation-free Single-Producer Single-Consumer (SPSC) ring buffer for `QuatPack4` frames with effective capacity `N - 1` (requiring `N >= 2`).

- **Raw Telemetry Pointer Writes**: `HardRtEngine::write_telemetry_raw` writes `EngineTelemetry` snapshots via a raw `*mut` pointer and is marked `unsafe`—callers must guarantee non-null pointer validity, proper alignment, no concurrent aliasing, and full `// SAFETY:` invariants at every call site

- **Synchronization model**: Uses `UnsafeCell<QuatPack4>` slots paired with `AtomicUsize` `head` and `tail` indices and `Acquire`/`Release` ordering (`Relaxed` for the owning thread's own index load) to separate producer writes (`slots[h]`, advancing `head`) from consumer reads (`slots[t]`, advancing `tail`).
- **Safety model**: Sharing `SpscQuatRing<N>` across threads requires a single producer and a single consumer upholding SPSC discipline, valid capacity (`N >= 2`), and non-overlapping slot ownership synchronized by `head` and `tail`. See [`SAFETY.md`](SAFETY.md) for full details.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_robotics` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## 📊 Benchmark

| Test Name | Category / Scope | Iterations | Total Time (ns) | Avg / Iter (ns) | Max / Iter (ns) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| `test_01_quat_basic_algebra` | Quaternary 2-bit encoding & modular algebra | 50,000 | 4,672,400 | 93 | 1,316,900 |
| `test_02_quat_pack4_75_percent_savings` | `QuatPack4` 1-byte packing (75% size reduction) | 50,000 | 3,249,500 | 64 | 53,300 |
| `test_03_fixed32_basic_math` | `Fixed32` (Q32.32) saturating arithmetic | 50,000 | 2,189,300 | 43 | 16,400 |
| `test_04_quat_pack4_vector_ops` | Vector lane operations on `QuatPack4` | 40,000 | 4,275,000 | 106 | 16,600 |
| `test_05_quat_word32_16_lanes` | `QuatWord32` 16 quaternary lanes in 4 bytes | 40,000 | 2,143,500 | 53 | 3,100 |
| `test_06_quat_stream_pack_unpack` | `QuatStream` slice packing & unpacking | 30,000 | 13,092,900 | 436 | 367,200 |
| `test_07_gear_ratio_bidirectional` | `GearRatio` forward & reverse Q32.32 conversion | 30,000 | 2,221,000 | 74 | 20,100 |
| `test_08_stepper_axis_ramping` | `StepperAxis` ramping & step accumulation | 25,000 | 4,103,400 | 164 | 2,051,100 |
| `test_09_closed_loop_actuator_pid` | `ClosedLoopActuator` PID position tracking | 25,000 | 2,127,700 | 85 | 600 |
| `test_10_spsc_quat_ring_throughput` | Lock-free `SpscQuatRing` push/pop throughput | 25,000 | 2,206,700 | 88 | 83,200 |
| `test_11_hard_rt_engine_overrun_failsafe` | `HardRtEngine` sub-ms timing & fail-safe latch | 20,000 | 7,005,400 | 350 | 46,000 |
| `test_12_full_4x4_motion_stress_storm` | High-frequency 4-axis stepper + 4-actuator stress | 50,000 | 20,868,900 | 417 | 84,500 |
| `test_13_quat_mod4_and_lane_ops` | Mod-4 algebra, lane swaps/rotations & `QuatWord32` | 40,000 | 8,029,200 | 200 | 92,500 |
| `test_14_framed_quat_pack4_integrity` | `FramedQuatPack4` checksum & corruption checks | 40,000 | 6,423,000 | 160 | 105,700 |
| `test_15_spsc_ring_telemetry_and_bounds` | `SpscQuatRing` telemetry, full/empty bounds | 25,000 | 8,654,300 | 346 | 60,000 |
| `test_16_precision_rounding_and_jitter_window` | `RoundingMode`, `deadband`, `rate_limit` & `JitterWindow` | 30,000 | 7,852,700 | 261 | 9,700 |
| `test_17_motion_profile_homing_and_backlash` | `TrapezoidProfile`, `HomingController` & backlash | 20,000 | 25,095,000 | 1,254 | 320,100 |
| `test_18_failsafe_supervisor_and_raw_telemetry` | `FailSafeSupervisor` & `unsafe` raw telemetry write | 25,000 | 18,490,100 | 739 | 28,000 |

# With release:

| Test Name | Category / Scope | Iterations | Total Time (ns) | Avg / Iter (ns) | Max / Iter (ns) |
| :--- | :--- | ---: | ---: | ---: | ---: |
| `test_01_quat_basic_algebra` | Quaternary 2-bit encoding & modular algebra | 50,000 | 1,993,500 | 39 | 168,900 |
| `test_02_quat_pack4_75_percent_savings` | `QuatPack4` 1-byte packing (75% size reduction) | 50,000 | 1,758,200 | 35 | 11,200 |
| `test_03_fixed32_basic_math` | `Fixed32` (Q32.32) saturating arithmetic | 50,000 | 1,708,300 | 34 | 41,900 |
| `test_04_quat_pack4_vector_ops` | Vector lane operations on `QuatPack4` | 40,000 | 1,380,500 | 34 | 45,200 |
| `test_05_quat_word32_16_lanes` | `QuatWord32` 16 quaternary lanes in 4 bytes | 40,000 | 1,242,000 | 31 | 6,700 |
| `test_06_quat_stream_pack_unpack` | `QuatStream` slice packing & unpacking | 30,000 | 958,700 | 31 | 22,700 |
| `test_07_gear_ratio_bidirectional` | `GearRatio` forward & reverse Q32.32 conversion | 30,000 | 1,060,800 | 35 | 93,600 |
| `test_08_stepper_axis_ramping` | `StepperAxis` ramping & step accumulation | 25,000 | 803,000 | 32 | 4,100 |
| `test_09_closed_loop_actuator_pid` | `ClosedLoopActuator` PID position tracking | 25,000 | 924,200 | 36 | 6,200 |
| `test_10_spsc_quat_ring_throughput` | Lock-free `SpscQuatRing` push/pop throughput | 25,000 | 1,089,700 | 43 | 297,400 |
| `test_11_hard_rt_engine_overrun_failsafe` | `HardRtEngine` sub-ms timing & fail-safe latch | 20,000 | 2,090,700 | 104 | 36,100 |
| `test_12_full_4x4_motion_stress_storm` | High-frequency 4-axis stepper + 4-actuator stress | 50,000 | 6,651,400 | 133 | 7,400 |
| `test_13_quat_mod4_and_lane_ops` | Mod-4 algebra, lane swaps/rotations & `QuatWord32` | 40,000 | 1,356,400 | 33 | 115,400 |
| `test_14_framed_quat_pack4_integrity` | `FramedQuatPack4` checksum & corruption checks | 40,000 | 1,320,400 | 33 | 38,400 |
| `test_15_spsc_ring_telemetry_and_bounds` | `SpscQuatRing` telemetry, full/empty bounds | 25,000 | 1,082,000 | 43 | 25,100 |
| `test_16_precision_rounding_and_jitter_window` | `RoundingMode`, `deadband`, `rate_limit` & `JitterWindow` | 30,000 | 940,500 | 31 | 5,200 |
| `test_17_motion_profile_homing_and_backlash` | `TrapezoidProfile`, `HomingController` & backlash | 20,000 | 2,424,100 | 121 | 85,700 |
| `test_18_failsafe_supervisor_and_raw_telemetry` | `FailSafeSupervisor` & `unsafe` raw telemetry write | 25,000 | 3,853,500 | 154 | 78,700 |

## Library Structure

```text
quat_robotics/
├── src/
│   ├── lib.rs         # Public re-exports, no_std & zero-heap crate root
│   ├── logic.rs       # Quat, QuatPack4, QuatWord32, QuatStream, FramedQuatPack4 & lock-free SpscQuatRing + telemetry
│   ├── precision.rs   # Fixed32 (Q32.32), RoundingMode, deadband, rate_limit, GearRatio & JitterWindow
│   ├── stepper.rs     # StepperAxis, QuatStepperBank, RampConfig, TrapezoidProfile, HomingController & BacklashCompensator
│   ├── actuator.rs    # MultiActuatorBank, PidConfig, FailSafeSupervisor, HardRtEngine & unsafe raw telemetry write
│   └── ports.rs       # Hardware/transport port traits & abstractions
├── examples/
│   ├── quat_stream_ring.rs        # Packing, framing & SPSC ring flow
│   ├── precision_jitter.rs        # Fixed-point math, gear ratio & jitter window
│   ├── motion_homing_backlash.rs  # Trapezoid profile, homing & backlash compensation
│   └── failsafe_telemetry.rs      # Fail-safe supervisor, RT engine & raw telemetry
├── tests/
│   └── prop.rs        # Property-based tests (proptest)
├── README.md          # Overview, features, usage & examples
├── Safety.md          # unsafe contracts, SPSC & raw pointer invariants
└── RELEASE_NOTES.md   # Release highlights & example run outputs
```

## Runnable Examples & Verification Summary

Run each example from the repository root:

```bash
cargo run --example quat_stream_ring
cargo run --example precision_jitter
cargo run --example motion_homing_backlash
cargo run --example failsafe_telemetry
```

### Summary of Example Runs

* **`quat_stream_ring`**: Packs 8 quaternary states (`Quat`) into 2 bytes (`[E4, 85]`), encodes verified `FramedQuatPack4` frames, and moves them through a capacity-`7` lock-free `SpscQuatRing` (`drops=0`, `high_water=2`).
* **`precision_jitter`**: Demonstrates `RoundingMode` (`RoundNearest` vs. `Trunc`), `deadband`, `rate_limit`, zero-error bidirectional `GearRatio` pulse/output conversions, and `JitterWindow<8>` average/window jitter tracking.
* **`motion_homing_backlash`**: Runs a `TrapezoidProfile` move to target `16` (`21` ticks), completes a `HomingController` sequence to `pos=0` (`10` ticks), and compensates `3` reversal slack steps via `BacklashCompensator`.
* **`failsafe_telemetry`**: Exercises `FailSafeSupervisor` warning/latch escalation and latch clearing, `HardRtEngine` deadline overrun detection (`140000ns` on tick `#3`), and raw `EngineTelemetry` snapshot writes.

## Importing and Using the Library

Import the crate and its types directly from `quat_robotics`:

```rust
use quat_robotics::{
    EngineStatus, Fixed32, GearRatio, HardRtEngine, MultiActuatorBank, PidConfig, Quat, QuatPack4,
    QuatStepperBank, RampConfig,
};

pub fn build_rt_engine() -> HardRtEngine<64> {
    let gear = GearRatio::new(1600, Fixed32::from_int(1));
    let ramp = RampConfig::new(Fixed32::ONE >> 1, Fixed32::ONE >> 3, -100_000, 100_000);
    let steppers = QuatStepperBank::new(gear, ramp);

    let pid_cfg = PidConfig::new(
        Fixed32::from_ratio(1, 2),
        Fixed32::from_ratio(1, 16),
        Fixed32::from_ratio(1, 8),
        Fixed32::from_int(500),
        Fixed32::from_int(20),
    );
    let actuators = MultiActuatorBank::new(Fixed32::from_ratio(1, 50), 2, pid_cfg, true);

    // 250,000 ns (0.25 ms) hard-real-time period; latch fail-safe after 3 overruns.
    HardRtEngine::new(250_000, 3, steppers, actuators)
}

pub fn run_one_tick(engine: &mut HardRtEngine<64>, elapsed_ns: u64) -> EngineStatus {
    let cmd_pack = QuatPack4::new(Quat::One, Quat::One, Quat::Zero, Quat::Three);
    let _ = engine.submit_pack(cmd_pack);
    engine.tick(elapsed_ns)
}
```

### Framed Commands, Signal Shaping & Safety Supervision

```rust
use quat_robotics::{
    actuator::FailSafeSupervisor,
    logic::{FramedQuatPack4, Quat, QuatPack4, SpscQuatRing},
    precision::{Fixed32, JitterWindow, RoundingMode},
};

pub fn run_framed_control_step(
    ring: &SpscQuatRing<16>,
    supervisor: &mut FailSafeSupervisor,
    jitter: &mut JitterWindow<8>,
    raw_cmd: Fixed32,
    prev_cmd: Fixed32,
    meas_pos: Fixed32,
    sample_ns: u64,
) -> Option<Quat> {
    let pack = QuatPack4::new(Quat::One, Quat::Two, Quat::Zero, Quat::One);
    let frame = FramedQuatPack4::encode(pack, Quat::One);
    let decoded = frame.decode_verified().ok()?;
    let _ = ring.push(decoded);

    let shaped = raw_cmd
        .deadband(Fixed32::from_ratio(1, 50))
        .rate_limit(prev_cmd, Fixed32::from_ratio(1, 4))
        .mul_q32_rounded(Fixed32::ONE, RoundingMode::RoundNearest);

    jitter.push(sample_ns);
    Some(supervisor.evaluate_feedback(shaped, meas_pos))
}
```

## Running Tests

Run the test suite with `--nocapture` to view both test assertions and per-test `[BENCH]` timing output:

```bash
cargo test -- --nocapture
```

To measure lower-overhead execution timings in release mode:

```bash
cargo test --release -- --nocapture
```

```bash
cargo test 
```