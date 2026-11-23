# quat_robotics

`quat_robotics` is a `no_std`, zero-heap-allocation Rust library designed for sub-millisecond hard-real-time motion control, stepper driver banks, and closed-loop rotary actuators. It uses 2-bit quaternary logic (`00`, `01`, `10`, `11`) to pack states compactly while keeping timing and fixed-point precision cleanly separated from state logic.

## Features

- **75% State Compression**: Packs four 2-bit quaternary states (`Quat`) into a single byte (`QuatPack4`) and sixteen states into a `u32` (`QuatWord32`), reducing state storage and transfer overhead by 75% compared to one byte per state.
- **Separated Logic and Precision**: Isolates quaternary algebra, stream packing (`QuatStream`), and lock-free `SpscQuatRing` queues in `logic` from `Fixed32` (Q32.32) math, `GearRatio` conversions, and nanosecond `RtBudget` timing checks in `precision`.
- **Sub-Millisecond Hard-Real-Time Control**: Runs deterministic control ticks in `stepper` and `actuator` without heap allocations or blocking calls, supporting trapezoidal step ramping, limit/fault latching, fixed-point PID control, and fail-safe braking on deadline overrun streaks.
- **Modular `no_std` Architecture**: Organizes functionality across dedicated modules (`logic`, `precision`, `stepper`, `actuator`) with a clean public re-export surface in `lib.rs`.

## Licensing

This project is dual-licensed under:

1. **GNU Affero General Public License v3.0 (AGPL-3.0)** for open-source use.
2. **Commercial License** for proprietary/commercial applications.

### Commercial License
If you wish to use `quat_robotics` in closed-source software, proprietary products, or environments where AGPL-3.0 compliance is not feasible (e.g., embedding DLLs/shared libraries without disclosing host source code), a commercial license is required.

For commercial licensing inquiries, please contact: `strahinjastojanovic826@gmail.com`

## 📊 Benchmark

| Test Name | Status | Iterations | Total Time (ns) | Avg Time (ns) | Max Time (ns) | Avg (µs) | Max (µs) |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `test_08_stepper_axis_ramping` | ok | 25,000 | 1,930,300 | 77 | 22,500 | 0.077 | 22.500 |
| `test_10_spsc_quat_ring_throughput` | ok | 25,000 | 2,002,500 | 80 | 4,500 | 0.080 | 4.500 |
| `test_09_closed_loop_actuator_pid` | ok | 25,000 | 2,117,800 | 84 | 2,700 | 0.084 | 2.700 |
| `test_07_gear_ratio_bidirectional` | ok | 30,000 | 2,295,400 | 76 | 11,400 | 0.076 | 11.400 |
| `test_05_quat_word32_16_lanes` | ok | 40,000 | 2,238,100 | 55 | 12,100 | 0.055 | 12.100 |
| `test_03_fixed32_basic_math` | ok | 50,000 | 2,242,300 | 44 | 8,400 | 0.044 | 8.400 |
| `test_01_quat_basic_algebra` | ok | 50,000 | 3,042,900 | 60 | 9,800 | 0.060 | 9.800 |
| `test_02_quat_pack4_75_percent_savings` | ok | 50,000 | 3,293,700 | 65 | 13,400 | 0.065 | 13.400 |
| `test_04_quat_pack4_vector_ops` | ok | 40,000 | 4,497,900 | 112 | 97,600 | 0.112 | 97.600 |
| `test_11_hard_rt_engine_overrun_failsafe` | ok | 20,000 | 5,536,300 | 276 | 14,100 | 0.276 | 14.100 |
| `test_06_quat_stream_pack_unpack` | ok | 30,000 | 9,625,500 | 320 | 9,800 | 0.320 | 9.800 |
| `test_12_full_4x4_motion_stress_storm` | ok | 50,000 | 18,240,600 | 364 | 30,700 | 0.364 | 30.700 |

## Library Structure

```text
quat_robotics/
├── Cargo.toml
└── src/
    ├── lib.rs
    ├── logic.rs
    ├── precision.rs
    ├── stepper.rs
    └── actuator.rs
```

- `src/lib.rs`: Declares the `#![no_std]` crate root, exposes the submodules, re-exports core types, and contains the test and benchmark suite.
- `src/logic.rs`: Defines `Quat`, `QuatPack4`, `QuatWord32`, `QuatStream`, `LogicError`, and the lock-free `SpscQuatRing`.
- `src/precision.rs`: Implements `Fixed32` fixed-point arithmetic, bidirectional `GearRatio` scaling, and `RtBudget` nanosecond deadline/jitter tracking.
- `src/stepper.rs`: Implements `StepCmd`, `LimitFlags`, `RampConfig`, `StepperAxis`, `StepperError`, and the 4-channel `QuatStepperBank`.
- `src/actuator.rs`: Implements `ActuatorCmd`, `PidConfig`, `PidState`, `ClosedLoopActuator`, `MultiActuatorBank`, `EngineStatus`, and `HardRtEngine`.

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