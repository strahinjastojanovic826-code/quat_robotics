# Safety Documentation (`quat_robotics/src/logic.rs`)

This document details the `unsafe` trait implementation, interior-mutability/aliasing invariants, and atomic ordering assumptions in `SpscQuatRing<const N: usize>` (`quat_robotics/src/logic.rs`), without repeating source code.

---

## 1. `unsafe impl<const N: usize> Sync for SpscQuatRing<N>`

### Caller & Threading Preconditions
- `SpscQuatRing<N>` must only be shared across threads in accordance with its **Single-Producer Single-Consumer (SPSC)** contract: at most one producer thread calls `push` and at most one consumer thread calls `pop` concurrently, with no multiple producers or multiple consumers racing on `head`, `tail`, or `slots`.
- `N` should be `>= 2` (since `N - 1` slots are usable without head/tail ambiguity; `push` and `pop` return `LogicError::InvalidCapacity` when `N < 2`).

### Inside `unsafe` & Synchronization Behavior
- **Disjoint slot access via atomics**: `slots` is `[UnsafeCell<QuatPack4>; N]`. The `Sync` implementation relies on `head` and `tail` atomic synchronization so the producer writes only to `slots[h]` (the write slot) while the consumer reads only from `slots[t]` (the read slot), preventing concurrent aliasing or data races on the same slot when SPSC rules are respected.

---

## 2. `SpscQuatRing::push` — Slot Write Block (`unsafe { *self.slots[h].get() = item; }`)

### Preconditions & Guards
- `N >= 2` is checked first (returning `LogicError::InvalidCapacity` if `N < 2`).
- `next_h = (h + 1) % N` is compared against `self.tail.load(Ordering::Acquire)`; if `next_h == t`, the ring is full and returns `LogicError::BufferFull` (so slot `h` is free and not concurrently read by the consumer).
- Only a single producer mutates `head` and writes `slots[h]`, while the consumer reads only from `slots[t]`.

### Inside `unsafe` & Synchronization Behavior
- **Raw pointer dereference & write**: Dereferences `self.slots[h].get()` and writes `item` into the slot before publishing `next_h` to `self.head` with `Ordering::Release` (pairing with `Acquire` loads of `head` in `pop` and `len`).

---

## 3. `SpscQuatRing::pop` — Slot Read Block (`unsafe { *self.slots[t].get() }`)

### Preconditions & Guards
- `N >= 2` is checked first (returning `LogicError::InvalidCapacity` if `N < 2`).
- `t` is loaded with `Ordering::Relaxed` and compared against `self.head.load(Ordering::Acquire)`; if `t == h`, the ring is empty and returns `LogicError::BufferEmpty` (so slot `t` has been published by the producer and is not concurrently written while `t != h`).
- Only a single consumer mutates `tail` and reads `slots[t]`, while the producer writes only to `slots[h]`.

### Inside `unsafe` & Synchronization Behavior
- **Raw pointer dereference & copy**: Dereferences `self.slots[t].get()` to read the `QuatPack4` value (`QuatPack4` is copied/moved out of the cell) before advancing `self.tail` to `next_t = (t + 1) % N` with `Ordering::Release` (pairing with `Acquire` loads of `tail` in `push` and `len`). Note that `len` reads both `head` and `tail` with `Ordering::Acquire`, which provides an approximate snapshot in concurrent SPSC execution rather than a single atomic lock-protected state.

## 4. `HardRtEngine::write_telemetry_raw` — Raw Pointer Telemetry Write (`unsafe { *out_ptr = snapshot; }`)

### Caller & Safety Preconditions
- **Non-null & valid alignment**: `out_ptr` must be non-null and properly aligned for `EngineTelemetry` (`core::mem::align_of::<EngineTelemetry>()`) before dereferencing or writing.
- **Writable memory lifetime**: `out_ptr` must point to allocated, writable memory valid for the entire size of `EngineTelemetry` (`core::mem::size_of::<EngineTelemetry>()`) for the duration of the write.
- **No aliasing or concurrent access**: No other Rust reference (`&` or `&mut`) or raw pointer may read or alias the pointee concurrently while `*out_ptr` is written, ensuring full compliance with Rust's aliasing and `no_std` memory-safety rules.

### Inside `unsafe` & Execution Behavior
- **Direct struct copy**: Constructs a complete `EngineTelemetry` snapshot (`status`, `active_pack`, `fail_safe_active`, timing counters, and overrun streak metrics) and writes it directly into `*out_ptr` without heap allocation.
- **Fail-safe & timing visibility**: Captures the latest execution duration, `RtBudget` statistics, and latch state atomically from the engine's current tick state so external DMA/ISR/FFI consumers can read a consistent snapshot once the write completes.
- **Call-site discipline**: Every invocation—both in production code (`src/actuator.rs`) and in test/example code (`src/lib.rs`, `examples/failsafe_telemetry.rs`)—must be accompanied by an explicit `// SAFETY:` comment documenting pointer validity, alignment, and non-aliasing.