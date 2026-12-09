use core::cell::UnsafeCell;
use core::sync::atomic::{AtomicUsize, Ordering};

/// 2-bit quaternary symbol: 00, 01, 10, 11.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum Quat {
    Zero = 0b00,
    One = 0b01,
    Two = 0b10,
    Three = 0b11,
}

impl Quat {
    #[inline(always)]
    pub const fn from_bits(bits: u8) -> Self {
        match bits & 0b11 {
            0b00 => Self::Zero,
            0b01 => Self::One,
            0b10 => Self::Two,
            _ => Self::Three,
        }
    }

    #[inline(always)]
    pub const fn bits(self) -> u8 {
        self as u8
    }

    #[inline(always)]
    pub const fn invert(self) -> Self {
        Self::from_bits(0b11 ^ self.bits())
    }

    #[inline(always)]
    pub const fn inc(self) -> Self {
        Self::from_bits((self.bits() + 1) & 0b11)
    }

    #[inline(always)]
    pub const fn dec(self) -> Self {
        Self::from_bits(self.bits().wrapping_sub(1) & 0b11)
    }

    /// Quaternary addition mod 4: `(self + rhs) mod 4`.
    #[inline(always)]
    pub const fn add_mod4(self, rhs: Self) -> Self {
        Self::from_bits((self.bits() + rhs.bits()) & 0b11)
    }

    /// Quaternary subtraction mod 4: `(self - rhs) mod 4`.
    #[inline(always)]
    pub const fn sub_mod4(self, rhs: Self) -> Self {
        Self::from_bits(self.bits().wrapping_sub(rhs.bits()) & 0b11)
    }

    /// Quaternary complement/negation mod 4: `(4 - self) mod 4`.
    #[inline(always)]
    pub const fn neg_mod4(self) -> Self {
        Self::from_bits((4u8.wrapping_sub(self.bits())) & 0b11)
    }
}

/// 4 quaternary states packed into 1 byte (2 bits/lane = 75% savings vs 4 bytes).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct QuatPack4(pub u8);

impl QuatPack4 {
    #[inline(always)]
    pub const fn new(s0: Quat, s1: Quat, s2: Quat, s3: Quat) -> Self {
        Self(
            s0.bits()
                | (s1.bits() << 2)
                | (s2.bits() << 4)
                | (s3.bits() << 6),
        )
    }

    #[inline(always)]
    pub const fn splat(val: Quat) -> Self {
        Self::new(val, val, val, val)
    }

    #[inline(always)]
    pub const fn get(self, lane: u8) -> Quat {
        let shift: u8 = (lane & 0b11) * 2;
        Quat::from_bits((self.0 >> shift) & 0b11)
    }

    #[inline(always)]
    pub const fn set(self, lane: u8, val: Quat) -> Self {
        let shift: u8 = (lane & 0b11) * 2;
        let mask: u8 = !(0b11u8 << shift);
        Self((self.0 & mask) | (val.bits() << shift))
    }

    #[inline(always)]
    pub const fn raw(self) -> u8 {
        self.0
    }

    /// Parallel lane-wise quaternary inversion across all 4 channels in 1 byte.
    #[inline(always)]
    pub const fn invert_all(self) -> Self {
        Self(self.0 ^ 0b11_11_11_11)
    }

    /// Parallel lane-wise +1 mod 4 across all 4 channels.
    #[inline(always)]
    pub const fn inc_all(self) -> Self {
        Self::new(
            self.get(0).inc(),
            self.get(1).inc(),
            self.get(2).inc(),
            self.get(3).inc(),
        )
    }

    /// Parallel lane-wise -1 mod 4 across all 4 channels.
    #[inline(always)]
    pub const fn dec_all(self) -> Self {
        Self::new(
            self.get(0).dec(),
            self.get(1).dec(),
            self.get(2).dec(),
            self.get(3).dec(),
        )
    }

    /// Selects lane from `a` when selector lane is `Zero` or `One`, else from `b`.
    #[inline(always)]
    pub const fn mux_ab(self, sel: QuatPack4, a: QuatPack4, b: QuatPack4) -> Self {
        let mut out: QuatPack4 = Self(0);
        let mut lane: u8 = 0u8;
        while lane < 4 {
            let chosen: Quat = match sel.get(lane) {
                Quat::Zero | Quat::One => a.get(lane),
                Quat::Two | Quat::Three => b.get(lane),
            };
            out = out.set(lane, chosen);
            lane += 1;
        }
        let _ = self;
        out
    }

    /// Checked lane access (`0..4`).
    #[inline(always)]
    pub const fn try_get(self, lane: u8) -> Result<Quat, LogicError> {
        if lane >= 4 {
            return Err(LogicError::InvalidLane);
        }
        Ok(self.get(lane))
    }

    /// Checked lane mutation (`0..4`).
    #[inline(always)]
    pub const fn try_set(self, lane: u8, val: Quat) -> Result<Self, LogicError> {
        if lane >= 4 {
            return Err(LogicError::InvalidLane);
        }
        Ok(self.set(lane, val))
    }

    /// Swaps two quaternary lanes (`a` and `b` in `0..4`).
    #[inline(always)]
    pub const fn swap_lanes(self, a: u8, b: u8) -> Result<Self, LogicError> {
        if a >= 4 || b >= 4 {
            return Err(LogicError::InvalidLane);
        }
        let qa: Quat = self.get(a);
        let qb: Quat = self.get(b);
        let step1: QuatPack4 = self.set(a, qb);
        Ok(step1.set(b, qa))
    }

    /// Rotates lanes to the left by `steps` positions (mod 4).
    #[inline(always)]
    pub const fn rotl_lanes(self, steps: u8) -> Self {
        let s: u8 = steps & 0b11;
        let mut out: QuatPack4 = Self(0);
        let mut i: u8 = 0u8;
        while i < 4 {
            let src_lane: u8 = (i + s) & 0b11;
            out = out.set(i, self.get(src_lane));
            i += 1;
        }
        out
    }

    /// Lane-wise quaternary sum mod 4 across all 4 channels.
    #[inline(always)]
    pub const fn add_mod4_all(self, rhs: Self) -> Self {
        Self::new(
            self.get(0).add_mod4(rhs.get(0)),
            self.get(1).add_mod4(rhs.get(1)),
            self.get(2).add_mod4(rhs.get(2)),
            self.get(3).add_mod4(rhs.get(3)),
        )
    }

    /// Computes a single quaternary checksum symbol (sum mod 4 of all 4 lanes).
    #[inline(always)]
    pub const fn quat_checksum(self) -> Quat {
        self.get(0)
            .add_mod4(self.get(1))
            .add_mod4(self.get(2))
            .add_mod4(self.get(3))
    }
}

/// 16 quaternary states packed into 4 bytes (`u32`), preserving 75% storage reduction.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
#[repr(transparent)]
pub struct QuatWord32(pub u32);

impl QuatWord32 {
    #[inline(always)]
    pub const fn from_packs(p0: QuatPack4, p1: QuatPack4, p2: QuatPack4, p3: QuatPack4) -> Self {
        Self(
            (p0.0 as u32)
                | ((p1.0 as u32) << 8)
                | ((p2.0 as u32) << 16)
                | ((p3.0 as u32) << 24),
        )
    }

    #[inline(always)]
    pub const fn get_pack(self, pack_idx: u8) -> QuatPack4 {
        let shift: u8 = (pack_idx & 0b11) * 8;
        QuatPack4(((self.0 >> shift) & 0xFF) as u8)
    }

    #[inline(always)]
    pub const fn get_quat(self, index_16: u8) -> Quat {
        let shift: u8 = (index_16 & 0b1111) * 2;
        Quat::from_bits(((self.0 >> shift) & 0b11) as u8)
    }

    #[inline(always)]
    pub const fn set_quat(self, index_16: u8, val: Quat) -> Self {
        let shift: u8 = (index_16 & 0b1111) * 2;
        let mask: u32 = !(0b11u32 << shift);
        Self((self.0 & mask) | ((val.bits() as u32) << shift))
    }

    /// Checked access to one of the 16 quaternary symbols (`0..16`).
    #[inline(always)]
    pub const fn try_get_quat(self, index_16: u8) -> Result<Quat, LogicError> {
        if index_16 >= 16 {
            return Err(LogicError::InvalidLane);
        }
        Ok(self.get_quat(index_16))
    }

    /// Checked update of one of the 16 quaternary symbols (`0..16`).
    #[inline(always)]
    pub const fn try_set_quat(self, index_16: u8, val: Quat) -> Result<Self, LogicError> {
        if index_16 >= 16 {
            return Err(LogicError::InvalidLane);
        }
        Ok(self.set_quat(index_16, val))
    }

    /// Computes quaternary checksum across all 16 symbols (mod 4).
    #[inline(always)]
    pub const fn quat_checksum(self) -> Quat {
        let mut acc: Quat = Quat::Zero;
        let mut idx: u8 = 0u8;
        while idx < 16 {
            acc = acc.add_mod4(self.get_quat(idx));
            idx += 1;
        }
        acc
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogicError {
    BufferFull,
    BufferEmpty,
    OutputTooSmall,
    InvalidCapacity,
    InvalidLane,
    ParityMismatch,
}

/// Stateless stream packer/unpacker (4 quats per byte).
pub struct QuatStream;

impl QuatStream {
    #[inline(always)]
    pub const fn packed_len(quat_count: usize) -> usize {
        quat_count.div_ceil(4)
    }

    pub fn pack_slice(src: &[Quat], dst: &mut [u8]) -> Result<usize, LogicError> {
        let needed: usize = Self::packed_len(src.len());
        if dst.len() < needed {
            return Err(LogicError::OutputTooSmall);
        }
        let mut out_idx: usize = 0;
        let mut i: usize = 0;
        while i < src.len() {
            let q0: Quat = src[i];
            let q1: Quat = if i + 1 < src.len() { src[i + 1] } else { Quat::Zero };
            let q2: Quat = if i + 2 < src.len() { src[i + 2] } else { Quat::Zero };
            let q3: Quat = if i + 3 < src.len() { src[i + 3] } else { Quat::Zero };
            dst[out_idx] = QuatPack4::new(q0, q1, q2, q3).raw();
            out_idx += 1;
            i += 4;
        }
        Ok(out_idx)
    }

    pub fn unpack_slice(src: &[u8], dst: &mut [Quat]) -> Result<usize, LogicError> {
        let max_quats: usize = src.len().saturating_mul(4);
        if dst.len() < max_quats {
            return Err(LogicError::OutputTooSmall);
        }
        let mut written: usize = 0;
        for &byte in src {
            let pack: QuatPack4 = QuatPack4(byte);
            let mut lane: u8 = 0u8;
            while lane < 4 {
                dst[written] = pack.get(lane);
                written += 1;
                lane += 1;
            }
        }
        Ok(written)
    }
}

/// Compact 16-bit frame carrying a 4-lane `QuatPack4` payload (low byte)
/// plus a quaternary checksum (`Quat`) and 2-bit sequence counter (`Quat`) in the high byte.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FramedQuatPack4(pub u16);

impl FramedQuatPack4 {
    /// Encodes `payload` with quaternary checksum and sequence tag `seq`.
    #[inline(always)]
    pub const fn encode(payload: QuatPack4, seq: Quat) -> Self {
        let csum: u16 = payload.quat_checksum().bits() as u16;
        let seq_bits: u16 = seq.bits() as u16;
        let meta: u16 = (csum & 0b11) | ((seq_bits & 0b11) << 2);
        Self((payload.raw() as u16) | (meta << 8))
    }

    /// Extracts raw payload without validation.
    #[inline(always)]
    pub const fn payload_unchecked(self) -> QuatPack4 {
        QuatPack4((self.0 & 0x00FF) as u8)
    }

    /// Extracts quaternary sequence symbol (`0..3` mod 4).
    #[inline(always)]
    pub const fn seq(self) -> Quat {
        let meta: u8 = (self.0 >> 8) as u8;
        Quat::from_bits((meta >> 2) & 0b11)
    }

    /// Verifies quaternary checksum and returns the payload or `LogicError::ParityMismatch`.
    #[inline(always)]
    pub const fn decode_verified(self) -> Result<QuatPack4, LogicError> {
        let payload: QuatPack4 = self.payload_unchecked();
        let meta: u8 = (self.0 >> 8) as u8;
        let expected_csum: u8 = payload.quat_checksum().bits() & 0b11;
        let actual_csum: u8 = meta & 0b11;
        if expected_csum != actual_csum {
            return Err(LogicError::ParityMismatch);
        }
        Ok(payload)
    }
}

/// Cache-line aligned wrapper to reduce false sharing between producer and consumer atomics.
#[repr(align(64))]
#[derive(Debug)]
pub struct CacheAligned<T>(pub T);

impl<T> CacheAligned<T> {
    #[inline(always)]
    pub const fn new(val: T) -> Self {
        Self(val)
    }
}

/// Lock-free Single-Producer Single-Consumer ring buffer for `QuatPack4` frames
/// with cache-line separation and lightweight telemetry counters.
/// Note: `N` should be >= 2; uses slot capacity `N - 1` to avoid head/tail ambiguity.
pub struct SpscQuatRing<const N: usize> {
    slots: [UnsafeCell<QuatPack4>; N],
    head: CacheAligned<AtomicUsize>,
    tail: CacheAligned<AtomicUsize>,
    drop_count: CacheAligned<AtomicUsize>,
    empty_count: CacheAligned<AtomicUsize>,
    high_water: CacheAligned<AtomicUsize>,
}

// SAFETY: `SpscQuatRing<N>` enforces single-producer (`push`) and single-consumer (`pop`)
// access disciplines. `head` uses `Release` on publish and `Acquire` on read; `tail` uses
// `Release` on slot release and `Acquire` on read. Producer writes exclusively to `slots[h]`
// when `(h + 1) % N != t`, and consumer reads exclusively from `slots[t]` when `t != h`,
// preventing concurrent read/write data races on the same `UnsafeCell`.
unsafe impl<const N: usize> Sync for SpscQuatRing<N> {}

impl<const N: usize> SpscQuatRing<N> {
    pub const fn new() -> Self {
        const INIT: UnsafeCell<QuatPack4> = UnsafeCell::new(QuatPack4(0));
        Self {
            slots: [INIT; N],
            head: CacheAligned::new(AtomicUsize::new(0)),
            tail: CacheAligned::new(AtomicUsize::new(0)),
            drop_count: CacheAligned::new(AtomicUsize::new(0)),
            empty_count: CacheAligned::new(AtomicUsize::new(0)),
            high_water: CacheAligned::new(AtomicUsize::new(0)),
        }
    }

    #[inline(always)]
    pub const fn capacity(&self) -> usize {
        N.saturating_sub(1)
    }

    #[inline(always)]
    pub fn len(&self) -> usize {
        if N == 0 {
            return 0;
        }
        let h: usize = self.head.0.load(Ordering::Acquire);
        let t: usize = self.tail.0.load(Ordering::Acquire);
        if h >= t {
            h - t
        } else {
            N - t + h
        }
    }

    #[inline(always)]
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Producer call: pushes one packed 4-lane frame without locks or heap allocation.
    #[inline(always)]
    pub fn push(&self, item: QuatPack4) -> Result<(), LogicError> {
        if N < 2 {
            return Err(LogicError::InvalidCapacity);
        }
        let h: usize = self.head.0.load(Ordering::Relaxed);
        let next_h: usize = (h + 1) % N;
        let t: usize = self.tail.0.load(Ordering::Acquire);
        if next_h == t {
            self.drop_count.0.fetch_add(1, Ordering::Relaxed);
            return Err(LogicError::BufferFull);
        }

        // SAFETY: `next_h != t` guarantees `slots[h]` is not currently being read by the
        // single consumer, and single-producer discipline guarantees no other writer accesses
        // `slots[h]`. Writing `item` before `head.store(..., Release)` publishes the slot safely.
        unsafe {
            *self.slots[h].get() = item;
        }
        self.head.0.store(next_h, Ordering::Release);

        let cur_len: usize = if next_h >= t {
            next_h - t
        } else {
            N - t + next_h
        };
        let prev_hw: usize = self.high_water.0.load(Ordering::Relaxed);
        if cur_len > prev_hw {
            self.high_water.0.store(cur_len, Ordering::Relaxed);
        }
        Ok(())
    }

    /// Consumer (RT loop) call: pops one packed 4-lane frame in O(1) wait-free time.
    #[inline(always)]
    pub fn pop(&self) -> Result<QuatPack4, LogicError> {
        if N < 2 {
            return Err(LogicError::InvalidCapacity);
        }
        let t: usize = self.tail.0.load(Ordering::Relaxed);
        let h: usize = self.head.0.load(Ordering::Acquire);
        if t == h {
            self.empty_count.0.fetch_add(1, Ordering::Relaxed);
            return Err(LogicError::BufferEmpty);
        }

        // SAFETY: `t != h` guarantees `slots[t]` was fully written and published by the single
        // producer prior to `head.store(..., Release)`, and single-consumer discipline guarantees
        // exclusive read access to `slots[t]` until `tail.store(..., Release)` advances `t`.
        let val: QuatPack4 = unsafe { *self.slots[t].get() };
        let next_t: usize = (t + 1) % N;
        self.tail.0.store(next_t, Ordering::Release);
        Ok(val)
    }

    #[inline(always)]
    pub fn telemetry(&self) -> (usize, usize, usize) {
        (
            self.drop_count.0.load(Ordering::Relaxed),
            self.empty_count.0.load(Ordering::Relaxed),
            self.high_water.0.load(Ordering::Relaxed),
        )
    }
}

impl<const N: usize> Default for SpscQuatRing<N> {
    fn default() -> Self {
        Self::new()
    }
}