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
        let shift = (lane & 0b11) * 2;
        Quat::from_bits((self.0 >> shift) & 0b11)
    }

    #[inline(always)]
    pub const fn set(self, lane: u8, val: Quat) -> Self {
        let shift = (lane & 0b11) * 2;
        let mask = !(0b11u8 << shift);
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
        let mut out = Self(0);
        let mut lane = 0u8;
        while lane < 4 {
            let chosen = match sel.get(lane) {
                Quat::Zero | Quat::One => a.get(lane),
                Quat::Two | Quat::Three => b.get(lane),
            };
            out = out.set(lane, chosen);
            lane += 1;
        }
        let _ = self;
        out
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
        let shift = (pack_idx & 0b11) * 8;
        QuatPack4(((self.0 >> shift) & 0xFF) as u8)
    }

    #[inline(always)]
    pub const fn get_quat(self, index_16: u8) -> Quat {
        let shift = (index_16 & 0b1111) * 2;
        Quat::from_bits(((self.0 >> shift) & 0b11) as u8)
    }

    #[inline(always)]
    pub const fn set_quat(self, index_16: u8, val: Quat) -> Self {
        let shift = (index_16 & 0b1111) * 2;
        let mask = !(0b11u32 << shift);
        Self((self.0 & mask) | ((val.bits() as u32) << shift))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LogicError {
    BufferFull,
    BufferEmpty,
    OutputTooSmall,
    InvalidCapacity,
}

/// Stateless stream packer/unpacker (4 quats per byte).
pub struct QuatStream;

impl QuatStream {
    #[inline(always)]
    pub const fn packed_len(quat_count: usize) -> usize {
        quat_count.div_ceil(4)
    }

    pub fn pack_slice(src: &[Quat], dst: &mut [u8]) -> Result<usize, LogicError> {
        let needed = Self::packed_len(src.len());
        if dst.len() < needed {
            return Err(LogicError::OutputTooSmall);
        }
        let mut out_idx = 0;
        let mut i = 0;
        while i < src.len() {
            let q0 = src[i];
            let q1 = if i + 1 < src.len() { src[i + 1] } else { Quat::Zero };
            let q2 = if i + 2 < src.len() { src[i + 2] } else { Quat::Zero };
            let q3 = if i + 3 < src.len() { src[i + 3] } else { Quat::Zero };
            dst[out_idx] = QuatPack4::new(q0, q1, q2, q3).raw();
            out_idx += 1;
            i += 4;
        }
        Ok(out_idx)
    }

    pub fn unpack_slice(src: &[u8], dst: &mut [Quat]) -> Result<usize, LogicError> {
        let max_quats = src.len().saturating_mul(4);
        if dst.len() < max_quats {
            return Err(LogicError::OutputTooSmall);
        }
        let mut written = 0;
        for &byte in src {
            let pack = QuatPack4(byte);
            let mut lane = 0u8;
            while lane < 4 {
                dst[written] = pack.get(lane);
                written += 1;
                lane += 1;
            }
        }
        Ok(written)
    }
}

/// Lock-free Single-Producer Single-Consumer ring buffer for `QuatPack4` frames.
/// Note: `N` should be >= 2; uses slot capacity `N - 1` to avoid head/tail ambiguity.
pub struct SpscQuatRing<const N: usize> {
    slots: [UnsafeCell<QuatPack4>; N],
    head: AtomicUsize,
    tail: AtomicUsize,
}

unsafe impl<const N: usize> Sync for SpscQuatRing<N> {}

impl<const N: usize> SpscQuatRing<N> {
    pub const fn new() -> Self {
        const INIT: UnsafeCell<QuatPack4> = UnsafeCell::new(QuatPack4(0));
        Self {
            slots: [INIT; N],
            head: AtomicUsize::new(0),
            tail: AtomicUsize::new(0),
        }
    }

    #[inline(always)]
    pub fn capacity(&self) -> usize {
        N.saturating_sub(1)
    }

    #[inline(always)]
    pub fn len(&self) -> usize {
        if N == 0 {
            return 0;
        }
        let h = self.head.load(Ordering::Acquire);
        let t = self.tail.load(Ordering::Acquire);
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
        let h = self.head.load(Ordering::Relaxed);
        let next_h = (h + 1) % N;
        if next_h == self.tail.load(Ordering::Acquire) {
            return Err(LogicError::BufferFull);
        }
        unsafe {
            *self.slots[h].get() = item;
        }
        self.head.store(next_h, Ordering::Release);
        Ok(())
    }

    /// Consumer (RT loop) call: pops one packed 4-lane frame in O(1) wait-free time.
    #[inline(always)]
    pub fn pop(&self) -> Result<QuatPack4, LogicError> {
        if N < 2 {
            return Err(LogicError::InvalidCapacity);
        }
        let t = self.tail.load(Ordering::Relaxed);
        if t == self.head.load(Ordering::Acquire) {
            return Err(LogicError::BufferEmpty);
        }
        let val = unsafe { *self.slots[t].get() };
        let next_t = (t + 1) % N;
        self.tail.store(next_t, Ordering::Release);
        Ok(val)
    }
}

impl<const N: usize> Default for SpscQuatRing<N> {
    fn default() -> Self {
        Self::new()
    }
}