use crate::logic::{FramedQuatPack4, LogicError, QuatPack4};
use crate::precision::Fixed32;

/// Source of raw or framed quaternary control packs.
pub trait QuatFrameSource {
    fn next_pack(&mut self) -> Result<QuatPack4, LogicError>;

    fn next_verified_pack(&mut self) -> Result<QuatPack4, LogicError> {
        let pack = self.next_pack()?;
        Ok(pack)
    }
}

/// Sink for verified quaternary frames.
pub trait QuatFrameSink {
    fn send_framed(&mut self, frame: FramedQuatPack4) -> Result<(), LogicError>;
}

/// Monotonic time provider in nanoseconds for deterministic control loops.
pub trait MonotonicClock {
    fn now_ns(&self) -> u64;
}

/// Abstract actuator/axis interface decoupled from specific hardware or bank layout.
pub trait MotionAxis {
    type Error;

    fn step_with_pack(&mut self, pack: QuatPack4, lane: u8) -> Result<(), Self::Error>;
    fn emergency_stop(&mut self);
    fn position_q32(&self) -> Fixed32;
}