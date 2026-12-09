use quat_robotics::logic::{FramedQuatPack4, Quat, QuatPack4, QuatStream, SpscQuatRing};

fn main() {
    println!("=== 1. Quaternary Packing, Framing & SPSC Ring Example ===");

    let commands = [
        Quat::Zero,
        Quat::One,
        Quat::Two,
        Quat::Three,
        Quat::One,
        Quat::One,
        Quat::Zero,
        Quat::Two,
    ];

    let mut packed = [0u8; 2];
    let bytes_used = QuatStream::pack_slice(&commands, &mut packed).expect("pack_slice failed");
    println!(
        "Raw quats: {} states ({} bytes if 1B/state) -> packed into {} byte(s): {:02X?}",
        commands.len(),
        commands.len(),
        bytes_used,
        packed
    );

    let ring = SpscQuatRing::<8>::new();
    println!(
        "Ring initialized: capacity={}, initial_len={}, is_empty={}",
        ring.capacity(),
        ring.len(),
        ring.is_empty()
    );

    for (idx, &byte) in packed.iter().enumerate() {
        let payload = QuatPack4(byte);
        let seq = Quat::from_bits(idx as u8);
        let frame = FramedQuatPack4::encode(payload, seq);
        println!(
            "  [Producer] frame={} seq={:?} checksum_ok={}",
            idx,
            frame.seq(),
            frame.decode_verified().is_ok()
        );
        ring.push(payload).expect("ring push should succeed");
    }

    println!("Ring len after pushes: {}", ring.len());

    let mut step = 0usize;
    while let Ok(item) = ring.pop() {
        println!(
            "  [Consumer] pop #{}: raw=0x{:02X} lanes=[{:?}, {:?}, {:?}, {:?}]",
            step,
            item.raw(),
            item.get(0),
            item.get(1),
            item.get(2),
            item.get(3)
        );
        step += 1;
    }

    let (drops, empties, high_water) = ring.telemetry();
    println!(
        "Ring telemetry -> drops={}, empties={}, high_water={}, final_len={}",
        drops,
        empties,
        high_water,
        ring.len()
    );
}