use moq_ros_rattle::ros_mcap::crc32;
use swole::{bench, black_box};

fn payload(size: usize) -> Vec<u8> {
    let mut state = 0x243f_6a88_85a3_08d3u64;
    let mut bytes = Vec::with_capacity(size);
    while bytes.len() < size {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        let chunk = state.to_le_bytes();
        let take = (size - bytes.len()).min(chunk.len());
        bytes.extend_from_slice(&chunk[..take]);
    }
    bytes
}

#[bench(args = [4096, 65_536, 1_048_576], setup = payload, bytes = |size| size)]
fn ros_mcap_crc32(data: &[u8]) -> u32 {
    crc32(black_box(0), black_box(data))
}

fn main() {
    swole::main();
}
