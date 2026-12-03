//! 临时校验: 编译 README 的 frame_len 示例（验证后删除）
use fccf::frame_len;

fn push_byte(buf: &mut [u8], len: &mut usize, b: u8) -> Option<usize> {
    if *len >= buf.len() {
        *len = 0;
    }
    buf[*len] = b;
    *len += 1;

    let total = frame_len(&buf[..*len])?;
    if *len == total {
        *len = 0;
        return Some(total);
    }
    None
}

fn main() {
    let mut buf = [0u8; 256];
    let mut len = 0usize;
    assert_eq!(push_byte(&mut buf, &mut len, 0xAF), None);
    assert_eq!(frame_len(&[0xAF, 0x05, 0x01, 0xFF]), Some(259));
    assert_eq!(frame_len(&[0xAF, 0x41]), None);
}
