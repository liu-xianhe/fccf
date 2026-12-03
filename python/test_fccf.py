"""FCCF Python 版单元测试（标准库 unittest，无第三方依赖）。

运行：cd python && python3 -m unittest -v test_fccf
帧向量与 C / Zig / Rust / Verilog 共用同一组（v0.4.4，CRC 小端）。
"""

import unittest

from fccf import (
    ADDR_RESERVED,
    DEDUP_MS,
    FRAME_IDLE_MS,
    ERR_ANY,
    ERR_BUSY,
    ERR_FRAME,
    ERR_TIMEOUT,
    Config,
    FccfError,
    Node,
    Status,
    crc16,
    crc32,
    frame_len,
)


def hx(text: str) -> bytes:
    return bytes.fromhex(text)


class Capture:
    def __init__(self) -> None:
        self.buf = bytearray()
        self.count = 0

    def write(self, data: bytes) -> None:
        self.buf.extend(data)
        self.count += 1

    def hex(self) -> str:
        return self.buf.hex(" ").upper()

    def clear(self) -> None:
        self.buf.clear()
        self.count = 0


def make_node(
    addr: int = 0,
    crc: bool = False,
    echo: bool = True,
    dedup: bool = False,
    cap: int = 64,
    capture: Capture = None,
    **kwargs,
):
    capture_obj = capture if capture is not None else Capture()
    cfg = Config(
        addr=addr,
        crc=crc,
        echo=echo,
        write=capture_obj.write,
        tx_cap=cap,
        rx_cap=cap,
        dup_cap=cap if dedup else 0,
        **kwargs,
    )
    return Node(cfg), capture_obj


class FccfTest(unittest.TestCase):
    # ---------------- CRC 与帧长 ----------------

    def test_crc_standard_values(self):
        self.assertEqual(crc16(bytes(5)), 0x0024)
        self.assertEqual(crc16(b"123456789"), 0x4B37)
        self.assertEqual(crc16(b""), 0xFFFF)
        self.assertEqual(crc32(bytes(5)), 0xC622F71D)
        self.assertEqual(crc32(b"123456789"), 0xCBF43926)
        self.assertEqual(crc32(b""), 0x00000000)

    def test_frame_len_vectors(self):
        cases = [
            ("AF 24 05", 3),
            ("AF 25 05 01 00", 5),
            ("AF 65 05 01 00 FF 45", 7),
            ("AF B4 A5 00 01 00 05", 7),
            ("AF 01 04 01 02 03 04", 7),
        ]
        for text, want in cases:
            with self.subTest(text=text):
                self.assertEqual(frame_len(hx(text)), want)

    def test_frame_len_incomplete_or_invalid(self):
        self.assertEqual(frame_len(hx("AF 24 05")[:2]), -1)
        self.assertEqual(frame_len(hx("AF")), -1)
        self.assertEqual(frame_len(b""), -1)
        self.assertEqual(frame_len(hx("AE 24 05")), -1)
        self.assertEqual(frame_len(hx("AF 44")), -1)
        self.assertEqual(frame_len(hx("AF 41")), -1)

    def test_frame_len_before_data_arrives(self):
        self.assertEqual(frame_len(hx("AF 05 01 FF")), 259)

    def test_frame_len_rejects_4byte_ffffffff(self):
        self.assertEqual(frame_len(hx("AF 07 01 FF FF FF FF")), -1)

    # ---------------- 编码 ----------------

    def test_encode_point_to_point_echo(self):
        n, cap = make_node()
        self.assertEqual(n.send_cmd(0, 5), Status.OK)
        self.assertEqual(cap.hex(), "AF 24 05")

    def test_encode_with_address(self):
        n, cap = make_node(addr=1)
        self.assertEqual(n.send_cmd(0xA5, 5), Status.OK)
        self.assertEqual(cap.hex(), "AF B4 A5 00 01 00 05")

    def test_encode_cmd_with_crc_and_data(self):
        n, cap = make_node(crc=True)
        self.assertEqual(n.send_cmd_data(0, 5, hx("00")), Status.OK)
        self.assertEqual(cap.hex(), "AF 65 05 01 00 FF 45")

    def test_encode_data_frame(self):
        n, cap = make_node()
        self.assertEqual(n.send_data(0, hx("01 02 03 04")), Status.OK)
        self.assertEqual(cap.hex(), "AF 01 04 01 02 03 04")

    def test_shared_vectors_match_c(self):
        """与 C/Zig/Rust/Verilog 共用的 7 组参考帧逐字节一致。"""
        cases = [
            (dict(), 0, 5, b"", "AF 24 05"),
            (dict(), 0, 5, b"\x00", "AF 25 05 01 00"),
            (dict(crc=True), 0, 5, b"\x00", "AF 65 05 01 00 FF 45"),
            (dict(), 0, 0, hx("01 02 03 04"), "AF 01 04 01 02 03 04"),
            (dict(addr=1), 0xA5, 5, b"", "AF B4 A5 00 01 00 05"),
            (dict(), 0, 5, hx("DE AD BE EF"), "AF 25 05 04 DE AD BE EF"),
            (dict(echo=False), 0, 0x5245, b"\x03", "AF 09 45 52 01 03"),
        ]
        for cfg_kwargs, dst, cmd, data, want in cases:
            with self.subTest(want=want):
                n, cap = make_node(**cfg_kwargs)
                self.assertEqual(n.send_cmd_data(dst, cmd, data), Status.OK)
                self.assertEqual(cap.hex(), want)

    def test_encode_buffer_too_small(self):
        n, cap = make_node(cap=6)
        self.assertEqual(n.send_data(0, bytes(4)), Status.NO_SPACE)
        self.assertEqual(cap.count, 0)

    # ---------------- 解码与分发 ----------------

    def test_decode_crc_ok_and_bad(self):
        n, _ = make_node(crc=True)
        errors = []
        n.bind_error(ERR_FRAME, errors.append)
        self.assertEqual(n.feed(hx("AF 65 05 01 00 FF 45")), 1)
        self.assertEqual(n.feed(hx("AF 65 05 01 00 FF 44")), 0)
        self.assertEqual(errors, [ERR_FRAME])
        self.assertEqual(n.stats().bad, 1)

    def test_slave_echo_reply(self):
        hits = []
        n, cap = make_node()
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        self.assertEqual(n.feed(hx("AF 24 05")), 1)
        self.assertEqual(hits, [5])
        self.assertEqual(cap.hex(), "AF 25 05 01 00")

    def test_slave_legacy_ok_reply(self):
        n, cap = make_node()
        n.bind_cmd(7, lambda f, r: None)
        self.assertEqual(n.feed(hx("AF 04 07")), 1)
        self.assertEqual(cap.hex(), "AF 08 4F 4B")

    def test_slave_legacy_error_reply(self):
        n, cap = make_node()

        def handler(frame, resp):
            resp.code = ERR_BUSY

        n.bind_cmd(7, handler)
        n.feed(hx("AF 04 07"))
        self.assertEqual(cap.hex(), "AF 09 45 52 01 03")

    def test_unbound_cmd_replies_unknown(self):
        n, cap = make_node()
        n.feed(hx("AF 24 07"))
        self.assertEqual(cap.hex(), "AF 25 07 01 01")

    def test_cmd_data_binding(self):
        seen = []
        n, cap = make_node()

        def handler(frame, resp):
            seen.append((frame.cmd, frame.data))

        n.bind_cmd_data(10, handler)
        n.feed(hx("AF 25 0A 02 DE AD"))
        self.assertEqual(seen, [(10, hx("DE AD"))])
        self.assertEqual(cap.hex(), "AF 25 0A 01 00")

    def test_cmd_binding_fallback(self):
        seen = []
        n, _ = make_node()
        n.bind_cmd(10, lambda f, r: seen.append("cmd"))
        n.feed(hx("AF 24 0A"))
        self.assertEqual(seen, ["cmd"])  # 精确表
        n.feed(hx("AF 25 0A 01 01"))
        # 指令 + 数据表没绑，退回纯指令表
        self.assertEqual(seen, ["cmd", "cmd"])

    def test_data_binding_without_cmd(self):
        seen = []
        n, cap = make_node()
        n.bind_data(lambda f: seen.append(f.data))
        self.assertEqual(n.feed(hx("AF 01 04 01 02 03 04")), 1)
        self.assertEqual(seen, [hx("01 02 03 04")])
        self.assertEqual(cap.hex(), "AF 08 4F 4B")

    def test_error_by_code_and_fallback(self):
        n, _ = make_node()
        exact, fallback = [], []
        n.bind_error(ERR_FRAME, exact.append)
        n.bind_error(ERR_ANY, fallback.append)
        n.send_cmd(0, 5)
        for t in range(61):
            n.poll(t)
        self.assertEqual(exact, [])
        self.assertEqual(fallback, [ERR_TIMEOUT])

    def test_address_filter_silent(self):
        hits = []
        n, cap = make_node(addr=1)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        self.assertEqual(n.feed(hx("AF B4 A5 00 01 00 05")), 1)
        self.assertEqual(hits, [])
        self.assertEqual(cap.hex(), "")

    def test_reply_pairing(self):
        replies = []
        n, _ = make_node()
        n.bind_reply(lambda f: replies.append(f.cmd))
        self.assertEqual(n.send_cmd(0, 5), Status.OK)
        self.assertTrue(n.busy())
        self.assertEqual(n.feed(hx("AF 25 05 01 00")), 1)
        self.assertEqual(replies, [5])
        self.assertFalse(n.busy())

    def test_two_frames_in_one_feed(self):
        hits = []
        n, _ = make_node()
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        self.assertEqual(n.feed(hx("AF 24 05 AF 24 05")), 2)
        self.assertEqual(hits, [5, 5])

    def test_dedup_window(self):
        hits = []
        n, cap = make_node(dedup=True)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        n.poll(100)
        n.feed(hx("AF 24 05"))
        n.feed(hx("AF 24 05"))
        self.assertEqual(hits, [5])
        self.assertEqual(cap.count, 2)

    def test_dedup_window_outside(self):
        hits = []
        n, cap = make_node(dedup=True)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        n.poll(100)
        n.feed(hx("AF 24 05"))
        n.poll(100 + DEDUP_MS + 1)
        n.feed(hx("AF 24 05"))
        self.assertEqual(hits, [5, 5])
        self.assertEqual(cap.count, 2)

    def test_bind_overwrite(self):
        seen = []
        n, _ = make_node()
        n.bind_cmd(5, lambda f, r: seen.append("old"))
        n.bind_cmd(5, lambda f, r: seen.append("new"))
        n.feed(hx("AF 24 05"))
        self.assertEqual(seen, ["new"])

    # ---------------- 事务 ----------------

    def test_retry_then_timeout(self):
        errors = []
        n, cap = make_node()
        n.bind_error(ERR_TIMEOUT, errors.append)
        self.assertEqual(n.send_cmd(0, 5), Status.OK)
        for t in range(61):
            n.poll(t)
        self.assertEqual(cap.count, 5)
        self.assertEqual(errors, [ERR_TIMEOUT])
        self.assertFalse(n.busy())
        self.assertEqual(cap.buf, hx("AF 24 05") * 5)

    def test_abort_clears_pending(self):
        n, cap = make_node()
        n.send_cmd(0, 5)
        n.abort()
        self.assertFalse(n.busy())
        for t in range(61):
            n.poll(t)
        self.assertEqual(cap.count, 1)

    def test_timer_u32_wraparound(self):
        n, cap = make_node()
        n.send_cmd(0, 5)
        n.poll(0xFFFFFFF0)
        n.poll(0xFFFFFFF5)
        self.assertEqual(cap.count, 1)
        n.poll(0xFFFFFFFA)
        self.assertEqual(cap.count, 2)
        n.poll(0x00000004)
        self.assertEqual(cap.count, 3)

    def test_tx_busy_and_no_write(self):
        n, cap = make_node()
        self.assertEqual(n.send_cmd(0, 5), Status.OK)
        self.assertEqual(n.send_cmd(0, 6), Status.TX_BUSY)
        n.abort()
        other = Node(Config())
        self.assertEqual(other.send_cmd(0, 5), Status.NO_WRITE)

    def test_invalid_args(self):
        n, _ = make_node()
        self.assertEqual(n.bind_cmd(0, lambda f, r: None), Status.BAD_ARG)
        self.assertEqual(n.bind_cmd_data(0, lambda f, r: None), Status.BAD_ARG)
        self.assertEqual(n.send_cmd(0, 0), Status.BAD_ARG)
        self.assertEqual(n.send_cmd_data(0, 5, None), Status.BAD_ARG)
        self.assertEqual(n.send_cmd(0xFFFFFF, 5), Status.BAD_ARG)

    def test_constructor_rejects_bad_config(self):
        with self.assertRaises(FccfError) as cm:
            Node(Config(tx_cap=2, rx_cap=2))
        self.assertEqual(cm.exception.status, Status.BAD_ARG)
        with self.assertRaises(FccfError):
            Node(Config(addr=ADDR_RESERVED))

    # ---------------- 抗干扰 ----------------

    def test_empty_ctrl_is_silent(self):
        hits = []
        n, cap = make_node()
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        n.bind_data(lambda f: hits.append("data"))
        errors = []
        n.bind_error(ERR_ANY, errors.append)
        self.assertEqual(n.feed(hx("AF 00")), 0)
        self.assertEqual(n.feed(hx("AF 00 AF 24 05")), 1)
        self.assertEqual(hits, [5])
        self.assertEqual(errors, [])
        self.assertEqual(n.stats().bad, 0)

    def test_empty_ctrl_in_strict_mode_silent(self):
        n, cap = make_node(crc=True, require_crc=True)
        errors = []
        n.bind_error(ERR_ANY, errors.append)
        self.assertEqual(n.feed(hx("AF 00")), 0)
        self.assertEqual(errors, [])
        self.assertEqual(n.stats().bad, 0)

    def test_af_in_payload_does_not_split_frame(self):
        seen = []
        n, _ = make_node()

        def handler(frame, resp):
            seen.append(frame.data)

        n.bind_cmd_data(5, handler)
        self.assertEqual(n.feed(hx("AF 25 05 05 AF AF 24 05 00 AF")), 1)
        self.assertEqual(seen, [hx("AF AF 24 05 00")])

    def test_strict_mode_rejects_no_crc(self):
        n, cap = make_node(crc=True, require_crc=True)
        errors = []
        n.bind_error(ERR_FRAME, errors.append)
        n.bind_cmd(5, lambda f, r: None)
        self.assertEqual(n.feed(hx("AF 24 05")), 0)
        self.assertEqual(errors, [ERR_FRAME])
        self.assertEqual(n.feed(hx("AF 65 05 01 00 FF 45")), 1)
        self.assertEqual(cap.hex(), "AF 65 05 01 00 FF 45")

    def test_resync_rescues_frame_inside_bad_frame(self):
        hits = []
        n, _ = make_node(crc=True)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        frames = n.feed(hx("AF 65 05 05 AF 24 05 AA BB 00 00"))
        self.assertEqual(frames, 1)
        self.assertEqual(hits, [5])
        self.assertEqual(n.stats().resync, 1)

    def test_oversized_length_does_not_swallow_next_frame(self):
        hits = []
        n, _ = make_node(crc=True)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        frames = n.feed(hx("AF 05 05 FF AF 24 05"))
        self.assertEqual(frames, 1)
        self.assertEqual(hits, [5])

    def test_noise_4kb_no_false_start(self):
        hits = []
        n, cap = make_node(crc=True, require_crc=True)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        n.bind_data(lambda f: hits.append("data"))
        seed = 0x12345678
        got = 0
        for k in range(128):
            chunk = bytearray(32)
            for j in range(32):
                seed = (seed * 1664525 + 1013904223) & 0xFFFFFFFF
                chunk[j] = (seed >> 16) & 0xFF
            got += n.feed(chunk)
            n.poll(k)
        self.assertEqual(got, 0)
        self.assertEqual(hits, [])
        self.assertEqual(cap.count, 0)
        self.assertEqual(n.feed(hx("AF 65 05 01 00 FF 45")), 1)
        self.assertEqual(hits, [5])

    def test_half_frame_dropped_after_idle(self):
        hits = []
        n, _ = make_node()
        n.bind_cmd(5, lambda f, r: hits.append(f.data))
        n.feed(hx("AF 25 05 01"))
        n.poll(0)
        n.poll(50)
        self.assertEqual(hits, [])
        n.poll(FRAME_IDLE_MS + 1)
        self.assertEqual(n.feed(hx("AF 24 05")), 1)
        self.assertEqual(hits, [b""])
        self.assertEqual(n.stats().drop, 1)

    def test_reentrant_feed_poll_ignored(self):
        results = []
        n, cap = make_node()

        def handler(frame, resp):
            results.append(n.feed(hx("AF 24 05")))
            n.poll(999)
            results.append(n.tick_ms)

        n.bind_cmd(5, handler)
        self.assertEqual(n.feed(hx("AF 24 05")), 1)
        self.assertEqual(results, [0, 0])  # 重入的 feed / poll 都被忽略
        self.assertEqual(cap.hex(), "AF 25 05 01 00")

    def test_noise_reports_single_frame_error(self):
        n, _ = make_node(crc=True)
        errors = []
        n.bind_error(ERR_FRAME, errors.append)
        junk = bytearray()
        for _ in range(10):
            junk.extend(hx("AF 65 05 09"))
            junk.extend(range(1, 10))
            junk.extend(hx("00 00"))
        self.assertEqual(len(junk), 150)
        self.assertEqual(n.feed(junk), 0)
        self.assertEqual(errors, [ERR_FRAME])
        st = n.stats()
        self.assertEqual((st.bad, st.frames, st.resync), (10, 0, 0))

    def test_resync_disabled_no_salvage(self):
        hits = []
        n, _ = make_node(crc=True, resync_tries=0)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        frames = n.feed(hx("AF 65 05 05 AF 24 05 AA BB 00 00"))
        self.assertEqual(frames, 0)
        self.assertEqual(hits, [])

    def test_crc_tail_not_fitting_invalidates_frame(self):
        hits = []
        n, _ = make_node(crc=True, cap=11)
        n.bind_cmd(5, lambda f, r: hits.append(f.cmd))
        bad = hx("AF DC 01 01 01 01 05 00 00 00 00 00") + hx("AF 24 05")
        self.assertEqual(n.feed(bad), 1)
        self.assertEqual(hits, [5])
        st = n.stats()
        self.assertEqual((st.drop, st.frames), (1, 1))

    def test_payload_fills_rx_buffer_exactly(self):
        payload = bytes(range(58))
        n, cap = make_node(crc=True)
        self.assertEqual(n.send_cmd_data(0, 5, payload), Status.OK)
        self.assertEqual(len(cap.buf), 64)
        hits = []
        n2, _ = make_node(crc=True)
        n2.bind_cmd_data(5, lambda f, r: hits.append(f.data))
        self.assertEqual(n2.feed(cap.buf), 1)
        self.assertEqual(hits, [payload])

    def test_stats_is_snapshot(self):
        n, _ = make_node()
        snap = n.stats()
        n.feed(hx("AF 24 05"))
        self.assertEqual(snap.frames, 0)
        self.assertEqual(n.stats().frames, 1)


    def test_crc32_with_four_byte_length(self):
        pre = 2 + 1 + 4 + 65536
        total = pre + 4
        src = bytes([0x5A]) * 65536

        n, cap = make_node(crc=True, echo=False, cap=total + 16)
        self.assertEqual(n.send_cmd_data(0, 5, src), Status.OK)
        self.assertEqual(len(cap.buf), total)
        self.assertEqual(cap.buf[1], 0x47)  # CRC + 1B 指令 + 4B 长度
        self.assertEqual(cap.buf[2], 0x05)
        self.assertEqual(cap.buf[5], 0x01)  # 65536 = 00 00 01 00
        self.assertEqual(crc32(cap.buf[:pre]), 0xB8B5E6CC)
        self.assertEqual(cap.buf[pre:pre + 4], hx("CC E6 B5 B8"))
        self.assertEqual(frame_len(cap.buf[:7]), total)
        self.assertEqual(frame_len(cap.buf), total)

        rx, _ = make_node(crc=True, echo=False, cap=total + 16)
        hits = []
        rx.bind_cmd_data(5, lambda f, r: hits.append(f.cmd))
        self.assertEqual(rx.feed(cap.buf), 1)
        self.assertEqual(hits, [5])

        bad = bytearray(cap.buf)
        bad[pre] ^= 1
        self.assertEqual(rx.feed(bad), 0)
        self.assertEqual(hits, [5])


if __name__ == "__main__":
    unittest.main()
