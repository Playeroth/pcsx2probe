# SPDX-License-Identifier: GPL-3.0+

import hashlib
import io
from itertools import count
import json
from pathlib import Path
import re
import struct
import unittest
from unittest.mock import MagicMock, patch

import probe as probe_mod
from probe import PineRejected, Probe, main

from record import Block, TICK_MASK, record, Spu2Mix


class SampleSource:
    rate = 100
    frame_bytes = 1
    tick_mask = TICK_MASK
    matches = staticmethod(Spu2Mix.matches)

    def __init__(self, blocks, events=()):
        self.blocks = iter(blocks)
        self.key_events = events

    def drain(self):
        return next(self.blocks)

    def events(self):
        return self.key_events


class RecordTests(unittest.TestCase):
    @patch("record.time.monotonic", side_effect=count(step=0.1))
    def test_trigger_and_wrapped_tick_keep_native_alignment(self, _clock):
        source = SampleSource(
            [Block(TICK_MASK - 1, 2, b"ab"), Block(0, 3, b"cde")],
            [
                {"kind": "key-on", "tick": TICK_MASK, "id": 5},
                {"kind": "key-off", "tick": 0, "id": 5},
                {"kind": "key-on", "tick": 0, "id": 5},
            ],
        )
        output = io.BytesIO()
        announced = []
        result = record(source, {
            "pre_seconds": 0.02, "post_seconds": 0.01, "action": "Confirm once.",
            "key_on": {"id": 5},
        }, output, announced.append)

        self.assertEqual(announced, ["Confirm once."])
        self.assertEqual(result["ready_frame"], 2)
        self.assertEqual(result["trigger"]["frame"], 2)
        self.assertEqual(result["trigger"]["tick"], 0)
        self.assertEqual(result["requested_end_frame_exclusive"], 3)
        self.assertEqual(result["frame_count"], 5)
        self.assertEqual(result["sha256"], hashlib.sha256(b"abcde").hexdigest())

    def test_fixed_window_trims_last_block(self):
        source = SampleSource([Block(10, 5, b"abcde")])
        output = io.BytesIO()
        result = record(source, {
            "pre_seconds": 0, "post_seconds": 0.03, "action": "Observe.",
        }, output, lambda _: None)
        self.assertEqual(result["first_tick"], 10)
        self.assertEqual(result["frame_count"], 3)
        self.assertIsNone(result["trigger"])
        self.assertEqual(output.getvalue(), b"abc")

    def test_discontinuous_ticks_fail(self):
        source = SampleSource([Block(10, 2, b"ab"), Block(13, 2, b"cd")])
        with self.assertRaisesRegex(RuntimeError, "discontinuity"):
            record(source, {
                "pre_seconds": 0, "post_seconds": 0.04, "action": "Observe.",
            }, io.BytesIO(), lambda _: None)


class InputGateTests(unittest.TestCase):
    def test_restores_previous_mask_after_exception(self):
        probe = Probe(None)
        with patch.object(probe, "call", return_value=b"\x01"), patch.object(probe, "_capture_call") as command:
            with self.assertRaisesRegex(RuntimeError, "abort"):
                with probe.input_gate(0) as mask:
                    self.assertEqual(mask, 0)
                    raise RuntimeError("abort")
        self.assertEqual(command.call_args_list, [
            unittest.mock.call(0x8b, b"\0"), unittest.mock.call(0x8b, b"\x01"),
        ])

    def test_old_fork_allows_default_without_writing(self):
        probe = Probe(None)
        with patch.object(probe, "call", side_effect=PineRejected), patch.object(probe, "_capture_call") as command:
            with probe.input_gate() as mask:
                self.assertIsNone(mask)
            with self.assertRaisesRegex(RuntimeError, "read and restore"):
                with probe.input_gate(0):
                    self.fail("Unsupported mask should never arm")
        command.assert_not_called()

    def test_cli_passes_zero_mask_through(self):
        argv = ["probe.py", "capture", "1", "capture.wav", "--input", "0"]
        with patch("sys.argv", argv), patch("probe.open_socket", return_value=MagicMock()), \
                patch.object(Probe, "capture", return_value={}) as capture, patch("builtins.print"):
            main()
        self.assertEqual(capture.call_args.kwargs["input_mask"], 0)


class ProbeStatusAndCompatibilityTests(unittest.TestCase):
    def test_capabilities_decodes_spu2_status_flag_and_bounds(self):
        probe = Probe(None)
        opcode_mask = (1 << (0xAB - 0x80 + 1)) - 1
        feature_flags = (1 << 14) - 1
        payload = struct.pack("<IBBHQQQ", 1, 0x80, 0xAB, 0, opcode_mask, feature_flags, 7)
        with patch.object(probe, "call", return_value=payload) as call:
            caps = probe.capabilities()
        call.assert_called_once_with(0x99)
        self.assertEqual(caps["protocol_version"], 1)
        self.assertEqual(caps["min_opcode"], 0x80)
        self.assertEqual(caps["max_opcode"], 0xAB)
        self.assertTrue(caps["has_spu2_probe_status"])
        self.assertEqual(caps["session_epoch"], 7)

    def test_capabilities_returns_none_on_older_build(self):
        probe = Probe(None)
        with patch.object(probe, "call", side_effect=PineRejected("unsupported")):
            self.assertIsNone(probe.capabilities())

    def test_spu2_status_decodes_overflow_and_discontinuity_wire_fields(self):
        probe = Probe(None)
        # <H4BH2Q11I = 68 bytes
        overflow_payload = struct.pack(
            "<H4BH2Q11I",
            1, 0, 1, 2, 0x01, 0,
            9, 51,
            4, 6, 1, 262144, 262144, 1000, 263144, 263144, 263194, 12, 3,
        )
        with patch.object(probe, "call", return_value=overflow_payload) as call:
            st = probe.spu2_status()
        call.assert_called_once_with(0xAB)
        self.assertEqual(st["version"], 1)
        self.assertEqual(st["active_tap"], "off")
        self.assertEqual(st["last_tap"], "final")
        self.assertEqual(st["stop_reason"], "overflow")
        self.assertTrue(st["counting_loss"])
        self.assertFalse(st["is_mix_trace"])
        self.assertFalse(st["has_unobserved_tick_gap"])
        self.assertEqual(st["session_epoch"], 9)
        self.assertEqual(st["observed_lost_frames"], 51)
        self.assertEqual(st["spu2_epoch"], 4)
        self.assertEqual(st["reset_count"], 6)
        self.assertEqual(st["fault_count"], 1)
        self.assertEqual(st["buffered_frames"], 262144)
        self.assertEqual(st["capacity_frames"], 262144)
        self.assertEqual(st["first_tick"], 1000)
        self.assertEqual(st["next_tick"], 263144)
        self.assertEqual(st["fault_tick"], 263144)
        self.assertEqual(st["current_tick"], 263194)
        self.assertEqual(st["voice_event_count"], 12)
        self.assertEqual(st["lost_voice_events"], 3)

        disc_payload = struct.pack(
            "<H4BH2Q11I",
            1, 0, 4, 3, 0x07, 0,
            10, 5,
            5, 7, 1, 120, 262144, 100, 220, 500, 504, 0, 0,
        )
        with patch.object(probe, "call", return_value=disc_payload):
            st2 = probe.spu2_status()
        self.assertEqual(st2["last_tap"], "mix-trace")
        self.assertEqual(st2["stop_reason"], "tick_discontinuity")
        self.assertTrue(st2["is_mix_trace"])
        self.assertTrue(st2["has_unobserved_tick_gap"])
        self.assertEqual(st2["observed_lost_frames"], 5)
        self.assertEqual(st2["next_tick"], 220)
        self.assertEqual(st2["fault_tick"], 500)

    def test_spu2_status_returns_none_on_older_build_and_rejects_bad_payload(self):
        probe = Probe(None)
        with patch.object(probe, "call", side_effect=PineRejected("unsupported")):
            self.assertIsNone(probe.spu2_status())
        with patch.object(probe, "call", return_value=b"\x00" * 10):
            with self.assertRaises(ValueError):
                probe.spu2_status()
        bad_ver = struct.pack("<H4BH2Q11I", 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0)
        with patch.object(probe, "call", return_value=bad_ver):
            with self.assertRaises(ValueError):
                probe.spu2_status()

    def test_legacy_read_pcm_wire_format_preserved(self):
        probe = Probe(None)
        pcm_bytes = struct.pack("<4h", 10, -10, 20, -20)
        ok_reply = struct.pack("<3I", 1000, 2, 0) + pcm_bytes
        with patch.object(probe, "_capture_call", return_value=ok_reply):
            tick, count, raw = probe.read_pcm()
        self.assertEqual((tick, count, raw), (1000, 2, pcm_bytes))

        fault_reply = struct.pack("<3I", 1000, 2, 1) + pcm_bytes
        with patch.object(probe, "_capture_call", return_value=fault_reply):
            with self.assertRaisesRegex(RuntimeError, "overflow or timeline discontinuity"):
                probe.read_pcm()


class FakeSock:
    def __init__(self, reply_bytes, timeout=2.0):
        self._buf = bytearray(reply_bytes)
        self.timeout = timeout
        self.timeout_history = [timeout]
        self.sent = bytearray()

    def sendall(self, data):
        self.sent.extend(data)

    def recv(self, size):
        if not self._buf:
            return b""
        chunk = bytes(self._buf[:size])
        del self._buf[:size]
        return chunk

    def gettimeout(self):
        return self.timeout

    def settimeout(self, value):
        self.timeout = value
        self.timeout_history.append(value)


class Phase1ProtocolTests(unittest.TestCase):
    def test_reply_cap_matches_server_2mb(self):
        for payload_len in (600000 - 5, 2000000 - 5):
            total = 5 + payload_len
            sock = FakeSock(struct.pack("<IB", total, 0) + (b"\x5a" * payload_len))
            data = Probe(sock).call(0xB0)
            self.assertEqual(len(data), payload_len)

        over_sock = FakeSock(struct.pack("<IB", 2000001, 0))
        with self.assertRaises(ValueError):
            Probe(over_sock).call(0xB0)

    def test_open_socket_and_slow_opcode_timeouts(self):
        fake_conn = MagicMock()
        with patch("probe.os.name", "nt"), patch("probe.socket.create_connection", return_value=fake_conn) as conn:
            sock = probe_mod.open_socket(28011, timeout=7.5)
        self.assertIs(sock, fake_conn)
        conn.assert_called_once_with(("127.0.0.1", 28011), timeout=7.5)

        for op, expected_timeout in ((0x95, 10.0), (0xA8, 8.0), (0xA9, 8.0), (0xAE, 20.0), (0xAF, 20.0), (0xB2, 35.0)):
            sock = FakeSock(struct.pack("<IB", 5, 0), timeout=2.0)
            Probe(sock).call(op)
            self.assertEqual(sock.timeout_history, [2.0, expected_timeout, 2.0])

        # Timeout must still restore before auto-0xAC runs when the server rejects the opcode.
        err_sock = FakeSock(struct.pack("<IB", 5, 0xFF), timeout=2.0)
        with self.assertRaises(PineRejected):
            Probe(err_sock).call(0xAE)
        self.assertEqual(err_sock.timeout_history, [2.0, 20.0, 2.0])

    def test_new_opcodes_0xac_to_0xb1_wire_roundtrip(self):
        p = Probe(None)

        err_msg = b"bad address"
        err_reply = struct.pack("<HBBQ H".replace(" ", ""), 1, 0xB0, 0, 12, len(err_msg)) + err_msg
        with patch.object(p, "call", return_value=err_reply) as call:
            detail = p.last_error(clear=True)
        call.assert_called_once_with(0xAC, b"\x01")
        self.assertEqual(detail["error_code"], 1)
        self.assertEqual(detail["error_name"], "InvalidArg")
        self.assertEqual(detail["failed_opcode"], 0xB0)
        self.assertEqual(detail["session_epoch"], 12)
        self.assertEqual(detail["message"], "bad address")

        with patch.object(p, "call", return_value=struct.pack("<BBHf", 1, 1, 0, 2.5)) as call:
            sp = p.set_speed_mode("turbo", scalar=2.5)
        call.assert_called_once_with(0xAD, struct.pack("<BBf", 1, 1, 2.5))
        self.assertEqual(sp["active_mode"], "turbo")
        self.assertTrue(sp["changed"])
        self.assertAlmostEqual(sp["active_target_speed"], 2.5, places=4)

        with patch.object(p, "call", return_value=struct.pack("<BBHiQQ", 0, 1, 0, 2, 4096, 9)) as call:
            sv = p.save_state_sync(slot=2, backup=True)
        call.assert_called_once_with(0xAE, struct.pack("<BBiH", 0, 1, 2, 0))
        self.assertEqual((sv["slot"], sv["file_size_bytes"], sv["session_epoch"]), (2, 4096, 9))

        with patch.object(p, "call", return_value=struct.pack("<BBHiQ", 1, 0, 0, -1, 10)) as call:
            ld = p.load_state_sync(path="snap.p2s")
        call.assert_called_once_with(0xAF, struct.pack("<BBiH", 1, 0, 0, 8) + b"snap.p2s")
        self.assertEqual((ld["target_kind"], ld["session_epoch"]), (1, 10))

        with patch.object(p, "call", return_value=struct.pack("<BII", 0, 0x100, 4) + b"abcd") as call:
            mem = p.read_memory_bulk("ee", 0x100, 4)
        call.assert_called_once_with(0xB0, struct.pack("<BII", 0, 0x100, 4))
        self.assertEqual(mem, b"abcd")

        with patch.object(p, "call", return_value=struct.pack("<BBHII", 1, 1, 0, 0x200, 3)) as call:
            wr = p.write_memory_bulk("iop", 0x200, b"xyz", clear_icache=True)
        call.assert_called_once_with(0xB1, struct.pack("<BBHII", 1, 1, 0, 0x200, 3) + b"xyz")
        self.assertEqual(wr["size"], 3)

        # call_with_error_detail only queries 0xAC for probe opcodes (>= 0x80) and checks failed_opcode.
        with patch.object(p, "call", side_effect=[PineRejected("fail"), err_reply]) as call:
            with self.assertRaisesRegex(PineRejected, "InvalidArg.*bad address"):
                p.call_with_error_detail(0xB0, struct.pack("<BII", 0, 0xFFFFFFFF, 4))
        self.assertEqual(call.call_args_list[1], unittest.mock.call(0xAC, b"\x00"))

        with patch.object(p, "call", side_effect=PineRejected("std fail")) as call:
            with self.assertRaises(PineRejected):
                p.call_with_error_detail(0x02, b"\x00\x00\x00\x00")
        self.assertEqual(call.call_count, 1)

        stale_reply = struct.pack("<HBBQH", 1, 0x99, 0, 12, 5) + b"stale"
        with patch.object(p, "call", side_effect=[PineRejected("fail"), stale_reply]):
            with self.assertRaises(PineRejected) as ctx:
                p.call_with_error_detail(0xB0, b"")
        self.assertNotIn("stale", str(ctx.exception))

    def test_uncovered_agent_opcodes_0x90_to_0xaa_helpers(self):
        p = Probe(None)
        with patch.object(p, "call", return_value=b"") as call:
            p.write_ee_code32(0x100000, 0x12345678)
        call.assert_called_once_with(0x90, struct.pack("<2I", 0x100000, 0x12345678))

        with patch.object(p, "call", return_value=struct.pack("<BIIIII", 1, 10, 2, 5, 3, 4)) as call:
            st = p.set_pad_schedule(0, 1, 0x200000, 3, [(0, 0xFFFF, 127, 127, 127, 127)])
        call.assert_called_once_with(0x91, struct.pack("<BBIIH", 0, 1, 0x200000, 3, 1) + struct.pack("<IHBBBB", 0, 0xFFFF, 127, 127, 127, 127))
        self.assertEqual(st["run_id"], 3)

        with patch.object(p, "call", return_value=struct.pack("<BIIIII", 1, 10, 2, 5, 3, 4)) as call:
            self.assertEqual(p.read_pad_schedule_status(0)["vsync_count"], 4)
        call.assert_called_once_with(0x92, b"\x00")

        with patch.object(p, "call", return_value=struct.pack("<BI", 1, 7)) as call:
            self.assertEqual(p.set_gs_prim_tap(True, 0x7F, 0, 128)["frame_seq"], 7)
        call.assert_called_once_with(0x93, struct.pack("<BBBH", 1, 0x7F, 0, 128))

        with patch.object(p, "call", return_value=struct.pack("<HIIHHIIII", 2, 7, 11, 640, 448, 0, 0, 0, 0) + struct.pack("<I", 0)) as call:
            self.assertEqual(p.read_gs_prim_frame()["frame_seq"], 7)
        call.assert_called_once_with(0x94)

        png_bytes = b"\x89PNG\r\n\x1a\n"
        with patch.object(p, "call", return_value=struct.pack("<HHI", 64, 32, len(png_bytes)) + png_bytes) as call:
            cap = p.capture_gs_frame(64, 32, flags=1)
        call.assert_called_once_with(0x95, struct.pack("<HHB", 64, 32, 1))
        self.assertEqual(cap["png"], png_bytes)

        with patch.object(p, "call", return_value=b"\x01\x01") as call:
            self.assertEqual(p.set_paused(True), {"paused": True, "changed": True})
        call.assert_called_once_with(0x98, b"\x01")

        clock_reply = struct.pack("<QBBHQIIII", 5, 1, 0, 0, 123456, 789, 10, 11, 48000)
        with patch.object(p, "call", return_value=clock_reply) as call:
            clk = p.clock()
        call.assert_called_once_with(0x9A)
        self.assertEqual((clk["session_epoch"], clk["ee_cycles"], clk["spu2_sample_rate"]), (5, 123456, 48000))

        with patch.object(p, "call", return_value=struct.pack("<BBHII", 0, 1, 0, 99, 4096)) as call:
            w = p.set_memory_watch(0, 1, 0, 4, 0x100000, 0, 0, 0xFFFFFFFF, 0, 1, 0)
        call.assert_called_once_with(0x9B, struct.pack("<BBBBIIIIHBB", 0, 1, 0, 4, 0x100000, 0, 0, 0xFFFFFFFF, 0, 1, 0))
        self.assertEqual(w["initial_value"], 99)

        watch_hdr = struct.pack("<Q6IBBH", 5, 0, 0, 0, 0, 0, 0, 1, 0, 0)
        with patch.object(p, "call", return_value=watch_hdr) as call:
            self.assertEqual(p.read_watch_events(16, flags=1)["active_count"], 1)
        call.assert_called_once_with(0x9C, struct.pack("<HBB", 16, 1, 0))

        with patch.object(p, "call", return_value=struct.pack("<BBH", 0, 0, 0)) as call:
            self.assertEqual(p.reset_memory_watches(1)["active_watches"], 0)
        call.assert_called_once_with(0x9D, b"\x01")

        ve_hdr = struct.pack("<Q6I", 5, 2, 0, 0, 0, 1, 0)
        with patch.object(p, "call", return_value=ve_hdr) as call:
            self.assertEqual(p.read_voice_events_ex(0, 8)["spu2_epoch"], 2)
        call.assert_called_once_with(0x9E, struct.pack("<2I", 0, 8))

        mt_hdr = struct.pack("<Q4I", 5, 3, 100, 0, 0)
        with patch.object(p, "call", return_value=mt_hdr) as call:
            self.assertEqual(p.read_mix_trace_ex(3, 8)["first_tick"], 100)
        call.assert_called_once_with(0x9F, struct.pack("<2I", 3, 8))

        with patch.object(p, "call", return_value=struct.pack("<BBHI", 0, 1, 0, 1024)) as call:
            self.assertEqual(p.set_exec_tap(0, 1, 0, 0x100000, 16)["ring_capacity"], 1024)
        call.assert_called_once_with(0xA0, struct.pack("<BBHII", 0, 1, 0, 0x100000, 16))

        et_hdr = struct.pack("<Q6IBBH", 5, 0, 0, 0, 0, 0, 0, 1, 0, 0)
        with patch.object(p, "call", return_value=et_hdr) as call:
            self.assertEqual(p.read_exec_trace(8, flags=1)["active_count"], 1)
        call.assert_called_once_with(0xA1, struct.pack("<HBB", 8, 1, 0))

        with patch.object(p, "call", return_value=struct.pack("<BBH", 0, 0, 0)) as call:
            self.assertEqual(p.reset_exec_taps(1)["active_count"], 0)
        call.assert_called_once_with(0xA2, b"\x01")

        with patch.object(p, "call", return_value=struct.pack("<BBHI", 0, 1, 0, 1024)) as call:
            self.assertEqual(p.set_hw_watchpoint(0, 1, 2, 0, 0x100000, 0x100004, 8)["ring_capacity"], 1024)
        call.assert_called_once_with(0xA3, struct.pack("<BBBBIII", 0, 1, 2, 0, 0x100000, 0x100004, 8))

        with patch.object(p, "call", return_value=et_hdr) as call:
            self.assertEqual(p.read_hw_watch_events(8, flags=1)["active_count"], 1)
        call.assert_called_once_with(0xA4, struct.pack("<HBB", 8, 1, 0))

        with patch.object(p, "call", return_value=struct.pack("<BBH", 0, 0, 0)) as call:
            self.assertEqual(p.reset_hw_watchpoints(1)["active_count"], 0)
        call.assert_called_once_with(0xA5, b"\x01")

        with patch.object(p, "call", return_value=struct.pack("<BIHH", 1, 9, 4, 8)) as call:
            self.assertEqual(p.set_gs_prim_ring(True, 4, False, [(0x100000, 8)])["total_bytes"], 8)
        call.assert_called_once_with(0xA6, struct.pack("<BHBB", 1, 4, 0, 1) + struct.pack("<IH", 0x100000, 8))

        ring_hdr = struct.pack("<HIIHHIIIII", 2, 9, 10, 640, 448, 0, 0, 0, 0, 0) + struct.pack("<IIQH", 2, 0, 99, 0)
        with patch.object(p, "call", return_value=ring_hdr) as call:
            self.assertEqual(p.read_gs_prim_ring_frame()["buffered_remaining"], 2)
        call.assert_called_once_with(0xA7)

        with patch.object(p, "call", return_value=struct.pack("<BI", 3, 2048)) as call:
            self.assertEqual(p.save_ram_snapshot(3)["byte_size"], 2048)
        call.assert_called_once_with(0xA8, b"\x03")

        with patch.object(p, "call", return_value=struct.pack("<BI", 3, 2048)) as call:
            self.assertEqual(p.load_ram_snapshot(3)["slot_id"], 3)
        call.assert_called_once_with(0xA9, b"\x03")

        with patch.object(p, "call", return_value=b"\x02") as call:
            self.assertEqual(p.clear_ram_snapshots(3), 2)
        call.assert_called_once_with(0xAA, b"\x03")

    def test_protocol_schema_matches_pine_h_and_probe_py(self):
        repo_root = Path(__file__).resolve().parents[2]
        schema = probe_mod.load_protocol_schema()
        pine_h = (repo_root / "pcsx2" / "PINE.h").read_text(encoding="utf-8")
        pine_cpp = (repo_root / "pcsx2" / "PINE.cpp").read_text(encoding="utf-8")

        # Parse ProbeOpcode enum from PINE.h
        op_block = re.search(r"enum class ProbeOpcode\s*:\s*u8\s*\{(.*?)\};", pine_h, re.S)
        self.assertIsNotNone(op_block)
        cpp_ops = {
            int(val, 16): name
            for name, val in re.findall(r"(\w+)\s*=\s*(0x[0-9a-fA-F]+)\s*,", op_block.group(1))
        }
        schema_ops = {int(k, 16): v for k, v in schema["opcodes"].items()}
        self.assertEqual(set(schema_ops.keys()), set(cpp_ops.keys()))
        self.assertEqual(set(schema_ops.keys()), set(range(0x80, 0xB4)))
        for code, name in cpp_ops.items():
            entry = schema_ops[code]
            self.assertEqual(entry["name"], name)
            if entry["agent_facing"]:
                helper = entry.get("python_helper")
                self.assertTrue(helper, f"Missing python_helper for agent opcode 0x{code:02x}")
                self.assertTrue(callable(getattr(Probe, helper, None)), f"Probe.{helper} missing")
                self.assertTrue(entry.get("cli_command"), f"Missing cli_command for agent opcode 0x{code:02x}")
        for required_key in ("record_layouts", "enums"):
            self.assertIn(required_key, schema)
            self.assertTrue(schema[required_key])
        for code in (0x8C, 0x93, 0x94, 0x95, 0xA6, 0xA7, 0x88, 0x9E, 0xAB, 0xB2):
            self.assertTrue(schema_ops[code].get("notes"), f"Missing notes for 0x{code:02X}")

        # Parse ProbeFeatureFlag enum from PINE.h
        flag_block = re.search(r"enum ProbeFeatureFlag\s*:\s*u64\s*\{(.*?)\};", pine_h, re.S)
        self.assertIsNotNone(flag_block)
        cpp_flags = {
            name: int(shift)
            for name, shift in re.findall(r"(CAP_\w+)\s*=\s*1ULL\s*<<\s*(\d+)\s*,", flag_block.group(1))
        }
        self.assertEqual(schema["feature_flags"], cpp_flags)

        # Parse ProbeErrorCode enum from PINE.h
        err_block = re.search(r"enum class ProbeErrorCode\s*:\s*u16\s*\{(.*?)\};", pine_h, re.S)
        self.assertIsNotNone(err_block)
        cpp_errs = {
            name: int(val)
            for name, val in re.findall(r"(\w+)\s*=\s*(\d+)\s*,", err_block.group(1))
        }
        self.assertEqual(schema["error_codes"], cpp_errs)

        # Check exact limits against PINE.h constants.
        lim = schema["limits"]
        for schema_key, cpp_name in (
            ("MAX_IPC_SIZE", "kMaxIpcSize"),
            ("MAX_IPC_RETURN_SIZE", "kMaxIpcReturnSize"),
        ):
            m = re.search(rf"{cpp_name}\s*=\s*(\d+)u?\s*;", pine_h)
            self.assertIsNotNone(m, cpp_name)
            self.assertEqual(lim[schema_key], int(m.group(1)))
        self.assertEqual(lim["MAX_BULK_WRITE_BYTES"], lim["MAX_IPC_SIZE"] - 17)
        self.assertEqual(lim["MAX_BULK_READ_BYTES"], lim["MAX_IPC_RETURN_SIZE"] - 64)

        # Verify unconditionally read-only classification matches IsReadOnlyProbeOpcode in PINE.cpp.
        ro_match = re.search(r"bool IsReadOnlyProbeOpcode\(ProbeOpcode op\)\s*\{(.*?)\n\t\}", pine_cpp, re.S)
        self.assertIsNotNone(ro_match)
        cpp_ro_names = set(re.findall(r"ProbeOpcode::(\w+)", ro_match.group(1)))
        schema_ro_names = {v["name"] for v in schema_ops.values() if v["read_only"] is True}
        self.assertEqual(schema_ro_names, cpp_ro_names)

        # Verify schema JSON file exists next to probe.py and matches loader output.
        schema_file = Path(probe_mod.__file__).resolve().parent / "protocol_schema.json"
        self.assertEqual(json.loads(schema_file.read_text(encoding="utf-8")), schema)

        # Verify recommended_timeout_s matches probe.py SLOW_OPCODE_TIMEOUTS 1:1.
        schema_timeouts = {
            code: entry["recommended_timeout_s"]
            for code, entry in schema_ops.items()
            if "recommended_timeout_s" in entry
        }
        self.assertEqual(schema_timeouts, probe_mod.SLOW_OPCODE_TIMEOUTS)

        # Verify conditional read_only_when matches IsReadOnlyProbeCommand in PINE.cpp.
        cond_match = re.search(r"bool IsReadOnlyProbeCommand\(std::span<const u8> command\)\s*\{(.*?)\n\t\}", pine_cpp, re.S)
        self.assertIsNotNone(cond_match)
        cpp_cond_names = set(re.findall(r"ProbeOpcode::(\w+)", cond_match.group(1)))
        schema_cond_names = {v["name"] for v in schema_ops.values() if "read_only_when" in v}
        self.assertEqual(schema_cond_names, cpp_cond_names)

        # Verify key wire reply format tokens match probe.py's actual unpack structs.
        probe_src = (Path(probe_mod.__file__).resolve()).read_text(encoding="utf-8")
        expected_formats = {
            0x91: ("set_pad_schedule", "<BIIIII"),
            0x92: ("read_pad_schedule_status", "<BIIIII"),
            0x94: ("read_gs_prim_frame", "<HIIHHIIIII"),
            0x99: ("capabilities", "<IBBHQQQ"),
            0x9A: ("clock", "<QBBHQIIII"),
            0x9C: ("read_watch_events", "<Q6IBBH"),
            0x9E: ("read_voice_events_ex", "<Q6I"),
            0x9F: ("read_mix_trace_ex", "<Q4I"),
            0xA1: ("read_exec_trace", "<Q6IBBH"),
            0xA4: ("read_hw_watch_events", "<Q6IBBH"),
            0xA7: ("read_gs_prim_ring_frame", "<HIIHHIIIII"),
            0xAB: ("spu2_status", "<H4BH2Q11I"),
            0xAC: ("last_error", "<HBBQH"),
            0xAD: ("set_speed_mode", "<BBHf"),
            0xAE: ("save_state_sync", "<BBHiQQ"),
            0xAF: ("load_state_sync", "<BBHiQ"),
            0xB0: ("read_memory_bulk", "<BII"),
            0xB1: ("write_memory_bulk", "<BBHII"),
            0xB2: ("frame_advance", "<BBHIIQ"),
            0xB3: ("game_info", "<QIIHHHH"),
        }
        for op_code, (method_name, want_fmt) in expected_formats.items():
            reply_spec = schema_ops[op_code]["reply"]
            first_tok = reply_spec.split()[0]
            self.assertEqual(first_tok, want_fmt, f"schema reply format drift for 0x{op_code:02X}")
            method_match = re.search(rf"def {method_name}\(.*?(?=\n    def |\ndef )", probe_src, re.S)
            self.assertIsNotNone(method_match, method_name)
            body = method_match.group(0)
            if want_fmt not in body:
                # Module-level named struct constant (CAPABILITIES, SPU2_STATUS, LAST_ERROR).
                const_match = re.search(rf'struct\.Struct\("{re.escape(want_fmt)}"\)', probe_src)
                self.assertIsNotNone(const_match, f"{method_name} missing format {want_fmt}")

    def test_cli_save_load_sync_slot_does_not_collide_with_pine_slot(self):
        with patch("sys.argv", ["probe.py", "save-sync", "--slot", "1"]), \
                patch("probe.open_socket", return_value=MagicMock()) as sock_fn, \
                patch.object(Probe, "save_state_sync", return_value={}) as save_fn, \
                patch("builtins.print"):
            main()
        sock_fn.assert_called_once_with(28011, None, timeout=2.0)
        save_fn.assert_called_once_with(slot=1, path=None, backup=False)

        with patch("sys.argv", ["probe.py", "--slot", "28012", "save-sync", "--path", "foo.p2s"]), \
                patch("probe.open_socket", return_value=MagicMock()) as sock_fn, \
                patch.object(Probe, "save_state_sync", return_value={}) as save_fn, \
                patch("builtins.print"):
            main()
        sock_fn.assert_called_once_with(28012, None, timeout=2.0)
        save_fn.assert_called_once_with(slot=None, path="foo.p2s", backup=False)

        with patch("sys.argv", ["probe.py", "--slot", "28012", "load-sync", "--slot", "3", "--backup"]), \
                patch("probe.open_socket", return_value=MagicMock()) as sock_fn, \
                patch.object(Probe, "load_state_sync", return_value={}) as load_fn, \
                patch("builtins.print"):
            main()
        sock_fn.assert_called_once_with(28012, None, timeout=2.0)
        load_fn.assert_called_once_with(slot=3, path=None, backup=True)

    def test_read_gs_prim_ring_frame_with_prims_and_ram_blob(self):
        p = Probe(None)
        # One primitive with 2 vertices = 80 + 2*24 = 128 bytes; ram_blob = 4 bytes.
        prim = struct.pack("<IBBH", 7, 3, 1, 2) + (b"\x00" * 72) + (b"\x11" * 48)
        ram_blob = b"\xDE\xAD\xBE\xEF"
        payload = (
            struct.pack("<HIIHHIIIII", 2, 9, 10, 640, 448, 0, 1, 1, 0, 0)
            + prim
            + struct.pack("<IIQH", 2, 1, 0x123456789ABCDEF0, len(ram_blob))
            + ram_blob
        )
        with patch.object(p, "call", return_value=payload):
            res = p.read_gs_prim_ring_frame()
        self.assertEqual(res["returned_prims"], 1)
        self.assertEqual(res["buffered_remaining"], 2)
        self.assertEqual(res["ring_dropped_frames"], 1)
        self.assertEqual(res["ee_cycle"], 0x123456789ABCDEF0)
        self.assertEqual(res["ram_len"], 4)
        self.assertEqual(res["ram_blob"], ram_blob)
        self.assertEqual(res["raw_prims"], prim)

        # Truncated ram_blob must fail closed instead of slicing garbage.
        with patch.object(p, "call", return_value=payload[:-1]):
            with self.assertRaises(ValueError):
                p.read_gs_prim_ring_frame()


class Phase2AProtocolTests(unittest.TestCase):
    def test_pad_schedule_matches_pad_h_21_bytes(self):
        repo_root = Path(__file__).resolve().parents[2]
        pad_h = (repo_root / "pcsx2" / "SIO" / "Pad" / "Pad.h").read_text(encoding="utf-8")
        m = re.search(r"struct\s+ProbePadTickScheduleResult\s*\{(.*?)\};", pad_h, re.S)
        self.assertIsNotNone(m)
        type_map = {"u8": "B", "u16": "H", "u32": "I", "u64": "Q", "s32": "i", "s64": "q"}
        fields = re.findall(r"\b(u8|u16|u32|u64|s32|s64)\s+\w+\s*;", m.group(1))
        derived_fmt = "<" + "".join(type_map[t] for t in fields)
        self.assertEqual(derived_fmt, "<BIIIII")
        self.assertEqual(struct.calcsize(derived_fmt), 21)
        schema = probe_mod.load_protocol_schema()
        self.assertEqual(schema["opcodes"]["0x91"]["reply"].split()[0], derived_fmt)
        self.assertEqual(schema["opcodes"]["0x92"]["reply"].split()[0], derived_fmt)

    def test_phase2a_opcodes_0xb2_0xb3_roundtrip_and_timeouts(self):
        p = Probe(None)
        adv_reply = struct.pack("<BBHIIQ", 1, 0, 3, 42, 17, 9)
        with patch.object(p, "call", return_value=adv_reply) as call:
            adv = p.frame_advance(5, stop_on_non_empty_draw=True)
        call.assert_called_once_with(0xB2, struct.pack("<HBB", 5, 1, 0))
        self.assertEqual(adv, {
            "stop_reason": 1,
            "stop_reason_name": "non_empty_draw",
            "frames_elapsed": 3,
            "vsync_frame": 42,
            "latest_frame_seq": 17,
            "session_epoch": 9,
        })

        serial, version, title, elf = b"TEST-00001", b"1.00", b"Sample Title", b"cdrom0:\\BOOT.ELF"
        gi_reply = struct.pack("<QIIHHHH", 9, 0x11223344, 0x55667788, len(serial), len(version), len(title), len(elf)) + serial + version + title + elf
        with patch.object(p, "call", return_value=gi_reply) as call:
            gi = p.game_info()
        call.assert_called_once_with(0xB3)
        self.assertEqual(gi, {
            "session_epoch": 9,
            "disc_crc": 0x11223344,
            "current_crc": 0x55667788,
            "serial": "TEST-00001",
            "version": "1.00",
            "title": "Sample Title",
            "elf_path": "cdrom0:\\BOOT.ELF",
        })
        self.assertEqual(probe_mod.SLOW_OPCODE_TIMEOUTS[0x95], 10.0)
        self.assertEqual(probe_mod.SLOW_OPCODE_TIMEOUTS[0xB2], 35.0)

        # Capabilities decodes all feature flags bits 0..19.
        caps_payload = struct.pack("<IBBHQQQ", 1, 0x80, 0xB3, 0, (1 << 52) - 1, (1 << 20) - 1, 12)
        with patch.object(p, "call", return_value=caps_payload):
            caps = p.capabilities()
        schema_flags = probe_mod.load_protocol_schema()["feature_flags"]
        self.assertEqual(len(schema_flags), 20)
        for flag_name in schema_flags:
            key = "has_" + flag_name.removeprefix("CAP_").lower()
            self.assertTrue(caps[key], f"Missing or false capability flag {key}")

    def test_call_auto_attaches_0xac_without_recursion(self):
        msg = b"mode=1 requires zero duration"
        err_detail_payload = struct.pack("<HBBQH", 1, 0x8C, 0, 5, len(msg)) + msg
        # First reply: 0x8C fails; second reply: auto-0xAC succeeds.
        sock = FakeSock(struct.pack("<IB", 5, 0xFF) + struct.pack("<IB", 5 + len(err_detail_payload), 0) + err_detail_payload, timeout=2.0)
        p = Probe(sock)
        with self.assertRaises(PineRejected) as ctx:
            p.call(0x8C, b"\x00" * 20)
        self.assertIsNotNone(ctx.exception.error_detail)
        self.assertEqual(ctx.exception.error_detail["error_name"], "InvalidArg")
        self.assertIn("mode=1", str(ctx.exception))
        # Ensure timeout was restored BEFORE the 0xAC follow-up and call_with_error_detail does not re-query.
        slow_sock = FakeSock(struct.pack("<IB", 5, 0xFF) + struct.pack("<IB", 5 + len(err_detail_payload), 0) + err_detail_payload, timeout=2.0)
        observed_timeouts = []
        orig_sendall = slow_sock.sendall
        def spy_sendall(data):
            observed_timeouts.append((data[4], slow_sock.timeout))
            orig_sendall(data)
        slow_sock.sendall = spy_sendall
        p2 = Probe(slow_sock)
        with patch.object(p2, "last_error", wraps=p2.last_error) as le_spy:
            with self.assertRaises(PineRejected) as ctx2:
                p2.call_with_error_detail(0xB2, struct.pack("<HBB", 1, 0, 0))
        self.assertEqual(observed_timeouts[0], (0xB2, 35.0))
        self.assertEqual(observed_timeouts[1], (0xAC, 2.0))
        self.assertEqual(le_spy.call_count, 1)
        self.assertIsNone(ctx2.exception.error_detail)  # failed_opcode was 0x8C != 0xB2

        # 0x99 and 0xAC must NEVER trigger auto-0xAC.
        for skip_op in (0x99, 0xAC):
            s = FakeSock(struct.pack("<IB", 5, 0xFF), timeout=2.0)
            p3 = Probe(s)
            with patch.object(p3, "last_error") as le:
                with self.assertRaises(PineRejected):
                    p3.call_with_error_detail(skip_op)
                le.assert_not_called()

    def test_decoded_prims_and_event_records_preserve_raw_bytes(self):
        p = Probe(None)
        prim_hdr = struct.pack("<IBBH8Q2I", 7, 3, 1, 1, 10, 11, 12, 13, 14, 15, 16, 17, 100, 200)
        vert = struct.pack("<ffIff4B", 1.5, 2.5, 99, 0.25, 0.75, 10, 20, 30, 40)
        raw_prim = prim_hdr + vert
        frame_reply = struct.pack("<HIIHHIIIII", 2, 12, 34, 640, 448, 0, 1, 1, 0, 0) + raw_prim
        with patch.object(p, "call", return_value=frame_reply):
            fr = p.read_gs_prim_frame()
        self.assertEqual(fr["raw_prims"], raw_prim)
        self.assertEqual(len(fr["prims"]), 1)
        self.assertEqual(fr["prims"][0]["draw_order"], 7)
        self.assertEqual(fr["prims"][0]["vertices"][0]["a"], 40)

        w_rec = struct.pack("<3Q5IBBH2I", 1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 10, 20)
        with patch.object(p, "call", return_value=struct.pack("<Q6IBBH", 1, 1, 0, 1, 0, 0, 0, 1, 0, 0) + w_rec):
            wr = p.read_watch_events()
        self.assertEqual(wr["raw_events"], w_rec)
        self.assertEqual(wr["events"][0]["new_val"], 20)

        et_rec = struct.pack("<2Q2IBBH12I", 1, 2, 3, 4, 5, 6, 0, 0x100, 0x200, 0x300, 1, 2, 3, 4, 5, 6, 7, 8, 9)
        with patch.object(p, "call", return_value=struct.pack("<Q6IBBH", 1, 1, 0, 1, 0, 0, 0, 1, 0, 0) + et_rec):
            er = p.read_exec_trace()
        self.assertEqual(er["raw_events"], et_rec)
        self.assertEqual(er["events"][0]["pc"], 0x100)
        self.assertEqual(er["events"][0]["f12_bits"], 9)

        hw_rec = struct.pack("<2Q2I4B5I", 1, 2, 3, 4, 5, 4, 3, 0, 0x104, 0x204, 0x304, 11, 22)
        with patch.object(p, "call", return_value=struct.pack("<Q6IBBH", 1, 1, 0, 1, 0, 0, 0, 1, 0, 0) + hw_rec):
            hr = p.read_hw_watch_events()
        self.assertEqual(hr["raw_events"], hw_rec)
        self.assertEqual(hr["events"][0]["access_addr"], 0x304)
        self.assertEqual(hr["events"][0]["new_val"], 22)

    def test_mem_read_cli_out_auto_chunks_and_bulk_stays_single_request(self):
        import tempfile
        chunk_max = probe_mod.MAX_BULK_READ_BYTES
        total = chunk_max + 17
        p = Probe(None)
        with patch.object(p, "call", return_value=struct.pack("<BII", 0, 0, 4) + b"1234") as call:
            self.assertEqual(p.read_memory_bulk("ee", 0, 4), b"1234")
        self.assertEqual(call.call_count, 1)

        with tempfile.TemporaryDirectory() as td:
            out_path = Path(td) / "dump.bin"
            calls = []
            def fake_bulk(dom, addr, sz):
                calls.append((dom, addr, sz))
                return b"\xAB" * sz
            with patch("sys.argv", ["probe.py", "mem-read", "ee", "0x100", str(total), "--out", str(out_path)]), \
                    patch("probe.open_socket", return_value=MagicMock()), \
                    patch.object(Probe, "read_memory_bulk", side_effect=fake_bulk), \
                    patch("builtins.print"):
                main()
            self.assertEqual(calls, [("ee", 0x100, chunk_max), ("ee", 0x100 + chunk_max, 17)])
            self.assertEqual(out_path.stat().st_size, total)

            bad_out = Path(td) / "bad.bin"
            for bad_size in ("0", "-4"):
                with patch("sys.argv", ["probe.py", "mem-read", "ee", "0x100", bad_size, "--out", str(bad_out)]), \
                        patch("probe.open_socket", return_value=MagicMock()), \
                        self.assertRaises(SystemExit) as sys_ex:
                    main()
                self.assertEqual(sys_ex.exception.code, 2)
                self.assertFalse(bad_out.exists())

    def test_windows_socket_flag_errors_explicitly(self):
        with patch("probe.os.name", "nt"):
            with self.assertRaisesRegex(ValueError, "--socket"):
                probe_mod.open_socket(28011, socket_path="/tmp/pcsx2.sock")

    def test_cli_exposes_all_agent_facing_opcodes(self):
        schema = probe_mod.load_protocol_schema()
        parser = probe_mod.build_arg_parser()
        subparsers_actions = [a for a in parser._actions if a.__class__.__name__ == "_SubParsersAction"]
        self.assertEqual(len(subparsers_actions), 1)
        cli_names = set(subparsers_actions[0].choices.keys())
        for hex_op, entry in schema["opcodes"].items():
            if entry["agent_facing"]:
                cmd = entry.get("cli_command")
                self.assertIn(cmd, cli_names, f"Missing CLI subcommand '{cmd}' for {hex_op} {entry['name']}")


if __name__ == "__main__":
    unittest.main()
