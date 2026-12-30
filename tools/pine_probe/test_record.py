# SPDX-License-Identifier: GPL-3.0+

import hashlib
import io
from itertools import count
import struct
import unittest
from unittest.mock import MagicMock, patch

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


if __name__ == "__main__":
    unittest.main()
