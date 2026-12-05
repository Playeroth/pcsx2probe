# SPDX-License-Identifier: GPL-3.0+

import hashlib
import io
from itertools import count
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


if __name__ == "__main__":
    unittest.main()
