# SPDX-License-Identifier: GPL-3.0+

"""Capture a native probe trace using a JSON profile."""

import argparse
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time
import uuid

from probe import ALL_VOICES, open_socket, Probe

MIX_FRAME = struct.Struct("<12i")
MIX_STAGES = ("final", "core0-feed", "core0-dry", "core0-wet", "core1-dry", "core1-wet")
TICK_MASK = (1 << 32) - 1


@dataclass(frozen=True)
class Block:
    first_tick: int
    count: int
    data: bytes


class Spu2Mix:
    name = "spu2.mix"
    frame_bytes = MIX_FRAME.size
    tick_mask = TICK_MASK

    def __init__(self, probe, elf_crc):
        self.probe = probe
        self.elf_crc = elf_crc
        self.epoch = None

    def arm(self, input_mask):
        before = self.probe.snapshot()
        if before["tap"] or before["voice_mask"] != ALL_VOICES or before["reverb_returns"] != 3:
            raise RuntimeError("Capture requires an idle tap and default SPU2 routing")
        args = struct.pack("<I", self.elf_crc)
        if input_mask is not None and input_mask != 3:
            args += bytes([input_mask])
        schema, self.epoch, rate = struct.unpack("<3I", self.probe._capture_call(0x89, args))
        if schema != 1 or rate != before["rate"] or rate <= 0:
            self.stop()
            raise ValueError("Unexpected SPU2 mix schema or sample rate")
        self.rate = rate
        return {
            "source_schema": schema, "epoch": self.epoch, "ticks_per_second": rate,
            "tick_bits": 32, "clock": "SPU2 mixer tick", "encoding": "s32le",
            "active_elf_crc": f"{self.elf_crc:08X}", "input_mask": input_mask,
            "stereo_pairs": MIX_STAGES, "before": before,
        }

    def _read(self, count):
        args = struct.pack("<2I", self.epoch, count)
        data = self.probe._capture_call(0x8a, args)
        epoch, first_tick, frames, faults = struct.unpack_from("<4I", data)
        pcm = data[16:]
        if epoch != self.epoch or frames > count or len(pcm) != frames * self.frame_bytes:
            raise ValueError("Invalid SPU2 mix block")
        if faults:
            raise RuntimeError("SPU2 trace stopped after an overflow or timeline discontinuity")
        return Block(first_tick, frames, pcm)

    def drain(self):
        return self._read(2048)

    def stop(self):
        self._read(0)

    def events(self):
        events, lost = self.probe.read_voice_events()
        if lost:
            raise RuntimeError(f"SPU2 voice event log lost {lost} events")
        return [dict(event, tick=event["spu2_tick"], kind="key-on" if event["key_on"] else "key-off")
                for event in events]

    @staticmethod
    def matches(trigger, event):
        return event["kind"] == "key-on" and all(
            event[name] == value for name, value in trigger.items())


def duration(profile, key, default, low, high):
    value = profile.get(key, default)
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError(f"{key} must be a number from {low} to {high}")
    return value


def read_profile(path):
    profile = json.loads(path.read_text(encoding="utf-8"))
    required = {"schema", "source", "serial", "elf_crc", "action", "post_seconds"}
    optional = {"baseline", "pre_seconds", "trigger_timeout_seconds", "key_on", "disc_crc", "input_mask"}
    if not isinstance(profile, dict) or required - profile.keys() or profile.keys() - (required | optional):
        raise ValueError("Invalid capture profile fields")
    if type(profile["schema"]) is not int or profile["schema"] != 1 or profile["source"] != "spu2.mix":
        raise ValueError("Unsupported profile version or probe source")
    for field in ("serial", "elf_crc", "action"):
        if not isinstance(profile[field], str) or not profile[field].strip():
            raise ValueError(f"{field} must be a nonempty string")
    if "baseline" in profile and not isinstance(profile["baseline"], str):
        raise ValueError("baseline must describe how the scene was prepared")
    for field in ("elf_crc", "disc_crc"):
        if field in profile:
            crc = profile[field]
            if not isinstance(crc, str) or len(crc) != 8 or any(c not in "0123456789abcdefABCDEF" for c in crc):
                raise ValueError(f"{field} must contain eight hexadecimal digits")
    duration(profile, "pre_seconds", 0.5, 0, 60)
    duration(profile, "post_seconds", None, 0.001, 120)
    duration(profile, "trigger_timeout_seconds", 15, 1, 120)
    if "input_mask" in profile and (type(profile["input_mask"]) is not int or not 0 <= profile["input_mask"] <= 3):
        raise ValueError("input_mask must be an integer from 0 to 3")
    if "key_on" in profile:
        selector = profile["key_on"]
        limits = {"id": 47, "ssa": 0xfffff}
        if not isinstance(selector, dict) or any(
            key not in limits or type(value) is not int or not 0 <= value <= limits[key]
            for key, value in selector.items()
        ):
            raise ValueError("key_on must select a voice id and/or an SPU2 RAM word address")
    return profile


def identity(probe):
    fields = {"version": 0x08, "serial": 0x0c, "disc_crc": 0x0d}
    result = {}
    for name, opcode in fields.items():
        data = probe.call(opcode)
        if len(data) < 4 or struct.unpack_from("<I", data)[0] != len(data) - 4:
            raise ValueError(f"Invalid PINE {name} response")
        result[name] = data[4:].rstrip(b"\0").decode()
    return result


def record(source, profile, output, ready):
    """Drain one native source. ready announces the action or submits nonblocking input."""
    pre = round(profile.get("pre_seconds", 0.5) * source.rate)
    post = max(1, round(profile["post_seconds"] * source.rate))
    timeout = profile.get("trigger_timeout_seconds", 15)
    triggered = "key_on" in profile
    first_tick = None
    written = 0
    ready_frame = None
    trigger = None
    target = None if triggered else pre + post
    digest = hashlib.sha256()
    started = time.monotonic()
    deadline = started + timeout + (pre + post) / source.rate
    next_poll = started
    trigger_deadline = None

    while target is None or written < target:
        now = time.monotonic()
        if now > deadline:
            raise TimeoutError("Probe capture did not reach its requested trigger or end tick")
        block = source.drain()
        if block.count:
            if first_tick is None:
                first_tick = block.first_tick
            if block.first_tick != (first_tick + written) & source.tick_mask:
                raise RuntimeError("Native tick discontinuity")
            take = block.count if target is None else min(block.count, target - written)
            data = block.data[:take * source.frame_bytes]
            output.write(data)
            digest.update(data)
            written += take
        else:
            time.sleep(0.004)

        if ready_frame is None and written >= pre and first_tick is not None:
            ready_frame = written
            trigger_deadline = time.monotonic() + timeout
            if triggered:
                deadline = trigger_deadline + post / source.rate + 5
            ready(profile["action"])
        if triggered and ready_frame is not None and target is None and now >= next_poll:
            next_poll = now + 0.05
            for event in source.events():
                frame = (event["tick"] - first_tick) & source.tick_mask
                if ready_frame <= frame < written and source.matches(profile["key_on"], event):
                    target = frame + post
                    trigger = dict(event, frame=frame)
                    break
            if target is None and time.monotonic() >= trigger_deadline:
                raise TimeoutError("No matching key-on before the trigger timeout")

    # Polling may see the triggering event after the requested end. Retain that
    # intact suffix and record the exact requested boundary in the manifest.
    return {
        "first_tick": first_tick, "frame_count": written, "ready_frame": ready_frame,
        "requested_end_frame_exclusive": target, "trigger": trigger, "sha256": digest.hexdigest(),
    }


def capture(probe, profile, directory, ready):
    game = identity(probe)
    for name in ("serial", "disc_crc"):
        if name in profile and game[name].casefold() != profile[name].casefold():
            raise RuntimeError(f"Expected {name} {profile[name]}, got {game[name]}")
    directory.mkdir()
    raw = directory / "frames.bin"
    manifest = directory / "manifest.json"
    source = Spu2Mix(probe, int(profile["elf_crc"], 16))
    started = time.monotonic()
    try:
        requested_input_mask = profile.get("input_mask")
        with probe.input_gate(requested_input_mask) as input_mask:
            if requested_input_mask is None and input_mask not in (None, 3):
                raise RuntimeError("An observational trace requires both input gates open")
            metadata = source.arm(input_mask)
            try:
                with raw.open("xb") as output:
                    result = record(source, profile, output, ready)
            finally:
                source.stop()
        events = [
            dict(event, frame=(event["tick"] - result["first_tick"]) & source.tick_mask)
            for event in source.events()
        ]
        with manifest.open("x", encoding="utf-8", newline="\n") as output:
            json.dump({
                "schema": 1, "capture_id": str(uuid.uuid4()), "emulator": game, "profile": profile,
                "source": source.name, "file": raw.name, "frame_bytes": source.frame_bytes,
                "sequence": "zero-based frame ordinal", "fault_count": 0,
                "elapsed_wall_seconds": time.monotonic() - started,
                **metadata, **result,
                "events": [event for event in events if event["frame"] < result["frame_count"]],
            }, output, indent=2)
            output.write("\n")
    except BaseException:
        manifest.unlink(missing_ok=True)
        raw.unlink(missing_ok=True)
        directory.rmdir()
        raise
    return manifest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slot", type=int, default=28011)
    parser.add_argument("--socket", help="Override the Unix socket path")
    parser.add_argument("profile", type=Path)
    parser.add_argument("output", type=Path, help="New directory for the trace and manifest")
    args = parser.parse_args()
    try:
        profile = read_profile(args.profile)
        with open_socket(args.slot, args.socket) as sock:
            manifest = capture(
                Probe(sock), profile, args.output,
                lambda action: print(f"Probe armed. {action}", file=sys.stderr, flush=True),
            )
    except (OSError, ValueError, RuntimeError, struct.error) as exc:
        parser.exit(1, f"Capture failed: {exc}\n")
    print(manifest)


if __name__ == "__main__":
    main()
