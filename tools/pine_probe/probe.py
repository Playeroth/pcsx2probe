# SPDX-License-Identifier: GPL-3.0+

"""Client for the PCSX2 probe PINE extension."""

import argparse
from contextlib import contextmanager
import json
import os
from pathlib import Path
import socket
import struct
import time
import wave


LAYOUT = struct.Struct("<HIIIQBB")
CORE = struct.Struct("<10I2H2B8i22I10h")
VOICE = struct.Struct("<4I5i5H3B")
CORE_FIELDS = (
    "kon koff vmixl vmixr vmixel vmixer endx effects_start effects_end "
    "reverb_cursor attr mmix fx_enable mute fx_left fx_right master_left "
    "master_right input_left input_right external_left external_right "
    "apf1_size apf2_size same_l_src same_r_src diff_l_src diff_r_src "
    "same_l_dst same_r_dst diff_l_dst diff_r_dst comb1_l_src comb1_r_src "
    "comb2_l_src comb2_r_src comb3_l_src comb3_r_src comb4_l_src comb4_r_src "
    "apf1_l_dst apf1_r_dst apf2_l_dst apf2_r_dst in_coef_l in_coef_r "
    "apf1_vol apf2_vol iir_vol wall_vol comb1_vol comb2_vol comb3_vol comb4_vol"
).split()
VOICE_FIELDS = (
    "ssa lsa nax adsr_counter gain_left gain_right envx sp outx "
    "pitch adsr1 adsr2 vol_left_reg vol_right_reg phase routing source_flags"
).split()
EVENT = struct.Struct("<2I2i3H2B")
EVENT_FIELDS = "spu2_tick ssa gain_left gain_right pitch adsr1 adsr2 id key_on".split()
CAPABILITIES = struct.Struct("<IBBHQQQ")
SPU2_STATUS = struct.Struct("<H4BH2Q11I")
CAP_SPU2_PROBE_STATUS = 1 << 13
ALL_VOICES = (1 << 48) - 1
TAPS = {"final": 1, "core0-wet": 2, "core1-wet": 3}
TAP_NAMES = {0: "off", 1: "final", 2: "core0-wet", 3: "core1-wet", 4: "mix-trace"}
STOP_REASONS = {
    0: "none",
    1: "manual",
    2: "overflow",
    3: "tick_discontinuity",
    4: "reset",
}


class PineRejected(RuntimeError):
    """The server replied with a failure status."""


class Probe:
    def __init__(self, sock):
        self.sock = sock

    def recv_exact(self, size):
        data = bytearray()
        while len(data) < size:
            chunk = self.sock.recv(size - len(data))
            if not chunk:
                raise ConnectionError("PINE disconnected")
            data.extend(chunk)
        return data

    def call(self, op, args=b""):
        self.sock.sendall(struct.pack("<IB", 5 + len(args), op) + args)
        total, status = struct.unpack("<IB", self.recv_exact(5))
        if not 5 <= total <= 450000:
            raise ValueError(f"Invalid PINE reply length {total}")
        data = self.recv_exact(total - 5)
        if status:
            raise PineRejected(f"PINE rejected opcode 0x{op:02x}")
        return data

    def _capture_call(self, op, args=b""):
        # PINE cancels a queued command before rejecting it on a CPU-thread timeout.
        # Retry only the validated capture requests, while there is room in the PCM buffer.
        deadline = time.monotonic() + 2
        while True:
            try:
                return self.call(op, args)
            except PineRejected:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.01)

    def snapshot(self, *, during_capture=False):
        call = self._capture_call if during_capture else self.call
        data = call(0x82)
        expected = LAYOUT.size + 2 * (CORE.size + 24 * VOICE.size)
        if len(data) != expected:
            raise ValueError(f"Unexpected SPU2 snapshot size {len(data)}")
        version, rate, vsync, tick, mask, returns, tap = LAYOUT.unpack_from(data)
        if version != 1:
            raise ValueError(f"Unsupported snapshot version {version}")
        snapshot = dict(
            version=version, rate=rate, vsync=vsync, spu2_tick=tick,
            voice_mask=mask, reverb_returns=returns, tap=tap, cores=[],
        )
        offset = LAYOUT.size
        for core_id in range(2):
            core = dict(zip(CORE_FIELDS, CORE.unpack_from(data, offset), strict=True))
            offset += CORE.size
            core.update(core=core_id, voices=[])
            for voice_id in range(24):
                voice = dict(zip(VOICE_FIELDS, VOICE.unpack_from(data, offset), strict=True))
                offset += VOICE.size
                voice.update(voice=voice_id, id=24 * core_id + voice_id)
                core["voices"].append(voice)
            snapshot["cores"].append(core)
        return snapshot

    def read_pcm(self):
        data = self._capture_call(0x85, struct.pack("<I", 4096))
        first_tick, count, dropped = struct.unpack_from("<3I", data)
        if dropped:
            raise RuntimeError("SPU2 tap stopped after an overflow or timeline discontinuity")
        if count > 4096 or len(data) != 12 + count * 4:
            raise ValueError("Invalid PCM response")
        return first_tick, count, data[12:]

    def read_voice_events(self):
        data = self._capture_call(0x88)
        count, lost = struct.unpack_from("<2I", data)
        if count > 4096 or len(data) != 8 + count * EVENT.size:
            raise ValueError("Invalid voice event response")
        events = [
            dict(zip(EVENT_FIELDS, event, strict=True))
            for event in EVENT.iter_unpack(data[8:])
        ]
        return events, lost

    def capabilities(self):
        try:
            data = self.call(0x99)
        except PineRejected:
            return None
        if len(data) != CAPABILITIES.size:
            raise ValueError(f"Invalid probe capabilities response size {len(data)}")
        version, min_op, max_op, _reserved, opcode_mask, feature_flags, session_epoch = CAPABILITIES.unpack(data)
        return {
            "protocol_version": version,
            "min_opcode": min_op,
            "max_opcode": max_op,
            "opcode_mask": opcode_mask,
            "feature_flags": feature_flags,
            "session_epoch": session_epoch,
            "has_spu2_probe_status": bool(feature_flags & CAP_SPU2_PROBE_STATUS),
        }

    def spu2_status(self):
        try:
            data = self.call(0xab)
        except PineRejected:
            return None
        if len(data) != SPU2_STATUS.size:
            raise ValueError(f"Invalid SPU2 probe status response size {len(data)}")
        (
            version, active_tap, last_tap, stop_reason, flags, _reserved,
            session_epoch, observed_lost_frames,
            spu2_epoch, reset_count, fault_count, buffered_frames, capacity_frames,
            first_tick, next_tick, fault_tick, current_tick,
            voice_event_count, lost_voice_events,
        ) = SPU2_STATUS.unpack(data)
        if version != 1:
            raise ValueError(f"Unsupported SPU2 probe status version {version}")
        return {
            "version": version,
            "active_tap": TAP_NAMES.get(active_tap, f"unknown({active_tap})"),
            "last_tap": TAP_NAMES.get(last_tap, f"unknown({last_tap})"),
            "stop_reason": STOP_REASONS.get(stop_reason, f"unknown({stop_reason})"),
            "counting_loss": bool(flags & 0x01),
            "is_mix_trace": bool(flags & 0x02),
            "has_unobserved_tick_gap": bool(flags & 0x04),
            "session_epoch": session_epoch,
            "observed_lost_frames": observed_lost_frames,
            "spu2_epoch": spu2_epoch,
            "reset_count": reset_count,
            "fault_count": fault_count,
            "buffered_frames": buffered_frames,
            "capacity_frames": capacity_frames,
            "first_tick": first_tick,
            "next_tick": next_tick,
            "fault_tick": fault_tick,
            "current_tick": current_tick,
            "voice_event_count": voice_event_count,
            "lost_voice_events": lost_voice_events,
        }

    @contextmanager
    def input_gate(self, requested=None):
        if requested is not None and (type(requested) is not int or not 0 <= requested <= 3):
            raise ValueError("Input mask must be an integer from 0 to 3")
        try:
            mask = self.call(0x8b)
        except PineRejected:
            if requested is not None:
                raise RuntimeError("Explicit input gating requires a probe build that can read and restore the mask") from None
            yield None
            return
        if len(mask) != 1 or mask[0] > 3:
            raise ValueError("Invalid SPU2 input mask response")

        if requested is None or requested == mask[0]:
            yield mask[0]
            return
        self._capture_call(0x8b, bytes([requested]))
        try:
            yield requested
        finally:
            self._capture_call(0x8b, mask)

    def capture(self, seconds, path, tap, mask, returns, input_mask=None):
        before = self.snapshot(during_capture=True)
        if before["tap"]:
            raise RuntimeError("Capture requires an idle SPU2 tap")
        with self.input_gate(input_mask) as active_input_mask:
            return self._capture_pcm(seconds, path, tap, mask, returns, before, active_input_mask)

    def _capture_pcm(self, seconds, path, tap, mask, returns, before, input_mask):
        frames = round(before["rate"] * seconds)
        if frames < 1:
            raise ValueError("Duration must include at least one SPU2 frame")
        if path.exists():
            raise FileExistsError(path)

        written = 0
        start_tick = None
        try:
            self._capture_call(0x83, struct.pack("<Q", mask))
            self._capture_call(0x86, bytes([returns]))
            self._capture_call(0x84, bytes([TAPS[tap]]))
            with path.open("xb") as file:
                try:
                    with wave.open(file, "wb") as output:
                        output.setparams((2, 2, before["rate"], frames, "NONE", ""))
                        last_data = time.monotonic()
                        while written < frames:
                            tick, count, pcm = self.read_pcm()
                            if count == 0:
                                if time.monotonic() - last_data > 5:
                                    raise TimeoutError("No SPU2 frames received for five seconds")
                                time.sleep(0.01)
                                continue
                            last_data = time.monotonic()
                            if start_tick is None:
                                start_tick = tick
                            if tick != ((start_tick + written) & 0xffffffff):
                                raise RuntimeError("Discontinuous SPU2 ticks")
                            take = min(count, frames - written)
                            output.writeframesraw(pcm[:take * 4])
                            written += take
                    after = self.snapshot(during_capture=True)
                    if after["rate"] != before["rate"] or after["tap"] != TAPS[tap]:
                        raise RuntimeError("SPU2 tap or sample rate changed during capture")
                    self._capture_call(0x84, b"\0")
                    events, lost = self.read_voice_events()
                except BaseException:
                    file.close()
                    path.unlink()
                    raise
        finally:
            self._capture_call(0x84, b"\0")
            self._capture_call(0x83, struct.pack("<Q", before["voice_mask"]))
            self._capture_call(0x86, bytes([before["reverb_returns"]]))

        return dict(
            file=str(path), rate=before["rate"], frames=written,
            first_spu2_tick=start_tick, tap=tap, voice_mask=mask, reverb_returns=returns,
            input_mask=input_mask,
            before=before, after=after, lost_voice_events=lost,
            voice_events=[event for event in events if ((event["spu2_tick"] - start_tick) & 0xffffffff) < written],
        )

    def set_pad_override(self, port=0, mode=0, buttons_active_low=0xFFFF,
                         rx=0x7F, ry=0x7F, lx=0x7F, ly=0x7F,
                         start_offset=0, duration_polls=0, run_id=0):
        payload = struct.pack(
            "<BBHBBBBIII",
            port, mode, buttons_active_low & 0xFFFF,
            rx & 0xFF, ry & 0xFF, lx & 0xFF, ly & 0xFF,
            start_offset, duration_polls, run_id,
        )
        data = self.call(0x8C, payload)
        anchor_poll, start_poll, end_poll, vsync_count = struct.unpack("<QQQI", data)
        return dict(
            anchor_poll=anchor_poll,
            start_poll=start_poll,
            end_poll=end_poll,
            vsync_count=vsync_count,
        )

    def read_pad_events(self, port=0):
        data = self.call(0x8D, struct.pack("<B", port))
        cur_polls, cur_vsync, count, dropped = struct.unpack_from("<QIII", data, 0)
        events = []
        off = 20
        ev_struct = struct.Struct("<QIIHBBBBBBBB")
        for _ in range(count):
            (poll_index, vsync_count, run_id, buttons_le,
             rx, ry, lx, ly, state, pad_mode, l1_pressure, l1_pressure_sent) = ev_struct.unpack_from(data, off)
            off += ev_struct.size
            events.append(dict(
                poll_index=poll_index,
                vsync_count=vsync_count,
                run_id=run_id,
                buttons_active_low=buttons_le,
                rx=rx, ry=ry, lx=lx, ly=ly,
                state=state,
                pad_mode=pad_mode,
                l1_pressure=l1_pressure,
                l1_pressure_sent=bool(l1_pressure_sent),
            ))
        return dict(
            current_completed_polls=cur_polls,
            current_vsync_count=cur_vsync,
            dropped=dropped,
            events=events,
        )


def number(arg):
    return int(arg, 0)


def open_socket(slot, socket_path=None):
    if os.name == "nt":
        sock = socket.create_connection(("127.0.0.1", slot), timeout=2)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    else:
        directory = os.environ.get("XDG_RUNTIME_DIR", "/tmp")
        name = "pcsx2.sock" if slot == 28011 else f"pcsx2.sock.{slot}"
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(2)
        try:
            sock.connect(socket_path or os.path.join(directory, name))
        except OSError:
            sock.close()
            raise
    return sock


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slot", type=int, default=28011)
    parser.add_argument("--socket", help="Override the Unix socket path")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("snapshot")
    for name in ("iop-read32", "iop-write32", "spu2-ram"):
        cmd = commands.add_parser(name)
        cmd.add_argument("address", type=number)
        if name == "iop-write32":
            cmd.add_argument("value", type=number)
        if name == "spu2-ram":
            cmd.add_argument("words", type=number)
    capture = commands.add_parser("capture")
    capture.add_argument("seconds", type=float)
    capture.add_argument("output", type=Path)
    capture.add_argument("--tap", choices=TAPS, default="final")
    capture.add_argument("--voices", type=number, default=ALL_VOICES)
    capture.add_argument("--reverb-returns", type=number, choices=range(4), default=3)
    capture.add_argument("--input", type=number, choices=range(4),
                         help="enable bits for each core's input stream (and CDDA on core 1)")
    args = parser.parse_args()
    if args.command == "capture" and not 0 <= args.voices <= ALL_VOICES:
        parser.error("--voices must be a 48-bit unsigned mask")

    with open_socket(args.slot, args.socket) as sock:
        probe = Probe(sock)
        if args.command == "snapshot":
            print(json.dumps(probe.snapshot(), indent=2))
        elif args.command == "iop-read32":
            value, = struct.unpack("<I", probe.call(0x80, struct.pack("<I", args.address)))
            print(f"0x{value:08x}")
        elif args.command == "iop-write32":
            probe.call(0x81, struct.pack("<2I", args.address, args.value))
        elif args.command == "spu2-ram":
            print(probe.call(0x87, struct.pack("<2I", args.address, args.words)).hex())
        else:
            print(json.dumps(probe.capture(
                args.seconds, args.output, args.tap, args.voices, args.reverb_returns,
                input_mask=args.input,
            ), indent=2))


if __name__ == "__main__":
    main()
