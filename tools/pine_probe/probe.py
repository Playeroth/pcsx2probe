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
LAST_ERROR = struct.Struct("<HBBQH")
MAX_IPC_SIZE = 650000
MAX_IPC_RETURN_SIZE = 2000000
MAX_BULK_WRITE_BYTES = MAX_IPC_SIZE - 17
MAX_BULK_READ_BYTES = MAX_IPC_RETURN_SIZE - 64
CAP_SPU2_TAP = 1 << 0
CAP_GS_TAP = 1 << 1
CAP_PAD_SCHEDULE = 1 << 2
CAP_OVERLAY_CONTROLS = 1 << 3
CAP_SET_PAUSED = 1 << 4
CAP_COMMON_CLOCK = 1 << 5
CAP_MEMORY_WATCH = 1 << 6
CAP_VOICE_EVENTS_CURSOR = 1 << 7
CAP_MIX_TRACE_EPOCH = 1 << 8
CAP_EXEC_TAP = 1 << 9
CAP_HW_WATCHPOINT = 1 << 10
CAP_GS_PRIM_RING = 1 << 11
CAP_RAM_SNAPSHOT = 1 << 12
CAP_SPU2_PROBE_STATUS = 1 << 13
CAP_LAST_ERROR = 1 << 14
CAP_SPEED_CONTROL = 1 << 15
CAP_SYNC_SAVESTATE = 1 << 16
CAP_BULK_MEMORY = 1 << 17
CAP_FRAME_ADVANCE = 1 << 18
CAP_GAME_INFO = 1 << 19
GS_PRIM_HEADER = struct.Struct("<IBBH8Q2I")
GS_VERTEX = struct.Struct("<ffIff4B")
WATCH_EVENT = struct.Struct("<3Q5IBBH2I")
EXEC_TRACE_EVENT = struct.Struct("<2Q2IBBH12I")
HW_WATCH_EVENT = struct.Struct("<2Q2I4B5I")
FRAME_ADVANCE_STOP_REASONS = {0: "completed", 1: "non_empty_draw"}
GS_PRIM_HEADER_FIELDS = (
    "draw_order prim_type prim_flags vertex_count tex0 clamp alpha test "
    "frame zbuf scissor tex1 xyoffset_x xyoffset_y"
).split()
GS_VERTEX_FIELDS = "x y z u v r g b a".split()
WATCH_EVENT_FIELDS = (
    "session_epoch prev_ee_cycles ee_cycles prev_spu2_ticks spu2_ticks "
    "prev_vsync_frame vsync_frame pad_poll_seq watch_id sample_point event_flags old_val new_val"
).split()
EXEC_TRACE_FIELDS = (
    "session_epoch ee_cycles vsync_frame pad_poll_seq tap_id event_flags reserved "
    "pc ra sp v0 v1 a0 a1 a2 a3 s0 s1 f12_bits"
).split()
HW_WATCH_FIELDS = (
    "session_epoch ee_cycles vsync_frame pad_poll_seq watch_id access_size "
    "access_flags reserved pc ra access_addr old_val new_val"
).split()
SPEED_MODES = {"nominal": 0, "turbo": 1, "slomo": 2, "unlimited": 3}
SPEED_MODE_NAMES = {v: k for k, v in SPEED_MODES.items()}
MEMORY_DOMAINS = {"ee": 0, "iop": 1, "spu2": 2}
ERROR_CODE_NAMES = {
    0: "None",
    1: "InvalidArg",
    2: "VmNotRunning",
    3: "Busy",
    4: "Timeout",
    5: "TooLarge",
    6: "IoError",
    7: "CorruptOrInvalidState",
    8: "UnsupportedInMode",
    9: "InternalError",
}
SLOW_OPCODE_TIMEOUTS = {
    0x95: 10.0,
    0xA8: 8.0,
    0xA9: 8.0,
    0xAE: 20.0,
    0xAF: 20.0,
    0xB2: 35.0,
}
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


def load_protocol_schema():
    schema_path = Path(__file__).resolve().parent / "protocol_schema.json"
    return json.loads(schema_path.read_text(encoding="utf-8"))


def decode_gs_prims(raw_prims, count=None):
    prims = []
    off = 0
    end = len(raw_prims)
    while (count is None and off < end) or (count is not None and len(prims) < count):
        if off + GS_PRIM_HEADER.size > end:
            raise ValueError(f"Truncated GS prim record header at offset {off}")
        vals = GS_PRIM_HEADER.unpack_from(raw_prims, off)
        rec = dict(zip(GS_PRIM_HEADER_FIELDS, vals, strict=True))
        off += GS_PRIM_HEADER.size
        vert_count = rec["vertex_count"]
        vert_bytes = vert_count * GS_VERTEX.size
        if off + vert_bytes > end:
            raise ValueError(f"Truncated GS prim record payload at offset {off}")
        rec["vertices"] = [
            dict(zip(GS_VERTEX_FIELDS, v, strict=True))
            for v in GS_VERTEX.iter_unpack(raw_prims[off:off + vert_bytes])
        ]
        off += vert_bytes
        prims.append(rec)
    return prims


def decode_watch_events(raw_events):
    if len(raw_events) % WATCH_EVENT.size != 0:
        raise ValueError(f"Truncated watch events buffer size {len(raw_events)}")
    return [dict(zip(WATCH_EVENT_FIELDS, ev, strict=True)) for ev in WATCH_EVENT.iter_unpack(raw_events)]


def decode_exec_trace_events(raw_events):
    if len(raw_events) % EXEC_TRACE_EVENT.size != 0:
        raise ValueError(f"Truncated exec trace events buffer size {len(raw_events)}")
    return [dict(zip(EXEC_TRACE_FIELDS, ev, strict=True)) for ev in EXEC_TRACE_EVENT.iter_unpack(raw_events)]


def decode_hw_watch_events(raw_events):
    if len(raw_events) % HW_WATCH_EVENT.size != 0:
        raise ValueError(f"Truncated hw watch events buffer size {len(raw_events)}")
    return [dict(zip(HW_WATCH_FIELDS, ev, strict=True)) for ev in HW_WATCH_EVENT.iter_unpack(raw_events)]


def _json_default(obj):
    if isinstance(obj, (bytes, bytearray)):
        return obj.hex()
    raise TypeError(f"Object of type {type(obj).__name__} is not JSON serializable")


class PineRejected(RuntimeError):
    """The server replied with a failure status."""

    def __init__(self, message="", error_detail=None, _error_detail_checked=False):
        super().__init__(message)
        self.error_detail = error_detail
        self._error_detail_checked = _error_detail_checked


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

    def call(self, op, args=b"", timeout=None):
        want_timeout = timeout if timeout is not None else SLOW_OPCODE_TIMEOUTS.get(op)
        restore_timeout = False
        prev_timeout = None
        if want_timeout is not None and hasattr(self.sock, "gettimeout") and hasattr(self.sock, "settimeout"):
            prev_timeout = self.sock.gettimeout()
            if prev_timeout is None or want_timeout > prev_timeout:
                self.sock.settimeout(want_timeout)
                restore_timeout = True
        rejected = None
        try:
            self.sock.sendall(struct.pack("<IB", 5 + len(args), op) + args)
            total, status = struct.unpack("<IB", self.recv_exact(5))
            if not 5 <= total <= MAX_IPC_RETURN_SIZE:
                raise ValueError(f"Invalid PINE reply length {total}")
            data = self.recv_exact(total - 5)
            if status:
                rejected = PineRejected(f"PINE rejected opcode 0x{op:02x}")
            else:
                return data
        finally:
            if restore_timeout:
                self.sock.settimeout(prev_timeout)
        if op >= 0x80 and op not in (0x99, 0xAC):
            try:
                detail = self.last_error(clear=False)
            except (PineRejected, OSError, ValueError):
                detail = None
            rejected._error_detail_checked = True
            if detail is not None and detail["failed_opcode"] == op and detail["error_code"] != 0:
                raise PineRejected(
                    f"PINE rejected opcode 0x{op:02x} ({detail['error_name']}): {detail['message']}",
                    error_detail=detail,
                    _error_detail_checked=True,
                ) from rejected
        raise rejected

    def call_with_error_detail(self, op, args=b"", timeout=None):
        try:
            return self.call(op, args, timeout=timeout) if timeout is not None else self.call(op, args)
        except PineRejected as exc:
            if exc.error_detail is not None or exc._error_detail_checked or op < 0x80 or op in (0x99, 0xAC):
                raise
            try:
                detail = self.last_error(clear=False)
            except (PineRejected, OSError, ValueError):
                raise exc
            if detail["failed_opcode"] == op and detail["error_code"] != 0:
                raise PineRejected(
                    f"PINE rejected opcode 0x{op:02x} ({detail['error_name']}): {detail['message']}",
                    error_detail=detail,
                ) from exc
            raise exc

    def read_iop32(self, address):
        value, = struct.unpack("<I", self.call(0x80, struct.pack("<I", address)))
        return value

    def write_iop32(self, address, value):
        self.call(0x81, struct.pack("<2I", address, value))

    def set_voice_mask(self, mask):
        self.call(0x83, struct.pack("<Q", mask))

    def set_pcm_tap(self, tap):
        tap_val = TAPS[tap] if isinstance(tap, str) else int(tap)
        self.call(0x84, bytes([tap_val]))

    def set_reverb_returns(self, returns):
        self.call(0x86, bytes([returns]))

    def read_spu2_ram(self, address, words):
        return bytes(self.call(0x87, struct.pack("<2I", address, words)))

    def start_mix_trace(self, game_crc, input_mask=None):
        payload = struct.pack("<I", game_crc) if input_mask is None else struct.pack("<IB", game_crc, input_mask)
        data = self.call(0x89, payload)
        version, epoch, sample_rate = struct.unpack("<3I", data)
        return {"version": version, "epoch": epoch, "sample_rate": sample_rate}

    def read_mix_trace(self, epoch, count):
        data = self.call(0x8A, struct.pack("<2I", epoch, count))
        ret_epoch, first_tick, frames, dropped = struct.unpack_from("<4I", data, 0)
        return {"epoch": ret_epoch, "first_tick": first_tick, "frames": frames, "dropped": dropped, "samples": bytes(data[16:])}

    def set_input_mask(self, mask=None):
        if mask is None:
            data = self.call(0x8B)
            return data[0]
        self.call(0x8B, bytes([mask]))
        return mask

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
            "has_spu2_tap": bool(feature_flags & CAP_SPU2_TAP),
            "has_gs_tap": bool(feature_flags & CAP_GS_TAP),
            "has_pad_schedule": bool(feature_flags & CAP_PAD_SCHEDULE),
            "has_overlay_controls": bool(feature_flags & CAP_OVERLAY_CONTROLS),
            "has_set_paused": bool(feature_flags & CAP_SET_PAUSED),
            "has_common_clock": bool(feature_flags & CAP_COMMON_CLOCK),
            "has_memory_watch": bool(feature_flags & CAP_MEMORY_WATCH),
            "has_voice_events_cursor": bool(feature_flags & CAP_VOICE_EVENTS_CURSOR),
            "has_mix_trace_epoch": bool(feature_flags & CAP_MIX_TRACE_EPOCH),
            "has_exec_tap": bool(feature_flags & CAP_EXEC_TAP),
            "has_hw_watchpoint": bool(feature_flags & CAP_HW_WATCHPOINT),
            "has_gs_prim_ring": bool(feature_flags & CAP_GS_PRIM_RING),
            "has_ram_snapshot": bool(feature_flags & CAP_RAM_SNAPSHOT),
            "has_spu2_probe_status": bool(feature_flags & CAP_SPU2_PROBE_STATUS),
            "has_last_error": bool(feature_flags & CAP_LAST_ERROR),
            "has_speed_control": bool(feature_flags & CAP_SPEED_CONTROL),
            "has_sync_savestate": bool(feature_flags & CAP_SYNC_SAVESTATE),
            "has_bulk_memory": bool(feature_flags & CAP_BULK_MEMORY),
            "has_frame_advance": bool(feature_flags & CAP_FRAME_ADVANCE),
            "has_game_info": bool(feature_flags & CAP_GAME_INFO),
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

    def write_ee_code32(self, address, value):
        self.call(0x90, struct.pack("<2I", address, value))

    def set_pad_schedule(self, port, mode, tick_ee_addr, run_id, segments):
        payload = bytearray(struct.pack("<BBIIH", port, mode, tick_ee_addr, run_id, len(segments)))
        for seg in segments:
            payload.extend(struct.pack("<IHBBBB", *seg))
        data = self.call(0x91, bytes(payload))
        active, anchor_tick, tick_index, total_ticks, ret_run_id, vsync_count = struct.unpack("<BIIIII", data)
        return {
            "active": bool(active),
            "anchor_tick": anchor_tick,
            "tick_index": tick_index,
            "total_ticks": total_ticks,
            "run_id": ret_run_id,
            "vsync_count": vsync_count,
        }

    def read_pad_schedule_status(self, port=0):
        data = self.call(0x92, struct.pack("<B", port))
        active, anchor_tick, tick_index, total_ticks, run_id, vsync_count = struct.unpack("<BIIIII", data)
        return {
            "active": bool(active),
            "anchor_tick": anchor_tick,
            "tick_index": tick_index,
            "total_ticks": total_ticks,
            "run_id": run_id,
            "vsync_count": vsync_count,
        }

    def set_gs_prim_tap(self, enable, prim_mask=0x7F, flags=0, max_prims=1024):
        data = self.call(0x93, struct.pack("<BBBH", 1 if enable else 0, prim_mask, flags, max_prims))
        enabled, frame_seq = struct.unpack("<BI", data)
        return {"enabled": bool(enabled), "frame_seq": frame_seq}

    def read_gs_prim_frame(self):
        data = self.call(0x94)
        version, frame_seq, gs_vsync_count, disp_w, disp_h, fb_bp, total_prims, returned_prims, dropped_prims, head_evicted_prims = struct.unpack_from("<HIIHHIIIII", data, 0)
        raw_prims = bytes(data[34:])
        return {
            "version": version,
            "frame_seq": frame_seq,
            "gs_vsync_count": gs_vsync_count,
            "disp_w": disp_w,
            "disp_h": disp_h,
            "fb_bp": fb_bp,
            "total_prims": total_prims,
            "returned_prims": returned_prims,
            "dropped_prims": dropped_prims,
            "head_evicted_prims": head_evicted_prims,
            "raw_prims": raw_prims,
            "prims": decode_gs_prims(raw_prims, returned_prims),
        }

    def capture_gs_frame(self, width=0, height=0, flags=0):
        data = self.call(0x95, struct.pack("<HHB", width, height, flags))
        out_w, out_h, png_len = struct.unpack_from("<HHI", data, 0)
        if len(data) != 8 + png_len:
            raise ValueError(f"Invalid PNG reply size {len(data)}")
        return {"width": out_w, "height": out_h, "png": bytes(data[8:])}

    def set_paused(self, paused):
        data = self.call(0x98, struct.pack("<B", 1 if paused else 0))
        paused_now, changed = struct.unpack("<BB", data)
        return {"paused": bool(paused_now), "changed": bool(changed)}

    def clock(self):
        data = self.call(0x9A)
        session_epoch, vm_state, flags, _reserved, ee_cycles, spu2_ticks, vsync_frame, pad_poll_seq, spu2_sample_rate = struct.unpack("<QBBHQIIII", data)
        return {
            "session_epoch": session_epoch,
            "vm_state": vm_state,
            "flags": flags,
            "ee_cycles": ee_cycles,
            "spu2_ticks": spu2_ticks,
            "vsync_frame": vsync_frame,
            "pad_poll_seq": pad_poll_seq,
            "spu2_sample_rate": spu2_sample_rate,
        }

    def set_memory_watch(self, slot_id, action, domain, width, address, condition, compare_value, compare_mask, post_trigger_events=0, sample_mask=1, flags=0):
        payload = struct.pack(
            "<BBBBIIIIHBB",
            slot_id, action, domain, width, address,
            condition, compare_value, compare_mask, post_trigger_events, sample_mask, flags,
        )
        data = self.call(0x9B, payload)
        ret_slot, active_count, _reserved, initial_value, ring_capacity = struct.unpack("<BBHII", data)
        return {
            "slot_id": ret_slot,
            "active_count": active_count,
            "initial_value": initial_value,
            "ring_capacity": ring_capacity,
        }

    def read_watch_events(self, max_events=256, flags=0):
        data = self.call(0x9C, struct.pack("<HBB", max_events, flags, 0))
        session_epoch, returned, remaining, total_hits, overwritten, dropped, discontinuities, active_count, ring_state, _reserved = struct.unpack_from("<Q6IBBH", data, 0)
        raw_events = bytes(data[36:])
        return {
            "session_epoch": session_epoch,
            "returned": returned,
            "remaining": remaining,
            "total_hits": total_hits,
            "overwritten": overwritten,
            "dropped": dropped,
            "discontinuities": discontinuities,
            "active_count": active_count,
            "ring_state": ring_state,
            "raw_events": raw_events,
            "events": decode_watch_events(raw_events),
        }

    def reset_memory_watches(self, mode=1):
        data = self.call(0x9D, struct.pack("<B", mode))
        active_watches, ring_state, _reserved = struct.unpack("<BBH", data)
        return {"active_watches": active_watches, "ring_state": ring_state}

    def read_voice_events_ex(self, start_cursor=0, max_events=256):
        data = self.call(0x9E, struct.pack("<2I", start_cursor, max_events))
        session_epoch, spu2_epoch, next_cursor, returned, remaining, lost, reset_count = struct.unpack_from("<Q6I", data, 0)
        events = [dict(zip(EVENT_FIELDS, ev, strict=True)) for ev in EVENT.iter_unpack(data[32:])]
        return {
            "session_epoch": session_epoch,
            "spu2_epoch": spu2_epoch,
            "next_cursor": next_cursor,
            "returned": returned,
            "remaining": remaining,
            "lost_events": lost,
            "reset_count": reset_count,
            "events": events,
        }

    def read_mix_trace_ex(self, epoch, count):
        data = self.call(0x9F, struct.pack("<2I", epoch, count))
        session_epoch, ret_epoch, first_tick, frames, dropped = struct.unpack_from("<Q4I", data, 0)
        return {
            "session_epoch": session_epoch,
            "epoch": ret_epoch,
            "first_tick": first_tick,
            "frames": frames,
            "dropped": dropped,
            "samples": bytes(data[24:]),
        }

    def set_exec_tap(self, slot_id, action, flags, pc_addr, max_hits=0):
        data = self.call(0xA0, struct.pack("<BBHII", slot_id, action, flags, pc_addr, max_hits))
        ret_slot, active_count, _reserved, ring_capacity = struct.unpack("<BBHI", data)
        return {"slot_id": ret_slot, "active_count": active_count, "ring_capacity": ring_capacity}

    def read_exec_trace(self, max_events=256, flags=0):
        data = self.call(0xA1, struct.pack("<HBB", max_events, flags, 0))
        session_epoch, returned, remaining, total_hits, overwritten, dropped, discontinuities, active_count, ring_state, _reserved = struct.unpack_from("<Q6IBBH", data, 0)
        raw_events = bytes(data[36:])
        return {
            "session_epoch": session_epoch,
            "returned": returned,
            "remaining": remaining,
            "total_hits": total_hits,
            "overwritten": overwritten,
            "dropped": dropped,
            "discontinuities": discontinuities,
            "active_count": active_count,
            "ring_state": ring_state,
            "raw_events": raw_events,
            "events": decode_exec_trace_events(raw_events),
        }

    def reset_exec_taps(self, mode=1):
        data = self.call(0xA2, struct.pack("<B", mode))
        active_count, ring_state, _reserved = struct.unpack("<BBH", data)
        return {"active_count": active_count, "ring_state": ring_state}

    def set_hw_watchpoint(self, slot_id, action, cond_mask, flags, start_addr, end_addr, max_hits=0):
        data = self.call(0xA3, struct.pack("<BBBBIII", slot_id, action, cond_mask, flags, start_addr, end_addr, max_hits))
        ret_slot, active_count, _reserved, ring_capacity = struct.unpack("<BBHI", data)
        return {"slot_id": ret_slot, "active_count": active_count, "ring_capacity": ring_capacity}

    def read_hw_watch_events(self, max_events=256, flags=0):
        data = self.call(0xA4, struct.pack("<HBB", max_events, flags, 0))
        session_epoch, returned, remaining, total_hits, overwritten, dropped, discontinuities, active_count, ring_state, _reserved = struct.unpack_from("<Q6IBBH", data, 0)
        raw_events = bytes(data[36:])
        return {
            "session_epoch": session_epoch,
            "returned": returned,
            "remaining": remaining,
            "total_hits": total_hits,
            "overwritten": overwritten,
            "dropped": dropped,
            "discontinuities": discontinuities,
            "active_count": active_count,
            "ring_state": ring_state,
            "raw_events": raw_events,
            "events": decode_hw_watch_events(raw_events),
        }

    def reset_hw_watchpoints(self, mode=1):
        data = self.call(0xA5, struct.pack("<B", mode))
        active_count, ring_state, _reserved = struct.unpack("<BBH", data)
        return {"active_count": active_count, "ring_state": ring_state}

    def set_gs_prim_ring(self, enable, capacity=60, skip_empty=False, ram_ranges=()):
        payload = bytearray(struct.pack("<BHBB", 1 if enable else 0, capacity, 1 if skip_empty else 0, len(ram_ranges)))
        for ee_addr, size in ram_ranges:
            payload.extend(struct.pack("<IH", ee_addr, size))
        data = self.call(0xA6, bytes(payload))
        enabled, frame_seq, ret_cap, total_bytes = struct.unpack("<BIHH", data)
        return {"enabled": bool(enabled), "frame_seq": frame_seq, "capacity": ret_cap, "total_bytes": total_bytes}

    def read_gs_prim_ring_frame(self):
        data = self.call(0xA7)
        if len(data) < 52:
            raise ValueError(f"Invalid GS prim ring frame size {len(data)}")
        version, frame_seq, gs_vsync_count, disp_w, disp_h, fb_bp, total_prims, returned_prims, dropped_prims, head_evicted_prims = struct.unpack_from("<HIIHHIIIII", data, 0)
        off = 34
        for _ in range(returned_prims):
            if off + 80 > len(data):
                raise ValueError(f"Truncated GS prim record header at offset {off}")
            vertex_count, = struct.unpack_from("<H", data, off + 6)
            rec_len = 80 + vertex_count * 24
            if off + rec_len > len(data):
                raise ValueError(f"Truncated GS prim record payload at offset {off}")
            off += rec_len
        prims_end = off
        if off + 18 > len(data):
            raise ValueError(f"Truncated GS prim ring trailer at offset {off}")
        buffered_remaining, ring_dropped_frames, ee_cycle, ram_len = struct.unpack_from("<IIQH", data, off)
        off += 18
        if off + ram_len != len(data):
            raise ValueError(f"Invalid GS prim ring RAM blob length {ram_len} (remaining {len(data) - off})")
        raw_prims = bytes(data[34:prims_end])
        return {
            "version": version,
            "frame_seq": frame_seq,
            "gs_vsync_count": gs_vsync_count,
            "disp_w": disp_w,
            "disp_h": disp_h,
            "fb_bp": fb_bp,
            "total_prims": total_prims,
            "returned_prims": returned_prims,
            "dropped_prims": dropped_prims,
            "head_evicted_prims": head_evicted_prims,
            "raw_prims": raw_prims,
            "prims": decode_gs_prims(raw_prims, returned_prims),
            "buffered_remaining": buffered_remaining,
            "ring_dropped_frames": ring_dropped_frames,
            "ee_cycle": ee_cycle,
            "ram_len": ram_len,
            "ram_blob": bytes(data[off:off + ram_len]) if ram_len else b"",
        }

    def save_ram_snapshot(self, slot_id):
        data = self.call(0xA8, struct.pack("<B", slot_id))
        ret_slot, byte_size = struct.unpack("<BI", data)
        return {"slot_id": ret_slot, "byte_size": byte_size}

    def load_ram_snapshot(self, slot_id):
        data = self.call(0xA9, struct.pack("<B", slot_id))
        ret_slot, byte_size = struct.unpack("<BI", data)
        return {"slot_id": ret_slot, "byte_size": byte_size}

    def clear_ram_snapshots(self, slot_id=None):
        args = b"" if slot_id is None else struct.pack("<B", slot_id)
        data = self.call(0xAA, args)
        return data[0]

    def last_error(self, clear=False):
        data = self.call(0xAC, struct.pack("<B", 1 if clear else 0))
        if len(data) < LAST_ERROR.size:
            raise ValueError(f"Invalid last error response size {len(data)}")
        err_code, failed_opcode, _reserved, session_epoch, msg_len = LAST_ERROR.unpack_from(data, 0)
        if len(data) != LAST_ERROR.size + msg_len:
            raise ValueError(f"Invalid last error message length {msg_len}")
        return {
            "error_code": err_code,
            "error_name": ERROR_CODE_NAMES.get(err_code, f"unknown({err_code})"),
            "failed_opcode": failed_opcode,
            "session_epoch": session_epoch,
            "message": data[LAST_ERROR.size:].decode("utf-8", errors="replace"),
        }

    def set_speed_mode(self, mode, scalar=None):
        mode_id = SPEED_MODES[mode.lower()] if isinstance(mode, str) else int(mode)
        flags = 0 if scalar is None else 1
        data = self.call(0xAD, struct.pack("<BBf", mode_id, flags, 0.0 if scalar is None else float(scalar)))
        active_mode, changed, _reserved, active_target = struct.unpack("<BBHf", data)
        return {
            "active_mode": SPEED_MODE_NAMES.get(active_mode, f"unknown({active_mode})"),
            "active_mode_id": active_mode,
            "changed": bool(changed),
            "active_target_speed": active_target,
        }

    def _encode_savestate_target(self, slot=None, path=None, backup=False):
        if (slot is None) == (path is None):
            raise ValueError("Specify exactly one of slot or path")
        flags = 1 if backup else 0
        if slot is not None:
            return struct.pack("<BBiH", 0, flags, int(slot), 0)
        path_bytes = os.fspath(path).encode("utf-8")
        return struct.pack("<BBiH", 1, flags, 0, len(path_bytes)) + path_bytes

    def save_state_sync(self, slot=None, path=None, backup=False):
        data = self.call(0xAE, self._encode_savestate_target(slot=slot, path=path, backup=backup))
        target_kind, backup_used, _reserved, ret_slot, file_size_bytes, session_epoch = struct.unpack("<BBHiQQ", data)
        return {
            "target_kind": target_kind,
            "backup_used": bool(backup_used),
            "slot": ret_slot,
            "file_size_bytes": file_size_bytes,
            "session_epoch": session_epoch,
        }

    def load_state_sync(self, slot=None, path=None, backup=False):
        data = self.call(0xAF, self._encode_savestate_target(slot=slot, path=path, backup=backup))
        target_kind, backup_used, _reserved, ret_slot, session_epoch = struct.unpack("<BBHiQ", data)
        return {
            "target_kind": target_kind,
            "backup_used": bool(backup_used),
            "slot": ret_slot,
            "session_epoch": session_epoch,
        }

    def _domain_id(self, domain):
        if isinstance(domain, str):
            return MEMORY_DOMAINS[domain.lower()]
        return int(domain)

    def read_memory_bulk(self, domain, address, size):
        dom_id = self._domain_id(domain)
        data = self.call(0xB0, struct.pack("<BII", dom_id, address, size))
        ret_dom, ret_addr, ret_size = struct.unpack_from("<BII", data, 0)
        if ret_dom != dom_id or ret_addr != address or ret_size != size or len(data) != 9 + size:
            raise ValueError("Invalid bulk memory read reply")
        return bytes(data[9:])

    def write_memory_bulk(self, domain, address, payload, clear_icache=False):
        dom_id = self._domain_id(domain)
        raw = bytes(payload)
        flags = 1 if clear_icache else 0
        data = self.call(0xB1, struct.pack("<BBHII", dom_id, flags, 0, address, len(raw)) + raw)
        ret_dom, ret_flags, _reserved, ret_addr, ret_size = struct.unpack("<BBHII", data)
        return {
            "domain": ret_dom,
            "flags": ret_flags,
            "address": ret_addr,
            "size": ret_size,
        }

    def frame_advance(self, num_frames=1, stop_on_non_empty_draw=False):
        flags = 1 if stop_on_non_empty_draw else 0
        data = self.call(0xB2, struct.pack("<HBB", int(num_frames), flags, 0))
        stop_reason, _reserved, frames_elapsed, vsync_frame, latest_frame_seq, session_epoch = struct.unpack("<BBHIIQ", data)
        return {
            "stop_reason": stop_reason,
            "stop_reason_name": FRAME_ADVANCE_STOP_REASONS.get(stop_reason, f"unknown({stop_reason})"),
            "frames_elapsed": frames_elapsed,
            "vsync_frame": vsync_frame,
            "latest_frame_seq": latest_frame_seq,
            "session_epoch": session_epoch,
        }

    def game_info(self):
        data = self.call(0xB3)
        if len(data) < 24:
            raise ValueError(f"Invalid GetGameInfo response size {len(data)}")
        session_epoch, disc_crc, current_crc, serial_len, version_len, title_len, elf_len = struct.unpack_from("<QIIHHHH", data, 0)
        off = 24
        if off + serial_len + version_len + title_len + elf_len != len(data):
            raise ValueError(f"Invalid GetGameInfo string lengths (total {len(data)})")
        serial = bytes(data[off:off + serial_len]).decode("utf-8", errors="replace")
        off += serial_len
        version = bytes(data[off:off + version_len]).decode("utf-8", errors="replace")
        off += version_len
        title = bytes(data[off:off + title_len]).decode("utf-8", errors="replace")
        off += title_len
        elf_path = bytes(data[off:off + elf_len]).decode("utf-8", errors="replace")
        return {
            "session_epoch": session_epoch,
            "disc_crc": disc_crc,
            "current_crc": current_crc,
            "serial": serial,
            "version": version,
            "title": title,
            "elf_path": elf_path,
        }


def number(arg):
    return int(arg, 0)


def open_socket(slot, socket_path=None, timeout=2):
    if os.name == "nt":
        if socket_path is not None:
            raise ValueError("--socket is not supported on Windows; use --slot (TCP 127.0.0.1)")
        sock = socket.create_connection(("127.0.0.1", slot), timeout=timeout)
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    else:
        directory = os.environ.get("XDG_RUNTIME_DIR", "/tmp")
        name = "pcsx2.sock" if slot == 28011 else f"pcsx2.sock.{slot}"
        sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        sock.settimeout(timeout)
        try:
            sock.connect(socket_path or os.path.join(directory, name))
        except OSError:
            sock.close()
            raise
    return sock


def build_arg_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slot", type=int, default=28011)
    parser.add_argument("--socket", help="Override the Unix socket path")
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--schema", action="store_true", help="Print protocol_schema.json and exit")
    commands = parser.add_subparsers(dest="command")
    commands.add_parser("snapshot")
    commands.add_parser("capabilities")
    commands.add_parser("clock")
    commands.add_parser("spu2-status")
    commands.add_parser("game-info")
    last_err = commands.add_parser("last-error")
    last_err.add_argument("--clear", action="store_true")
    speed = commands.add_parser("speed")
    speed.add_argument("mode", choices=sorted(SPEED_MODES))
    speed.add_argument("--scalar", type=float)
    for sync_name in ("save-sync", "load-sync"):
        scmd = commands.add_parser(sync_name)
        target = scmd.add_mutually_exclusive_group(required=True)
        target.add_argument("--slot", dest="state_slot", type=int)
        target.add_argument("--path", type=str)
        scmd.add_argument("--backup", action="store_true")
    mem_read = commands.add_parser("mem-read")
    mem_read.add_argument("domain", choices=sorted(MEMORY_DOMAINS))
    mem_read.add_argument("address", type=number)
    mem_read.add_argument("size", type=number)
    mem_read.add_argument("--out", type=Path, help="Write raw bytes to file (auto-chunks above MAX_BULK_READ_BYTES)")
    mem_write = commands.add_parser("mem-write")
    mem_write.add_argument("domain", choices=sorted(MEMORY_DOMAINS))
    mem_write.add_argument("address", type=number)
    mem_write.add_argument("hex_bytes", type=str)
    mem_write.add_argument("--clear-icache", action="store_true")
    pause_cmd = commands.add_parser("pause")
    pause_cmd.add_argument("state", choices=("on", "off"))
    adv_cmd = commands.add_parser("frame-advance")
    adv_cmd.add_argument("num_frames", nargs="?", type=int, default=1)
    adv_cmd.add_argument("--stop-on-non-empty-draw", action="store_true")
    for name in ("iop-read32", "iop-write32", "spu2-ram"):
        cmd = commands.add_parser(name)
        cmd.add_argument("address", type=number)
        if name == "iop-write32":
            cmd.add_argument("value", type=number)
        if name == "spu2-ram":
            cmd.add_argument("words", type=number)
    vm_cmd = commands.add_parser("set-voice-mask")
    vm_cmd.add_argument("mask", type=number)
    tap_cmd = commands.add_parser("set-pcm-tap")
    tap_cmd.add_argument("tap", type=str)
    commands.add_parser("read-pcm")
    rev_cmd = commands.add_parser("set-reverb-returns")
    rev_cmd.add_argument("returns", type=number)
    commands.add_parser("read-voice-events")
    smt_cmd = commands.add_parser("start-mix-trace")
    smt_cmd.add_argument("game_crc", type=number)
    smt_cmd.add_argument("--input-mask", type=number)
    rmt_cmd = commands.add_parser("read-mix-trace")
    rmt_cmd.add_argument("epoch", type=number)
    rmt_cmd.add_argument("count", type=number)
    im_cmd = commands.add_parser("set-input-mask")
    im_cmd.add_argument("mask", nargs="?", type=number)
    po_cmd = commands.add_parser("set-pad-override")
    po_cmd.add_argument("--port", type=int, default=0)
    po_cmd.add_argument("--mode", type=int, default=0)
    po_cmd.add_argument("--buttons", type=number, default=0xFFFF)
    po_cmd.add_argument("--rx", type=number, default=0x7F)
    po_cmd.add_argument("--ry", type=number, default=0x7F)
    po_cmd.add_argument("--lx", type=number, default=0x7F)
    po_cmd.add_argument("--ly", type=number, default=0x7F)
    po_cmd.add_argument("--start-offset", type=int, default=0)
    po_cmd.add_argument("--duration-polls", type=int, default=0)
    po_cmd.add_argument("--run-id", type=int, default=0)
    pe_cmd = commands.add_parser("read-pad-events")
    pe_cmd.add_argument("--port", type=int, default=0)
    we_cmd = commands.add_parser("write-ee-code32")
    we_cmd.add_argument("address", type=number)
    we_cmd.add_argument("value", type=number)
    ps_cmd = commands.add_parser("set-pad-schedule")
    ps_cmd.add_argument("port", type=int)
    ps_cmd.add_argument("mode", type=int)
    ps_cmd.add_argument("tick_ee_addr", type=number)
    ps_cmd.add_argument("run_id", type=number)
    ps_cmd.add_argument("segments_json", type=str)
    pss_cmd = commands.add_parser("read-pad-schedule-status")
    pss_cmd.add_argument("--port", type=int, default=0)
    gpt_cmd = commands.add_parser("set-gs-prim-tap")
    gpt_cmd.add_argument("enable", type=int)
    gpt_cmd.add_argument("--prim-mask", type=number, default=0x7F)
    gpt_cmd.add_argument("--flags", type=number, default=0)
    gpt_cmd.add_argument("--max-prims", type=int, default=1024)
    commands.add_parser("read-gs-prim-frame")
    cgf_cmd = commands.add_parser("capture-gs-frame")
    cgf_cmd.add_argument("--width", type=int, default=0)
    cgf_cmd.add_argument("--height", type=int, default=0)
    cgf_cmd.add_argument("--flags", type=number, default=0)
    cgf_cmd.add_argument("--out", type=Path)
    smw_cmd = commands.add_parser("set-memory-watch")
    smw_cmd.add_argument("slot_id", type=int)
    smw_cmd.add_argument("action", type=int)
    smw_cmd.add_argument("domain", type=int)
    smw_cmd.add_argument("width", type=int)
    smw_cmd.add_argument("address", type=number)
    smw_cmd.add_argument("condition", type=int)
    smw_cmd.add_argument("compare_value", type=number)
    smw_cmd.add_argument("compare_mask", type=number)
    smw_cmd.add_argument("--post-trigger-events", type=int, default=0)
    smw_cmd.add_argument("--sample-mask", type=int, default=1)
    smw_cmd.add_argument("--flags", type=int, default=0)
    rwe_cmd = commands.add_parser("read-watch-events")
    rwe_cmd.add_argument("--max-events", type=int, default=256)
    rwe_cmd.add_argument("--flags", type=int, default=0)
    rmw_cmd = commands.add_parser("reset-memory-watches")
    rmw_cmd.add_argument("--mode", type=int, default=1)
    rve_cmd = commands.add_parser("read-voice-events-ex")
    rve_cmd.add_argument("--start-cursor", type=int, default=0)
    rve_cmd.add_argument("--max-events", type=int, default=256)
    rmte_cmd = commands.add_parser("read-mix-trace-ex")
    rmte_cmd.add_argument("epoch", type=number)
    rmte_cmd.add_argument("count", type=number)
    set_cmd = commands.add_parser("set-exec-tap")
    set_cmd.add_argument("slot_id", type=int)
    set_cmd.add_argument("action", type=int)
    set_cmd.add_argument("flags", type=number)
    set_cmd.add_argument("pc_addr", type=number)
    set_cmd.add_argument("--max-hits", type=int, default=0)
    ret_cmd = commands.add_parser("read-exec-trace")
    ret_cmd.add_argument("--max-events", type=int, default=256)
    ret_cmd.add_argument("--flags", type=int, default=0)
    rzet_cmd = commands.add_parser("reset-exec-taps")
    rzet_cmd.add_argument("--mode", type=int, default=1)
    shw_cmd = commands.add_parser("set-hw-watchpoint")
    shw_cmd.add_argument("slot_id", type=int)
    shw_cmd.add_argument("action", type=int)
    shw_cmd.add_argument("cond_mask", type=number)
    shw_cmd.add_argument("flags", type=number)
    shw_cmd.add_argument("start_addr", type=number)
    shw_cmd.add_argument("end_addr", type=number)
    shw_cmd.add_argument("--max-hits", type=int, default=0)
    rhw_cmd = commands.add_parser("read-hw-watch-events")
    rhw_cmd.add_argument("--max-events", type=int, default=256)
    rhw_cmd.add_argument("--flags", type=int, default=0)
    rzhw_cmd = commands.add_parser("reset-hw-watchpoints")
    rzhw_cmd.add_argument("--mode", type=int, default=1)
    sgr_cmd = commands.add_parser("set-gs-prim-ring")
    sgr_cmd.add_argument("enable", type=int)
    sgr_cmd.add_argument("--capacity", type=int, default=60)
    sgr_cmd.add_argument("--skip-empty", action="store_true")
    sgr_cmd.add_argument("--ranges-json", type=str, default="[]")
    commands.add_parser("read-gs-prim-ring-frame")
    srs_cmd = commands.add_parser("save-ram-snapshot")
    srs_cmd.add_argument("slot_id", type=int)
    lrs_cmd = commands.add_parser("load-ram-snapshot")
    lrs_cmd.add_argument("slot_id", type=int)
    crs_cmd = commands.add_parser("clear-ram-snapshots")
    crs_cmd.add_argument("slot_id", nargs="?", type=int)
    capture = commands.add_parser("capture")
    capture.add_argument("seconds", type=float)
    capture.add_argument("output", type=Path)
    capture.add_argument("--tap", choices=TAPS, default="final")
    capture.add_argument("--voices", type=number, default=ALL_VOICES)
    capture.add_argument("--reverb-returns", type=number, choices=range(4), default=3)
    capture.add_argument("--input", type=number, choices=range(4),
                         help="enable bits for each core's input stream (and CDDA on core 1)")
    return parser


def main():
    parser = build_arg_parser()
    args = parser.parse_args()
    if args.schema:
        print(json.dumps(load_protocol_schema(), indent=2))
        return
    if not args.command:
        parser.error("A command or --schema is required")
    if args.command == "capture" and not 0 <= args.voices <= ALL_VOICES:
        parser.error("--voices must be a 48-bit unsigned mask")

    with open_socket(args.slot, args.socket, timeout=args.timeout) as sock:
        probe = Probe(sock)
        if args.command == "snapshot":
            print(json.dumps(probe.snapshot(), indent=2))
        elif args.command == "capabilities":
            print(json.dumps(probe.capabilities(), indent=2))
        elif args.command == "clock":
            print(json.dumps(probe.clock(), indent=2))
        elif args.command == "spu2-status":
            print(json.dumps(probe.spu2_status(), indent=2))
        elif args.command == "game-info":
            print(json.dumps(probe.game_info(), indent=2))
        elif args.command == "last-error":
            print(json.dumps(probe.last_error(clear=args.clear), indent=2))
        elif args.command == "speed":
            print(json.dumps(probe.set_speed_mode(args.mode, scalar=args.scalar), indent=2))
        elif args.command == "save-sync":
            print(json.dumps(probe.save_state_sync(slot=args.state_slot, path=args.path, backup=args.backup), indent=2))
        elif args.command == "load-sync":
            print(json.dumps(probe.load_state_sync(slot=args.state_slot, path=args.path, backup=args.backup), indent=2))
        elif args.command == "mem-read":
            if args.out is not None:
                if args.size <= 0:
                    parser.error("mem-read --out requires size > 0")
                remaining = args.size
                offset = 0
                chunks = 0
                with args.out.open("wb") as out_f:
                    while remaining > 0:
                        take = min(remaining, MAX_BULK_READ_BYTES)
                        out_f.write(probe.read_memory_bulk(args.domain, args.address + offset, take))
                        offset += take
                        remaining -= take
                        chunks += 1
                print(json.dumps({"domain": args.domain, "address": args.address, "size": args.size, "chunks": chunks, "out": str(args.out)}, indent=2))
            else:
                print(probe.read_memory_bulk(args.domain, args.address, args.size).hex())
        elif args.command == "mem-write":
            print(json.dumps(probe.write_memory_bulk(args.domain, args.address, bytes.fromhex(args.hex_bytes), clear_icache=args.clear_icache), indent=2))
        elif args.command == "pause":
            print(json.dumps(probe.set_paused(args.state == "on"), indent=2))
        elif args.command == "frame-advance":
            print(json.dumps(probe.frame_advance(args.num_frames, stop_on_non_empty_draw=args.stop_on_non_empty_draw), indent=2))
        elif args.command == "iop-read32":
            print(f"0x{probe.read_iop32(args.address):08x}")
        elif args.command == "iop-write32":
            probe.write_iop32(args.address, args.value)
        elif args.command == "spu2-ram":
            print(probe.read_spu2_ram(args.address, args.words).hex())
        elif args.command == "set-voice-mask":
            probe.set_voice_mask(args.mask)
        elif args.command == "set-pcm-tap":
            probe.set_pcm_tap(args.tap)
        elif args.command == "read-pcm":
            tick, count, raw = probe.read_pcm()
            print(json.dumps({"first_tick": tick, "count": count, "pcm_hex": raw.hex()}, indent=2))
        elif args.command == "set-reverb-returns":
            probe.set_reverb_returns(args.returns)
        elif args.command == "read-voice-events":
            events, lost = probe.read_voice_events()
            print(json.dumps({"events": events, "lost": lost}, indent=2))
        elif args.command == "start-mix-trace":
            print(json.dumps(probe.start_mix_trace(args.game_crc, input_mask=args.input_mask), indent=2))
        elif args.command == "read-mix-trace":
            print(json.dumps(probe.read_mix_trace(args.epoch, args.count), indent=2, default=_json_default))
        elif args.command == "set-input-mask":
            print(json.dumps({"input_mask": probe.set_input_mask(args.mask)}, indent=2))
        elif args.command == "set-pad-override":
            print(json.dumps(probe.set_pad_override(args.port, args.mode, args.buttons, args.rx, args.ry, args.lx, args.ly, args.start_offset, args.duration_polls, args.run_id), indent=2))
        elif args.command == "read-pad-events":
            print(json.dumps(probe.read_pad_events(args.port), indent=2))
        elif args.command == "write-ee-code32":
            probe.write_ee_code32(args.address, args.value)
        elif args.command == "set-pad-schedule":
            print(json.dumps(probe.set_pad_schedule(args.port, args.mode, args.tick_ee_addr, args.run_id, json.loads(args.segments_json)), indent=2))
        elif args.command == "read-pad-schedule-status":
            print(json.dumps(probe.read_pad_schedule_status(args.port), indent=2))
        elif args.command == "set-gs-prim-tap":
            print(json.dumps(probe.set_gs_prim_tap(bool(args.enable), args.prim_mask, args.flags, args.max_prims), indent=2))
        elif args.command == "read-gs-prim-frame":
            print(json.dumps(probe.read_gs_prim_frame(), indent=2, default=_json_default))
        elif args.command == "capture-gs-frame":
            cap = probe.capture_gs_frame(args.width, args.height, args.flags)
            if args.out is not None:
                args.out.write_bytes(cap["png"])
                print(json.dumps({"width": cap["width"], "height": cap["height"], "png_bytes": len(cap["png"]), "out": str(args.out)}, indent=2))
            else:
                print(json.dumps(cap, indent=2, default=_json_default))
        elif args.command == "set-memory-watch":
            print(json.dumps(probe.set_memory_watch(args.slot_id, args.action, args.domain, args.width, args.address, args.condition, args.compare_value, args.compare_mask, args.post_trigger_events, args.sample_mask, args.flags), indent=2))
        elif args.command == "read-watch-events":
            print(json.dumps(probe.read_watch_events(args.max_events, args.flags), indent=2, default=_json_default))
        elif args.command == "reset-memory-watches":
            print(json.dumps(probe.reset_memory_watches(args.mode), indent=2))
        elif args.command == "read-voice-events-ex":
            print(json.dumps(probe.read_voice_events_ex(args.start_cursor, args.max_events), indent=2))
        elif args.command == "read-mix-trace-ex":
            print(json.dumps(probe.read_mix_trace_ex(args.epoch, args.count), indent=2, default=_json_default))
        elif args.command == "set-exec-tap":
            print(json.dumps(probe.set_exec_tap(args.slot_id, args.action, args.flags, args.pc_addr, args.max_hits), indent=2))
        elif args.command == "read-exec-trace":
            print(json.dumps(probe.read_exec_trace(args.max_events, args.flags), indent=2, default=_json_default))
        elif args.command == "reset-exec-taps":
            print(json.dumps(probe.reset_exec_taps(args.mode), indent=2))
        elif args.command == "set-hw-watchpoint":
            print(json.dumps(probe.set_hw_watchpoint(args.slot_id, args.action, args.cond_mask, args.flags, args.start_addr, args.end_addr, args.max_hits), indent=2))
        elif args.command == "read-hw-watch-events":
            print(json.dumps(probe.read_hw_watch_events(args.max_events, args.flags), indent=2, default=_json_default))
        elif args.command == "reset-hw-watchpoints":
            print(json.dumps(probe.reset_hw_watchpoints(args.mode), indent=2))
        elif args.command == "set-gs-prim-ring":
            print(json.dumps(probe.set_gs_prim_ring(bool(args.enable), args.capacity, args.skip_empty, json.loads(args.ranges_json)), indent=2))
        elif args.command == "read-gs-prim-ring-frame":
            print(json.dumps(probe.read_gs_prim_ring_frame(), indent=2, default=_json_default))
        elif args.command == "save-ram-snapshot":
            print(json.dumps(probe.save_ram_snapshot(args.slot_id), indent=2))
        elif args.command == "load-ram-snapshot":
            print(json.dumps(probe.load_ram_snapshot(args.slot_id), indent=2))
        elif args.command == "clear-ram-snapshots":
            print(json.dumps({"cleared": probe.clear_ram_snapshots(args.slot_id)}, indent=2))
        else:
            print(json.dumps(probe.capture(
                args.seconds, args.output, args.tap, args.voices, args.reverb_returns,
                input_mask=args.input,
            ), indent=2))


if __name__ == "__main__":
    main()
