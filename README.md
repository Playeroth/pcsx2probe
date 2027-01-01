# PCSX2 Probe (`probe-ipc`)

This fork extends PCSX2's PINE IPC server (`127.0.0.1:28011` by default) with deterministic runtime inspection and input-override opcodes while remaining fully compatible with standard PINE clients.

## Enabling PINE IPC

1. Open **Settings → Advanced** and enable **PINE** (default slot `28011`, loopback `127.0.0.1`).
2. Connect any TCP client using the standard PINE framing (`<u32 total_len>` + concatenated opcodes).

## Standard PINE Opcodes (`0x00`–`0x0F`)

All upstream PINE opcodes are preserved (`MsgRead8/16/32/64`, `MsgWrite8/16/32/64`, `MsgVersion`, `MsgSaveState`, `MsgLoadState`, `MsgTitle`, `MsgID`, `MsgUUID`, `MsgGameVersion`, `MsgStatus`), allowing external tools and loopback bridges to read/write EE RAM and query emulator status over TCP.

## Extended `ProbeOpcode`s (`pcsx2/PINE.h`, `pcsx2/PINE.cpp`)

| Opcode | Name | Description |
| --- | --- | --- |
| `0x80` | `ReadIOP32` | Read a 32-bit word from IOP memory. |
| `0x81` | `WriteIOP32` | Write a 32-bit word to IOP memory. |
| `0x82` | `SPU2Snapshot` | Capture current SPU2 core/voice register state. |
| `0x83` | `SetVoiceMask` | Isolate or mute individual SPU2 voices. |
| `0x84` | `SetPCMTap` | Enable/configure SPU2 PCM capture tap. |
| `0x85` | `ReadPCM` | Drain captured SPU2 PCM frames. |
| `0x86` | `SetReverbReturns` | Toggle SPU2 reverb return paths. |
| `0x87` | `ReadSPU2RAM` | Read a slice of SPU2 sound RAM. |
| `0x88` | `ReadVoiceEvents` | Drain recorded SPU2 voice key-on/key-off events. |
| `0x89` | `StartMixTrace` | Begin deterministic SPU2 mix trace recording. |
| `0x8A` | `ReadMixTrace` | Read recorded SPU2 mix trace samples. |
| `0x8B` | `SetInputMask` | Mask/unmask SPU2 input channels. |
| `0x8C` | `SetPadOverride` | Schedule deterministic virtual DualShock 2 pad overrides per SIO2 poll. |
| `0x8D` | `ReadPadEvents` | Drain recorded SIO2 pad poll events. |
| `0x8E` | `SetProbeOverlay` | Display, hide, or update a generic probe tool panel (detached Qt6 window in GUI mode; ImGui fallback in no-GUI mode) with title, checkboxes, and monospace text lines. |
| `0x8F` | `PollProbeOverlay` | Query overlay visibility and drain pending checkbox toggle events. |
| `0x90` | `WriteEECode32` | Write a 32-bit aligned word to EE RAM and invalidate the corresponding recompiler cache entry. |
| `0x91` | `SetPadSchedule` | Schedule a multi-segment virtual DualShock 2 input timeline anchored to an EE tick counter. |
| `0x92` | `ReadPadScheduleStatus` | Read active status and progress of the scheduled DualShock 2 timeline. |
| `0x93` | `SetGSPrimTap` | Enable/configure GS primitive capture tap. |
| `0x94` | `ReadGSPrimFrame` | Read the latest captured GS primitive frame snapshot. |
| `0x95` | `CaptureGSFrame` | Capture the current GS display frame as an encoded PNG buffer. |
| `0x96` | `SetProbeOverlayControls` | Configure interactive buttons and text inputs on the detached probe overlay window. |
| `0x97` | `PollProbeOverlayControls` | Drain pending overlay button clicks, text submits, and text input values. |
| `0x98` | `SetPaused` | Pause (`0x01`) or resume (`0x00`) the active VM on the CPU thread; replies `[u8 paused_now, u8 changed]`. |
| `0x99` | `GetProbeCapabilities` | Query probe protocol version, implemented opcode range/bitmask, feature flags, and monotonic `session_epoch` (callable without a running VM). |
| `0x9A` | `ReadEmulationClock` | Atomically snapshot `(session_epoch, vm_state, ee_cycles, spu2_ticks, vsync_frame, pad_poll_seq, spu2_sample_rate)` on the CPU thread. |
| `0x9B` | `SetMemoryWatch` | Arm, update, or remove a boundary-sampled EE/IOP memory watch slot (`0..31`) with optional pre-trigger freeze mode. |
| `0x9C` | `ReadWatchEvents` | Drain or peek timestamped memory-watch events (with exact `[prev_tick -> cur_tick]` boundary intervals) and ring integrity counters. |
| `0x9D` | `ResetMemoryWatches` | Clear ring/counters (`mode=0`) or disarm all watches and clear ring/counters (`mode=1`). |
| `0x9E` | `ReadVoiceEventsEx` | Cursor-based SPU2 voice event read stamped with `session_epoch`, `spu2_epoch`, `next_cursor`, `lost_events`, and `reset_count`. |
| `0x9F` | `ReadMixTraceEx` | `session_epoch`-stamped SPU2 mix trace read alongside `0x89`/`0x8A`. |
| `0xA0` | `SetExecTap` | Arm, update, or remove a non-halting EE execution call-tap slot. |
| `0xA1` | `ReadExecTrace` | Drain or peek EE execution call-tap events and ring integrity counters. |
| `0xA2` | `ResetExecTaps` | Clear execution tap ring or disarm all execution taps. |
| `0xA3` | `SetHwWatchpoint` | Arm, update, or remove a non-halting EE hardware memory watchpoint. |
| `0xA4` | `ReadHwWatchEvents` | Drain or peek EE hardware watchpoint events and ring integrity counters. |
| `0xA5` | `ResetHwWatchpoints` | Clear hardware watchpoint ring or disarm all watchpoints. |
| `0xA6` | `SetGSPrimRing` | Enable/configure the GS primitive ring buffer and optional sampled EE RAM ranges. |
| `0xA7` | `ReadGSPrimRingFrame` | Pop the oldest buffered GS primitive frame and attached EE RAM snapshot. |
| `0xA8` | `SaveRamSnapshot` | Capture an in-memory savestate snapshot into slot `0..31` (up to 16 active). |
| `0xA9` | `LoadRamSnapshot` | Restore an in-memory savestate snapshot via zero-copy spans and bump `session_epoch`. |
| `0xAA` | `ClearRamSnapshots` | Clear one in-memory snapshot slot or all active snapshot slots. |
| `0xAB` | `ReadSPU2ProbeStatus` | Read SPU2 probe lifecycle status, overflow/discontinuity reason, and loss counters. |
| `0xAC` | `GetLastProbeError` | Read (and optionally clear) the structured last probe error code, opcode, epoch, and UTF-8 message. |
| `0xAD` | `SetSpeedMode` | Set runtime speed mode (`Nominal`/`Turbo`/`Slomo`/`Unlimited`) and optional scalar (`[0.05, 10.0]`, in-memory only; unconditionally restored on disconnect/deinit). |
| `0xAE` | `SaveStateSync` | Synchronously save state (`zip_on_thread=false`) to slot `0..10` or explicit UTF-8 path with optional backup flag (`backup_used` reflects whether backup was requested). |
| `0xAF` | `LoadStateSync` | Preflight-validate archive, then synchronously load state from slot `0..10` or explicit UTF-8 path without resetting the VM on missing/bad files. |
| `0xB0` | `ReadMemoryBulk` | Bulk read up to `1,999,936` bytes from EE Main RAM (`0`), IOP RAM (`1`), or SPU2 RAM (`2`, byte offset). |
| `0xB1` | `WriteMemoryBulk` | Bulk write up to `649,983` bytes to EE Main RAM (`0`), IOP RAM (`1`), or SPU2 RAM (`2`, byte offset) with optional `clear_icache` (EE/IOP only). |
| `0xB2` | `FrameAdvance` | Advance a paused VM by `1..600` frames (optionally stopping on the first non-empty GS draw) and auto-pause before replying; desktop `FrameAdvance` hotkey interrupts an active IPC wait with `CorruptOrInvalidState`. |
| `0xB3` | `GetGameInfo` | Read current disc/executable CRC, serial, version, English-preferred title, and active ELF path on the CPU thread (read-only). |

### Machine-Readable Schema & Agent vs Human-Only Opcodes

- A machine-readable protocol manifest lives at `tools/pine_probe/protocol_schema.json` (also printed by `python tools/pine_probe/probe.py --schema`). It includes `record_layouts` (exact byte structs for GS primitive headers/vertices, watch events, execution trace events, and hardware watchpoint events), `enums`, `cli_command` mappings for every `agent_facing` opcode `0x80`–`0xB3`, and behavioral `notes`.
- **Behavioral contract notes (Phase 2A):**
  - `0x8C` `SetPadOverride`: `mode=1` (continuous override) now rejects nonzero `start_offset` or `duration_polls` with `InvalidArg`; use `mode=2` for poll-scheduled duration (`mode=0` clear preserves legacy defaults).
  - `0x93(false)` vs `0xA6(false)`: disabling `0x93` (`SetGSPrimTap`) stops both the primary tap and the ring buffer and clears ring RAM ranges; disabling `0xA6` (`SetGSPrimRing`) stops only the ring and leaves the primary tap enabled.
  - `0x94` / `0xA7` disabled vs empty: both return `UnsupportedInMode` when their tap/ring is disabled (direct socket-thread dispatch without CPU-thread stall), and return `OK` with an empty v2 header (`frame_seq=0, total_prims=0`) when enabled before the first frame commits or after a discontinuity.
  - `0x88` / `0x9E` / `0xAB` SPU2 key events: `SetProbeTap(non-Off)` bumps `spu2_epoch` without incrementing `reset_count`, clears buffered key events and `lost_voice_events`, and idle key events continue recording while `tap == Off` (capped at `4096`, pausing without appending or bumping `lost_voice_events` when `stop_reason` is `Overflow` or `TickDiscontinuity`).
  - `0xB2` `FrameAdvance`: server waits in bounded `50 ms` polling slices for completion, epoch jump (`CorruptOrInvalidState`, leaving VM state unchanged), manual pause / desktop `FrameAdvance` hotkey interruption (`CorruptOrInvalidState`), shutdown (`VmNotRunning`), or client disconnect (`IoError`; half-closing the write side via `shutdown(SHUT_WR)` is treated as disconnected). Under `AdvancedFrameDisplay == false`, `0xB2.vsync_frame == clock().vsync_frame == gs_vsync_count`; under `AdvancedFrameDisplay == true`, `0xB2.vsync_frame == clock().vsync_frame == gs_vsync_count + 1` (and `frames_elapsed` counts `VSyncStart` boundaries crossed).
- **Human-only detached overlay opcodes** (`0x8E` `SetProbeOverlay`, `0x8F` `PollProbeOverlay`, `0x96` `SetProbeOverlayControls`, `0x97` `PollProbeOverlayControls`) are marked `agent_facing: false` in `protocol_schema.json` and are intended for interactive UI tools rather than automated agents.
- **Structured `ProbeErrorCode` values (`0xAC`):** `0 = None`, `1 = InvalidArg`, `2 = VmNotRunning`, `3 = Busy`, `4 = Timeout`, `5 = TooLarge`, `6 = IoError`, `7 = CorruptOrInvalidState`, `8 = UnsupportedInMode`, `9 = InternalError`. The bare 5-byte `0xFF` failure frame is preserved; follow up with `0xAC` for details (cleared on disconnect).
- **Bulk write framing limit:** `MAX_IPC_SIZE = 650,000` bytes and `MAX_IPC_RETURN_SIZE = 2,000,000` bytes. `WriteMemoryBulk` (`0xB1`) supports up to **`649,983` payload bytes** (`4B length + 1B opcode + 12B header + payload <= 650,000`). Frames exceeding `650,000` bytes are rejected by `ValidateFrameLength` and the connection is closed per PINE framing.

### Remote Probe Window Protocol (`0x8E` / `0x8F`)

`SetProbeOverlay` (`0x8E`) and `PollProbeOverlay` (`0x8F`) execute directly on the PINE socket thread against mutex-guarded `ProbeOverlayUI` state (up to 8192 bytes, no VM-pause stall), present in a detached native Qt6 tool window (`pcsx2-qt/ProbeOverlayWindow.{h,cpp}`, positioned beside the main window with `Qt::WA_ShowWithoutActivating` and selectable monospace text; falls back to in-viewport ImGui with `ImGuiWindowFlags_NoNav` only in no-GUI mode), and auto-clear on PINE disconnect or `ImGuiManager::Shutdown(true)`:

- **`0x8E` Hide shorthand:** `[0x00]` (1 byte) hides the window without clearing pending click events or stored lines/toggles.
- **`0x8E` Full update:** `[0x01, u8 title_len, title..., u8 toggle_count (<=16), (u8 id, u8 state, u8 label_len, label...)..., u8 line_count (<=32), (u8 text_len, text...)...]`. Preserves any unpolled click-queue state for matching toggle IDs.
- **`0x8F` Poll reply:** `[u8 visible, u8 event_count, (u8 toggle_id, u8 new_state)...]`.
- **`0x90` EE code write:** `[u32 addr (4-byte aligned), u32 value]` — writes EE RAM on the CPU thread and calls `Cpu->Clear(addr, 1)`.
- **`0x98` Pause control:** `[u8 want_paused]` (`0` = resume, non-zero = pause) → `[u8 paused_now, u8 changed]`.
- **`0x99` Probe capabilities:** `[]` → `[u32 protocol_version, u8 min_opcode, u8 max_opcode, u16 reserved, u64 opcode_mask, u64 feature_flags, u64 session_epoch]` (32 bytes LE).
- **`0x9A` Emulation clock:** `[]` → `[u64 session_epoch, u8 vm_state, u8 flags, u16 reserved, u64 ee_cycles, u32 spu2_ticks, u32 vsync_frame, u32 pad_poll_seq (mod 2^32), u32 spu2_sample_rate]` (36 bytes LE).
- **`0x9B` Memory watch:** `[u8 slot_id (0..31), u8 action (0/1), u8 domain (0=EE,1=IOP), u8 width (1/2/4), u32 address, u32 condition (0..4), u32 compare_value, u32 compare_mask, u16 post_trigger_events (<4096), u8 sample_mask, u8 flags]` (24 bytes LE) → `[u8 slot_id, u8 active_count, u16 reserved, u32 initial_value, u32 ring_capacity]` (12 bytes LE).
- **`0x9C` Read watch events:** `[u16 max_events (<=1024), u8 flags (bit0=PEEK, bit1=UNFREEZE, 0x03 invalid), u8 reserved=0]` (4 bytes LE) → 36-byte header + N × 56-byte `[session_epoch, prev_ee_cycles, ee_cycles, prev_spu2_ticks, spu2_ticks, prev_vsync_frame, vsync_frame, pad_poll_seq, watch_id, sample_point, event_flags, old_val, new_val]` records.
- **`0x9D` Reset memory watches:** `[u8 mode (0=clear ring/re-seed, 1=disarm all+clear)]` → `[u8 active_watches, u8 ring_state, u16 reserved]` (4 bytes LE).
- **`0x9E` Read voice events (cursor):** `[u32 start_cursor, u32 max_events (<=4096)]` (8 bytes LE) → 32-byte header `[u64 session_epoch, u32 spu2_epoch, u32 next_cursor, u32 returned_events, u32 remaining_events, u32 lost_events, u32 reset_count]` + N × 24-byte `ProbeVoiceEvent` records.
- **`0x9F` Read mix trace (epoch-stamped):** `[u32 epoch, u32 count (<=2048)]` (8 bytes LE) → 24-byte header `[u64 session_epoch, u32 epoch, u32 first_tick, u32 frames, u32 dropped]` + N × 12 × `s32` samples.
- **CLI `-pause`:** Starts the VM paused immediately after boot/`-statefile` restore (without modifying `PCSX2.ini`).

## Building & Deploying (`build-msvc`)

```powershell
.\tools\build_probe.ps1
```

Builds `pcsx2-qt` (`Release`), `common_test`, and `core_test` from `build-msvc` and runs all C++ and Python probe validation gates. Pass `-Deploy` to copy `pcsx2-qt.exe` to `build\probe-runtime-pad-override\pcsx2-qtx64.exe` (or `-DeployDir`).

---

# PCSX2

![Windows Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/windows_build_matrix.yml?label=%F0%9F%96%A5%EF%B8%8F%20Windows%20Builds)
![Linux Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/linux_build_matrix.yml?label=%F0%9F%90%A7%20Linux%20Builds)
![MacOS Build Status](https://img.shields.io/github/actions/workflow/status/PCSX2/pcsx2/macos_build_matrix.yml?label=%F0%9F%8D%8E%20MacOS%20Builds)
[![Codacy Badge](https://app.codacy.com/project/badge/Grade/1f7c0d75fec74d6daa6adb084e5b4f71)](https://app.codacy.com/gh/PCSX2/pcsx2/dashboard?utm_source=github.com&utm_medium=referral&utm_content=PCSX2/pcsx2&utm_campaign=Badge_Grade)
[![Discord Server](https://img.shields.io/discord/309643527816609793?color=%235CA8FA&label=PCSX2%20Discord&logo=discord&logoColor=white)](https://discord.com/invite/TCz3t9k)

PCSX2 is a free and open-source PlayStation 2 (PS2) emulator. Its purpose is to emulate the PS2's hardware, using a combination of MIPS CPU [Interpreters](<https://en.wikipedia.org/wiki/Interpreter_(computing)>), [Recompilers](https://en.wikipedia.org/wiki/Dynamic_recompilation) and a [Virtual Machine](https://en.wikipedia.org/wiki/Virtual_machine) which manages hardware states and PS2 system memory. This allows you to play PS2 games on your PC, with many additional features and benefits.

## Project Details

PCSX2 has been in development for more than 20 years. Past versions could only run a few public domain game demos, but newer versions can run most games at full speed, including popular titles such as Final Fantasy X and Devil May Cry 3. Visit the [PCSX2 compatibility list](https://pcsx2.net/compat/) to check the latest compatibility status of games (with more than 2500 titles tested).

Installers and binaries for both stable and nightly builds are available from [our website](https://pcsx2.net/downloads/).

## System Requirements

PCSX2 supports Windows, Linux, and Mac platforms. Our [setup documentation page](https://pcsx2.net/docs/setup/requirements) contains additional details on software and hardware requirements.

Please note that a BIOS dump from a legitimately-owned PS2 console is required to use the emulator. For more information, visit [this page](https://pcsx2.net/docs/setup/bios/).

## Contributing / Building

PCSX2 supports translation into other languages using [Crowdin](https://crowdin.com/project/pcsx2-emulator).

See the [Contribution Guide](https://pcsx2.net/docs/contributing/) for more info on how to contribute.
