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
| `0x8E` | `SetProbeOverlay` | Display, hide, or update a generic ImGui overlay panel (title, checkboxes, text lines). |
| `0x8F` | `PollProbeOverlay` | Query overlay visibility and drain pending checkbox toggle events. |
| `0x90` | `WriteEECode32` | Write a 32-bit aligned word to EE RAM and invalidate the corresponding recompiler cache entry. |

## Building & Deploying (`build-msvc`)

```powershell
.\tools\build_probe.ps1
```

Builds `pcsx2-qt` (`Release`) from `build-msvc` and copies `pcsx2-qt.exe` to `build\probe-runtime-pad-override\pcsx2-qtx64.exe`.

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
