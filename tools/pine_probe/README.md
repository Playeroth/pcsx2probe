# PCSX2 PINE probes

These probes inspect the running emulator. Enable PINE in PCSX2, boot a game, and use Python 3.10 or later. Windows uses loopback TCP. Unix uses the standard PCSX2 PINE socket.

```text
python tools/pine_probe/probe.py snapshot
python tools/pine_probe/probe.py iop-read32 0x00002000
python tools/pine_probe/probe.py spu2-ram 0x2800 32
python tools/pine_probe/probe.py capture 8 final.wav > final.json
python tools/pine_probe/probe.py capture 8 core1.wav --tap core1-wet --voices 0x1000000 > core1.json
```

A snapshot is a consistent read at an emulation-thread boundary. It includes the current emulated VSync counter, SPU2 mixer tick, sample rate, and the state of both cores and all 48 voices. Use a voice's SSA with the SPU2 RAM read to match resident ADPCM to a source sample. SSA, LSA, NAX and SPU2 RAM read addresses are 16-bit word offsets. The game-side cue, bank and disc IDs require game-side evidence. KON and KOFF are pending emulator fields and can clear between snapshots. While a tap runs, the probe separately records applied key-on and key-off events with exact SPU2 ticks, voice IDs and source settings. A key-on tick marks application of the command. The first audible sample depends on the data, envelope and routing.

The all-voice mask and both reverb returns give the reference mix at the chosen tap. Voice isolation omits selected contributions from the dry and wet sums after decoding and envelope progression. Core input streams, modulation and previous reverb history can still affect the result. Voice masking also changes the mixed bus values written into emulated RAM.

The reverb return mask gates what is added to each core's dry bus. The core still runs its reverb DSP, and the wet tap still sees the effect return multiplied by its FX volume. Muting core 0's return also changes the signal reaching core 1. Capture with both returns and all voices enabled when measuring original behavior. Close the PINE session to restore default routing and stop the tap.

The final tap is signed stereo PCM at the console rate, typically 48 kHz for PS2. It is clipped at the same point as the input to PCSX2's host-side DC filter. Wet taps are the selected core's FX-volume-scaled return, before master gain and clipped to signed 16-bit for capture. Backend resampling, time stretching and output volume happen later. The client records the first SPU2 tick and snapshots bracketing the PCM. Resetting the SPU2 or loading a savestate clears the probe state. The tap stops and reports a fault on overflow or a mixer tick discontinuity. The capture client retries a rejected capture request for up to two seconds to tolerate temporary emulation-thread stalls. The PCM tick and fault checks still apply.

## Wire format

Each extension request is a single command in the normal PINE frame. Request and response fields are little-endian. The response begins with the four-byte PINE length and one-byte status. A result below refers to the bytes following that header.

| Opcode | Request arguments | Result |
| --- | --- | --- |
| `0x80` | `u32 address` | `u32` at the aligned IOP RAM address |
| `0x81` | `u32 address, u32 value` | Empty after writing aligned IOP RAM and invalidating the IOP recompiler |
| `0x82` | Empty | Versioned snapshot described by `LAYOUT`, `CORE`, and `VOICE` in `probe.py` |
| `0x83` | `u64 mask`, bits 0–47 | Empty. Bit `24 × core + voice` enables a voice |
| `0x84` | `u8 tap` | Empty. 0 stops, 1 starts final, 2 starts core 0 wet, 3 starts core 1 wet. Start clears unread PCM |
| `0x85` | `u32 max_frames`, 1–4096 | `u32 first_tick, u32 count, u32 fault_count`, then `count` pairs of interleaved signed 16-bit L/R samples |
| `0x86` | `u8 mask`, bits 0–1 | Empty. One enable bit for the FX return summed into each core's mixer |
| `0x87` | `u32 word_address, u32 word_count`, 1–32768 words | Raw SPU2 RAM bytes |
| `0x88` | Empty | `u32 count, u32 lost`, then `count` key events in `EVENT` layout. Starting a tap clears this log |

Snapshot layout version 1 contains the header followed by two core records. Each core record is followed by its 24 voice records. Routing bits 0–3 are dry L/R and wet L/R. Source flags bits 0–1 are noise and pitch modulation. ADSR phases 0 through 4 are stopped, attack, decay, sustain and release. The SPU2 tick is an unsigned counter that wraps at 32 bits. The capture buffer has room for 262,144 frames and preserves its intact prefix if capture stops with a fault.

Keep the fork generic. Store any game-specific offsets, sample mappings, media and behavioral findings in the research workspace.
