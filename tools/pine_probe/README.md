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

## Record a synchronized SPU2 trace

Run `record.py profile.json new-output-directory` against a running game with PINE enabled. Load a quiet, repeatable baseline first. The recorder validates the disc serial and the running ELF CRC, waits for the configured pre-roll, then prompts for the controller action. An automated driver can import `capture()` and pass a nonblocking action callback instead. The same process can run another case against the same VM after restoring a baseline and re-arming.

```json
{
  "schema": 1,
  "source": "spu2.mix",
  "serial": "YOUR-DISC-SERIAL",
  "elf_crc": "00000000",
  "action": "Confirm the highlighted menu item once.",
  "pre_seconds": 0.5,
  "post_seconds": 3,
  "trigger_timeout_seconds": 15,
  "key_on": {"id": 17}
}
```

Replace the identity and voice values with those of the test case. Optional `disc_crc` verifies the separate disc CRC. Optional `baseline` records the operator's savestate or scene description. A `key_on` selector can match global voice `id`, source RAM word address `ssa`, both, or any key-on when empty. To take a fixed-length trace from arm without waiting for a key-on, omit the selector and use `pre_seconds + post_seconds` as the total duration.

The output directory contains one `frames.bin` and a `manifest.json`. The manifest records the checksum, SPU2 tick origin and sample rate, probe epoch, initial snapshot, cue events, and zero-based frame indices. `ready_frame` is the client's pre-roll boundary, and `trigger.frame` is the exact matched key-on. Input latch timing requires its own emulator event. Keep the requested end frame when slicing a recording that includes a short polling suffix.

A parallel trace is observational and requires all voices and both reverb returns. Each frame contains six signed little-endian 32-bit stereo pairs, ordered as follows.

| Pair | Stage |
| --- | --- |
| 0 | Final pre-DC output, saturated to signed 16-bit at the normal output boundary and stored in a 32-bit field |
| 1 | Core 0 feed committed to SPU2 RAM after its master volume or output mute, before core 1 external gain |
| 2 | Core 0 gated dry sum before master gain and saturation |
| 3 | Core 0 effect return after FX gain and before master gain |
| 4 | Core 1 gated dry sum, including any routed core 0 contribution, before master gain and saturation |
| 5 | Core 1 effect return after FX gain and before master gain |

Use a controlled replay if you need the final mix with both reverb returns disabled. The observed core 1 dry bus can include core 0's return and retains the live core 0 routing.

| Opcode | Request arguments | Result |
| --- | --- | --- |
| `0x89` | `u32 expected_active_elf_crc`, optional `u8 expected_input_mask` (default 3) | `u32 schema` (1), `u32 epoch, u32 sample_rate`. Starts the trace and clears previous capture buffers. Rejected when the ELF CRC differs, a tap is running, or voice, FX, or input routing differs from the requested configuration |
| `0x8a` | `u32 epoch, u32 max_frames`, 0–2048 | `u32 epoch, u32 first_tick, u32 frame_count, u32 fault_count`, followed by six stereo pairs per frame. Zero stops this epoch while preserving the buffered prefix |

`0x8b` with no arguments returns the current input mask as a single `u8`. With one `u8` argument in 0–3, it sets the mask and returns an empty payload. Bit 0 enables core 0 input and bit 1 enables core 1 input, including the CDDA override. The gate suppresses samples after their read, preserving input DMA and IRQ progression. The CDDA override outputs silence when gated and remains in override mode.

Use `probe.py capture ... --input 0` or set `"input_mask": 0` in an SPU2 profile for a controlled stream-suppressed run. The clients record the applied mask and restore its prior value. Core dry and wet sums both use the gated input, so the capture measures a different mix of sources. Previous reverb history can still be present. Record a pre-roll and verify the baseline before triggering a cue. Ordinary captures can use earlier protocol versions. An explicit mask requires readback and restore support.

A reset or savestate load invalidates the epoch, and a stale epoch is rejected. Overflow or a tick discontinuity stops the trace and exposes a nonzero fault count. The recorder rejects a gap, reset, missing trigger or lost voice event and removes the incomplete output. The older single-tap commands remain available.

The recording loop works with a native-source adapter that supplies a clock, fixed-width blocks, events and a trigger matcher. SPU2 is the first adapter. A GS or EE adapter would need its own emulator observation API and event reader.
