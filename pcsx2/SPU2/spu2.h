// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "SaveState.h"
#include "IopCounters.h"

#include <array>
#include <memory>
#include <span>

struct Pcsx2Config;

class AudioStream;

namespace SPU2
{
/// PS2/Native Sample Rate.
static constexpr u32 SAMPLE_RATE = 48000;

/// PSX Mode Sample Rate.
static constexpr u32 PSX_SAMPLE_RATE = 44100;

/// Open/close, call at VM startup/shutdown.
bool Open();
void Close();

/// Reset, rebooting VM or going into PSX mode.
void Reset(bool psxmode);

/// Identifies any configuration changes and applies them.
void CheckForConfigChanges(const Pcsx2Config& old_config);

/// Returns the current output volume, irrespective of the configuration.
u32 GetOutputVolume();

/// Directly updates the output volume without going through the configuration.
void SetOutputVolume(u32 volume);

/// Sets up muting and unmuting and reports success or failure.
bool SetOutputMuted(const bool muted);

/// Returns true if the output is muted (distinct from 0%).
bool IsOutputMuted();

/// Updates the current volume based on running state.
void UpdateOutputVolume();

/// Saves the current volume based on running state.
void SaveOutputVolume();

/// Pauses/resumes the output stream.
void SetOutputPaused(bool paused);

/// Clears output buffers in no-sync mode, prevents long delays after fast forwarding.
void OnTargetSpeedChanged();

/// Returns true if we're currently running in PSX mode.
bool IsRunningPSXMode();

/// Returns the current sample rate the SPU2 is operating at.
u32 GetConsoleSampleRate();

/// Tells SPU2 to forward audio packets to GSCapture.
void SetAudioCaptureActive(bool active);
bool IsAudioCaptureActive();
// Probe controls and buffers are owned by the emulation thread.
inline constexpr u64 PROBE_ALL_VOICES = (1ULL << 48) - 1;
enum class ProbeTap : u8
{
	Off,
	Final,
	Core0Wet,
	Core1Wet,
	MixTrace,
};

enum class ProbeStopReason : u8
{
	None = 0,
	Manual = 1,
	Overflow = 2,
	TickDiscontinuity = 3,
	Reset = 4,
};

inline constexpr u8 PROBE_STATUS_FLAG_COUNTING_LOSS = 1u << 0;
inline constexpr u8 PROBE_STATUS_FLAG_MIX_TRACE = 1u << 1;
inline constexpr u8 PROBE_STATUS_FLAG_UNOBSERVED_TICK_GAP = 1u << 2;

struct ProbeMixerSettings
{
	u64 voice_mask = PROBE_ALL_VOICES;
	u8 reverb_returns = 3;
	u8 input_mask = 3;
	ProbeTap tap = ProbeTap::Off;
};

struct ProbePCMRead
{
	u32 first_tick;
	u32 frames;
	u32 dropped;
};

struct ProbeStatus
{
	ProbeTap active_tap = ProbeTap::Off;
	ProbeTap last_tap = ProbeTap::Off;
	ProbeStopReason stop_reason = ProbeStopReason::None;
	u8 flags = 0;
	u32 spu2_epoch = 0;
	u32 reset_count = 0;
	u32 fault_count = 0;
	u32 buffered_frames = 0;
	u32 capacity_frames = 0;
	u32 first_tick = 0;
	u32 next_tick = 0;
	u32 fault_tick = 0;
	u32 current_tick = 0;
	u32 voice_event_count = 0;
	u32 lost_voice_events = 0;
	u64 observed_lost_frames = 0;
};

// Stereo pairs, in wire order. Internal buses retain their full signed precision.
using ProbeMixFrame = std::array<s32, 12>;

struct ProbeVoiceEvent
{
	u32 tick;
	u32 ssa;
	s32 gain_left;
	s32 gain_right;
	u16 pitch;
	u16 adsr1;
	u16 adsr2;
	u8 id;
	u8 key_on;
};

ProbeMixerSettings GetProbeMixerSettings();
void SetProbeVoiceMask(u64 mask);
void SetProbeReverbReturns(u8 mask);
void SetProbeInputMask(u8 mask);
void SetProbeTap(ProbeTap tap);
ProbePCMRead ReadProbePCM(s16* dst, u32 frames);
void PushProbePCM(s16 left, s16 right);
u32 StartProbeMixTrace();
bool ReadProbeMixTrace(u32 epoch, std::span<ProbeMixFrame> dst, ProbePCMRead& result);
void PushProbeMixTrace(const ProbeMixFrame& frame);
void ResetProbe();
void RecordProbeKeyEvent(u32 core, u32 voice, bool key_on);
std::span<const ProbeVoiceEvent> GetProbeVoiceEvents();
u32 GetProbeLostVoiceEvents();
u32 GetProbeEpoch();
u32 GetProbeResetCount();
ProbeStatus GetProbeStatus();
bool IsProbeCountingLoss();
void NoteProbeFaultedMixTick();

} // namespace SPU2

void SPU2write(u32 mem, u16 value);
u16 SPU2read(u32 mem);

void SPU2async();
s32 SPU2freeze(FreezeAction mode, freezeData* data);

void SPU2readDMA4Mem(u16* pMem, u32 size);
void SPU2writeDMA4Mem(u16* pMem, u32 size);
void SPU2interruptDMA4();
void SPU2interruptDMA7();
void SPU2readDMA7Mem(u16* pMem, u32 size);
void SPU2writeDMA7Mem(u16* pMem, u32 size);

extern u64 lClocks;

extern void CounterUpdate(u32 DMAICounter);
extern void TimeUpdate(u64 cClocks);
extern void SPU2_FastWrite(u32 rmem, u16 value);

