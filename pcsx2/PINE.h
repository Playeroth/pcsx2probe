// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

/* A reference client implementation for interfacing with PINE is available
 * here: https://code.govanify.com/govanify/pine/ */

#pragma once

#include "common/Pcsx2Types.h"

#include <span>
#include <vector>

// PINE uses a concept of "slot" to be able to communicate with multiple
// emulators at the same time, each slot should be unique to each emulator to
// allow PnP and configurable by the end user so that several runs don't
// conflict with each others
#define PINE_DEFAULT_SLOT 28011

namespace PINEServer
{
	enum class ProbeOpcode : u8
	{
		ReadIOP32 = 0x80,
		WriteIOP32 = 0x81,
		SPU2Snapshot = 0x82,
		SetVoiceMask = 0x83,
		SetPCMTap = 0x84,
		ReadPCM = 0x85,
		SetReverbReturns = 0x86,
		ReadSPU2RAM = 0x87,
		ReadVoiceEvents = 0x88,
		StartMixTrace = 0x89,
		ReadMixTrace = 0x8a,
		SetInputMask = 0x8b,
		SetPadOverride = 0x8c,
		ReadPadEvents = 0x8d,
		SetProbeOverlay = 0x8e,
		PollProbeOverlay = 0x8f,
		WriteEECode32 = 0x90,
		SetPadSchedule = 0x91,
		ReadPadScheduleStatus = 0x92,
		SetGSPrimTap = 0x93,
		ReadGSPrimFrame = 0x94,
		CaptureGSFrame = 0x95,
		SetProbeOverlayControls = 0x96,
		PollProbeOverlayControls = 0x97,
		SetPaused = 0x98,
		GetProbeCapabilities = 0x99,
		ReadEmulationClock = 0x9a,
		SetMemoryWatch = 0x9b,
		ReadWatchEvents = 0x9c,
		ResetMemoryWatches = 0x9d,
		ReadVoiceEventsEx = 0x9e,
		ReadMixTraceEx = 0x9f,
		SetExecTap = 0xa0,
		ReadExecTrace = 0xa1,
		ResetExecTaps = 0xa2,
		SetHwWatchpoint = 0xa3,
		ReadHwWatchEvents = 0xa4,
		ResetHwWatchpoints = 0xa5,
		SetGSPrimRing = 0xa6,
		ReadGSPrimRingFrame = 0xa7,
		SaveRamSnapshot = 0xa8,
		LoadRamSnapshot = 0xa9,
		ClearRamSnapshots = 0xaa,
		ReadSPU2ProbeStatus = 0xab,
	};

	enum ProbeFeatureFlag : u64
	{
		CAP_SPU2_TAP = 1ULL << 0,
		CAP_GS_TAP = 1ULL << 1,
		CAP_PAD_SCHEDULE = 1ULL << 2,
		CAP_OVERLAY_CONTROLS = 1ULL << 3,
		CAP_SET_PAUSED = 1ULL << 4,
		CAP_COMMON_CLOCK = 1ULL << 5,
		CAP_MEMORY_WATCH = 1ULL << 6,
		CAP_VOICE_EVENTS_CURSOR = 1ULL << 7,
		CAP_MIX_TRACE_EPOCH = 1ULL << 8,
		CAP_EXEC_TAP = 1ULL << 9,
		CAP_HW_WATCHPOINT = 1ULL << 10,
		CAP_GS_PRIM_RING = 1ULL << 11,
		CAP_RAM_SNAPSHOT = 1ULL << 12,
		CAP_SPU2_PROBE_STATUS = 1ULL << 13,
	};

	struct RingRamRange
	{
		u32 ee_addr = 0;
		u16 size = 0;
	};

	u64 BumpSessionEpoch();
	u64 GetSessionEpoch();
	void PollProbeWatches(u8 sample_point);
	void NotifyProbeWatchDiscontinuity();
	void NotifyVMShutdown();
	void ResetProbeWatches(bool disarm_all);
	bool ConfigureRingRam(std::span<const RingRamRange> ranges, bool sample_now);
	void ClearRingRamConfig();
	void SnapshotLatestRingRam(u64& out_ee_cycle, std::vector<u8>& out_ram_blob);

	bool ValidateFrameLength(u32 frame_length);
	bool IsProbeOpcode(u8 opcode);
	bool IsReadOnlyProbeOpcode(ProbeOpcode op);
	void ComputeWriteEECodeClearRange(u32 address, u32& out_start, u32& out_dwords);
	void ComputeWriteIOPCodeClearRange(u32 offset, u32& out_start, u32& out_dwords);
	void BuildProbeCapabilitiesPayload(std::vector<u8>& reply);
	void BuildSPU2ProbeStatusPayload(std::vector<u8>& reply);

	bool IsInitialized();
	int GetSlot();

	bool Initialize(int slot = PINE_DEFAULT_SLOT);
	void Deinitialize();
} // namespace PINEServer
