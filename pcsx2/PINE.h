// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

/* A reference client implementation for interfacing with PINE is available
 * here: https://code.govanify.com/govanify/pine/ */

#pragma once

#include "common/Pcsx2Types.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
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
		GetLastProbeError = 0xac,
		SetSpeedMode = 0xad,
		SaveStateSync = 0xae,
		LoadStateSync = 0xaf,
		ReadMemoryBulk = 0xb0,
		WriteMemoryBulk = 0xb1,
	};

	static_assert(
		(static_cast<u8>(ProbeOpcode::WriteMemoryBulk) - static_cast<u8>(ProbeOpcode::ReadIOP32) + 1u) <= 64u,
		"ProbeOpcode range must fit in u64 opcode_mask");

	enum class ProbeErrorCode : u16
	{
		None = 0,
		InvalidArg = 1,
		VmNotRunning = 2,
		Busy = 3,
		Timeout = 4,
		TooLarge = 5,
		IoError = 6,
		CorruptOrInvalidState = 7,
		UnsupportedInMode = 8,
		InternalError = 9,
	};

	inline constexpr u32 kMaxIpcSize = 650000u;
	inline constexpr u32 kMaxIpcReturnSize = 2000000u;
	inline constexpr u32 kMaxBulkWriteBytes = kMaxIpcSize - 17u; // 4B len + 1B op + 12B hdr + payload
	inline constexpr u32 kMaxBulkReadBytes = kMaxIpcReturnSize - 64u;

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
		CAP_LAST_ERROR = 1ULL << 14,
		CAP_SPEED_CONTROL = 1ULL << 15,
		CAP_SYNC_SAVESTATE = 1ULL << 16,
		CAP_BULK_MEMORY = 1ULL << 17,
	};

	struct RingRamRange
	{
		u32 ee_addr = 0;
		u16 size = 0;
	};

	struct SaveLoadSyncParams
	{
		u8 target_kind = 0;
		bool backup = false;
		s32 slot = -1;
		std::string path;
	};

	struct DisconnectCleanupRequest
	{
		std::mutex mutex;
		std::condition_variable cv;
		bool done = false;
		bool cancelled = false;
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

	void SetLastProbeError(ProbeErrorCode code, u8 failed_opcode, std::string_view message, u64 session_epoch);
	void ClearLastProbeError();
	void BuildLastProbeErrorPayload(std::vector<u8>& reply, bool clear_after);

	bool ValidateSpeedModeRequest(u8 mode, u8 flags, float scalar, bool hardcore_active,
		float current_nominal, float current_turbo, float current_slomo, ProbeErrorCode& out_err);
	void SaveSpeedOverrideIfInactive();
	void RestoreSpeedOverrideIfActive();
	bool ValidateSaveLoadSyncRequest(std::span<const u8> args, bool is_load,
		SaveLoadSyncParams& out_params, ProbeErrorCode& out_err);
	void CancelPendingDisconnectCleanup();
	bool RunCancellableDisconnectCleanup(
		const std::function<void(std::shared_ptr<DisconnectCleanupRequest>)>& schedule,
		std::chrono::milliseconds timeout,
		const std::atomic_bool* stop_flag = nullptr);

	bool ValidateFrameLength(u32 frame_length);
	bool IsProbeOpcode(u8 opcode);
	bool IsReadOnlyProbeOpcode(ProbeOpcode op);
	bool IsReadOnlyProbeCommand(std::span<const u8> command);
	bool ValidateBulkMemoryRequest(u8 domain, u32 address, u32 size, bool is_write, u8 flags, u32& out_offset, ProbeErrorCode& out_err);
	void ComputeWriteMemoryClearRange(u32 offset, u32 size, u32& out_start, u32& out_dwords);
	bool ValidateRingRamRanges(std::span<const RingRamRange> ranges, std::vector<u32>& out_offsets);
	void ComputeWriteEECodeClearRange(u32 address, u32& out_start, u32& out_dwords);
	void ComputeWriteIOPCodeClearRange(u32 offset, u32& out_start, u32& out_dwords);
	void BuildProbeCapabilitiesPayload(std::vector<u8>& reply);
	void BuildSPU2ProbeStatusPayload(std::vector<u8>& reply);

	bool IsInitialized();
	int GetSlot();

	bool Initialize(int slot = PINE_DEFAULT_SLOT);
	void Deinitialize();
} // namespace PINEServer
