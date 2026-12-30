// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "common/Pcsx2Types.h"

#include <atomic>
#include <vector>

namespace ProbeEETrace
{
	static constexpr u8 kMaxExecTaps = 32;
	static constexpr u8 kMaxHwWatchpoints = 16;
	static constexpr u32 kExecRingCapacity = 4096;
	static constexpr u32 kHwWatchRingCapacity = 4096;
	static constexpr u16 kMaxReadEvents = 512;

	// Execution tap flags (SetExecTap request)
	static constexpr u16 kExecFlagFreezeOnFull = 1u << 0;

	// Hardware watchpoint condition mask (SetHwWatchpoint request)
	static constexpr u8 kHwCondRead = 1u << 0;
	static constexpr u8 kHwCondWrite = 1u << 1;
	static constexpr u8 kHwCondWriteOnChange = 1u << 2;

	// Hardware watchpoint flags (SetHwWatchpoint request)
	static constexpr u8 kHwFlagFreezeOnFull = 1u << 0;

	// Read flags (ReadExecTrace / ReadHwWatchEvents)
	static constexpr u8 kReadFlagPeek = 1u << 0;
	static constexpr u8 kReadFlagUnfreeze = 1u << 1;

	// HwWatchEvent.access_flags bits
	static constexpr u8 kAccessFlagIsWrite = 1u << 0;
	static constexpr u8 kAccessFlagValueChanged = 1u << 1;
	static constexpr u8 kAccessFlagIsFpuStore = 1u << 2;
	static constexpr u8 kAccessFlagIsCop2Store = 1u << 3;
	static constexpr u8 kAccessFlagValueTruncated = 1u << 4;
	static constexpr u8 kAccessFlagPartialStore = 1u << 5;
	static constexpr u8 kAccessFlagMemoryUnreadable = 1u << 6;

	// Wire size: 76 bytes (serialized field-by-field via AppendProbeValue<T>).
	// Note on dynarec delay-slot semantics: hooks execute before the branch
	// instruction (!delayslot), so a tap/watch on a branch-likely delay slot may
	// fire even when the delay slot is nullified, and a tap on a jal delay slot
	// observes pre-jal $ra.
	struct ExecTapEvent
	{
		u64 session_epoch = 0;
		u64 ee_cycles = 0;
		u32 vsync_frame = 0;
		u32 pad_poll_seq = 0;
		u8 tap_id = 0;
		u8 event_flags = 0;
		u16 reserved = 0;
		u32 pc = 0;
		u32 ra = 0;
		u32 sp = 0;
		u32 v0 = 0;
		u32 v1 = 0;
		u32 a0 = 0;
		u32 a1 = 0;
		u32 a2 = 0;
		u32 a3 = 0;
		u32 s0 = 0;
		u32 s1 = 0;
		u32 f12_bits = 0;
	};

	// Wire size: 48 bytes (serialized field-by-field via AppendProbeValue<T>).
	struct HwWatchEvent
	{
		u64 session_epoch = 0;
		u64 ee_cycles = 0;
		u32 vsync_frame = 0;
		u32 pad_poll_seq = 0;
		u8 watch_id = 0;
		u8 access_size = 0;
		u8 access_flags = 0;
		u8 reserved = 0;
		u32 pc = 0;
		u32 ra = 0;
		u32 access_addr = 0;
		u32 old_val = 0;
		u32 new_val = 0;
	};

	struct RingReadHeader
	{
		u64 session_epoch = 0;
		u32 returned = 0;
		u32 remaining = 0;
		u32 total_hits = 0;
		u32 overwritten = 0;
		u32 dropped = 0;
		u32 discontinuities = 0;
		u8 active_count = 0;
		u8 ring_state = 0;
		u16 reserved = 0;
	};

	// Fast lock-free checks for EE dynarec hot paths (zero overhead when inactive).
	extern std::atomic_bool g_has_active_exec_taps;
	extern std::atomic_bool g_has_active_hw_watches;

	inline bool HasActiveExecTaps()
	{
		return g_has_active_exec_taps.load(std::memory_order_acquire);
	}

	inline bool HasActiveHwWatchpoints()
	{
		return g_has_active_hw_watches.load(std::memory_order_acquire);
	}

	// Returns bitmask: 0 = none, 1 = pc, 2 = delay slot (pc+4), 3 = both.
	int IsExecTapNeeded(u32 pc);
	// Returns 0 = none, 1 = memory op at pc, 2 = memory op in delay slot (pc+4).
	int IsHwWatchNeeded(u32 pc);
	// Reads precomputed bounding box and condition union for JIT emission.
	bool GetHwWatchBounds(u32& min_start, u32& max_end, u8& cond_union);

	// Called from EE dynarec JIT (CPU thread).
	void OnExecTapHit(u32 target_pc);
	// Parameter order keeps access_addr in arg1reg (ecx) to avoid clobbering.
	// packed_size_write = (size & 0xFF) | ((is_write & 1) << 8).
	void OnHwWatchCandidate(u32 access_addr, u32 inst_pc, u32 packed_size_write, u32 raw_op);

	// PINE management APIs (called on CPU thread via Host::RunOnCPUThread).
	bool SetExecTap(u8 slot_id, u8 action, u16 flags, u32 pc_addr, u32 max_hits,
		u8& out_active_count, u32& out_ring_capacity);
	bool ReadExecTrace(u16 max_events, u8 flags, RingReadHeader& out_hdr, std::vector<ExecTapEvent>& out_events);
	void ResetExecTaps(bool disarm_all, u8& out_active_count, u8& out_ring_state);

	bool SetHwWatchpoint(u8 slot_id, u8 action, u8 cond_mask, u8 flags, u32 start_addr, u32 end_addr, u32 max_hits,
		u8& out_active_count, u32& out_ring_capacity);
	bool ReadHwWatchEvents(u16 max_events, u8 flags, RingReadHeader& out_hdr, std::vector<HwWatchEvent>& out_events);
	void ResetHwWatchpoints(bool disarm_all, u8& out_active_count, u8& out_ring_state);

	void NotifyDiscontinuity();
} // namespace ProbeEETrace
