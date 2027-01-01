// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "common/Pcsx2Types.h"

#include <atomic>
#include <memory>
#include <vector>

class GSState;
struct GSPrivRegSet;

namespace GSProbeTap
{
	struct Vertex
	{
		float x;
		float y;
		u32 z;
		float u;
		float v;
		u8 r;
		u8 g;
		u8 b;
		u8 a;
	};

	constexpr u8 FLAG_DISPLAY_FB_ONLY = 0x01;
	constexpr u8 FLAG_NO_FOG_ONLY = 0x02;
	constexpr u8 FLAG_Z_ALWAYS_ONLY = 0x04;
	constexpr u8 FLAG_KEEP_TAIL = 0x08;

	struct PrimRecord
	{
		u32 draw_order;
		u8 prim_type;
		u8 prim_flags;
		u64 tex0;
		u64 clamp;
		u64 alpha;
		u64 test;
		u64 frame;
		u64 zbuf;
		u64 scissor;
		u64 tex1;
		u32 xyoffset_x;
		u32 xyoffset_y;
		std::vector<Vertex> vertices;
	};

	struct FrameSnapshot
	{
		u32 frame_seq = 0;
		u32 gs_vsync_count = 0;
		u16 disp_w = 0;
		u16 disp_h = 0;
		u32 fb_bp = 0;
		u32 total_prims = 0;
		u32 dropped_prims = 0;
		u32 head_evicted_prims = 0;
		u8 flags = 0;
		u64 ee_cycle = 0;
		std::vector<u8> ram_blob;
		std::vector<PrimRecord> prims;
	};

	struct RingPopResult
	{
		bool has_frame = false;
		std::shared_ptr<const FrameSnapshot> frame;
		u32 buffered_remaining = 0;
		u32 ring_dropped_frames = 0;
	};

	using RamSampleCallback = void (*)(u64& out_ee_cycle, std::vector<u8>& out_ram_blob);

	extern std::atomic<bool> s_enabled;
	extern std::atomic<bool> s_ring_enabled;

	__forceinline bool IsEnabled()
	{
		return s_enabled.load(std::memory_order_acquire);
	}

	__forceinline bool IsRingEnabled()
	{
		return s_ring_enabled.load(std::memory_order_acquire);
	}

	u32 SetConfig(bool enable, u8 prim_mask, u8 flags, u16 max_prims);
	u32 SetRingConfig(bool enable, u16 capacity, bool skip_empty, RamSampleCallback ram_cb = nullptr);
	void OnStateDiscontinuity();
	void RecordFlush(const GSState& state, const void* vertices, const u16* indices, u32 index_count);
	void OnVSync(const GSPrivRegSet* regs, u32 gs_vsync_count, bool idle_frame);
	u32 GetLatestNonEmptyFrameSeq();
	std::shared_ptr<const FrameSnapshot> ReadLatestFrame();
	RingPopResult PopRingFrame();
} // namespace GSProbeTap
