// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "GS/GSProbeTap.h"
#include "GS/GSState.h"
#include "GS/Renderers/Common/GSVertex.h"

#include <algorithm>
#include <deque>
#include <mutex>

namespace GSProbeTap
{
	std::atomic<bool> s_enabled{false};
	std::atomic<bool> s_ring_enabled{false};

	namespace
	{
		constexpr u16 DEFAULT_MAX_PRIMS = 1024;
		constexpr u16 HARD_MAX_PRIMS = 4096;

		std::mutex s_mutex;
		// Low 32 bits: packed (prim_mask | flags<<8 | max_prims<<16); high 32 bits: monotonic config_gen.
		std::atomic<u64> s_config_state{0x0400007Fu}; // gen=0, prim_mask=0x7F, flags=0, max_prims=1024
		u32 s_frame_seq = 0;
		u32 s_mtgs_gen = 0;
		size_t s_ring_head = 0;

		constexpr u32 PackConfig(u8 prim_mask, u8 flags, u16 max_prims)
		{
			return static_cast<u32>(prim_mask) | (static_cast<u32>(flags) << 8) | (static_cast<u32>(max_prims) << 16);
		}

		constexpr u64 PackConfigState(u32 gen, u32 packed_cfg)
		{
			return (static_cast<u64>(gen) << 32) | static_cast<u64>(packed_cfg);
		}

		FrameSnapshot s_building;
		std::shared_ptr<const FrameSnapshot> s_committed;

		std::atomic<u32> s_latest_non_empty_frame_seq{0};
		u16 s_ring_capacity = 0;
		bool s_ring_skip_empty = false;
		u32 s_ring_dropped_frames = 0;
		RamSampleCallback s_ring_ram_cb = nullptr;
		std::deque<std::shared_ptr<const FrameSnapshot>> s_ring_frames;

		Vertex ConvertVertex(const GSVertex& v, const GSState& state, bool is_sprite_first, const GSVertex* sprite_second)
		{
			const auto& ctx = *state.m_context;
			const float x = (static_cast<int>(v.XYZ.X) - static_cast<int>(ctx.XYOFFSET.OFX)) / 16.0f;
			const float y = (static_cast<int>(v.XYZ.Y) - static_cast<int>(ctx.XYOFFSET.OFY)) / 16.0f;
			float u_px = 0.0f;
			float v_px = 0.0f;
			if (state.PRIM->TME)
			{
				if (state.PRIM->FST)
				{
					u_px = static_cast<float>(v.U) / 16.0f;
					v_px = static_cast<float>(v.V) / 16.0f;
				}
				else
				{
					const float q = (is_sprite_first && sprite_second != nullptr) ? sprite_second->RGBAQ.Q : v.RGBAQ.Q;
					const float tw = static_cast<float>(1u << std::min<u32>(ctx.TEX0.TW, 10u));
					const float th = static_cast<float>(1u << std::min<u32>(ctx.TEX0.TH, 10u));
					if (q != 0.0f)
					{
						u_px = (v.ST.S / q) * tw;
						v_px = (v.ST.T / q) * th;
					}
				}
			}
			return Vertex{
				x,
				y,
				v.XYZ.Z,
				u_px,
				v_px,
				v.RGBAQ.R,
				v.RGBAQ.G,
				v.RGBAQ.B,
				v.RGBAQ.A,
			};
		}

		bool MatchesDisplayFB(const GSPrivRegSet* regs, u32 fbp)
		{
			if (!regs)
				return true;
			const bool match0 = regs->PMODE.EN1 && regs->DISP[0].DISPFB.FBP == fbp;
			const bool match1 = regs->PMODE.EN2 && regs->DISP[1].DISPFB.FBP == fbp;
			return match0 || match1;
		}

		void ExtractDisplayInfo(const GSPrivRegSet* regs, u16& out_w, u16& out_h, u32& out_fbp)
		{
			out_w = 0;
			out_h = 0;
			out_fbp = 0;
			if (!regs)
				return;
			const int idx = regs->PMODE.EN2 && !regs->PMODE.EN1 ? 1 : 0;
			const auto& disp = regs->DISP[idx];
			out_fbp = disp.DISPFB.FBP;
			const u32 magh = disp.DISPLAY.MAGH + 1;
			const u32 magv = disp.DISPLAY.MAGV + 1;
			out_w = static_cast<u16>((disp.DISPLAY.DW + 1) / magh);
			out_h = static_cast<u16>((disp.DISPLAY.DH + 1) / magv);
		}
	} // namespace

	u32 SetConfig(bool enable, u8 prim_mask, u8 flags, u16 max_prims)
	{
		std::lock_guard lock(s_mutex);
		const u64 prev_state = s_config_state.load(std::memory_order_relaxed);
		const u32 next_gen = static_cast<u32>(prev_state >> 32) + 1u;
		if (!enable)
		{
			s_enabled.store(false, std::memory_order_release);
			s_ring_enabled.store(false, std::memory_order_release);
			s_ring_capacity = 0;
			s_ring_skip_empty = false;
			s_ring_ram_cb = nullptr;
			s_ring_dropped_frames = 0;
			s_ring_frames.clear();
			s_config_state.store(PackConfigState(next_gen, static_cast<u32>(prev_state)), std::memory_order_release);
			s_committed.reset();
			return s_frame_seq;
		}
		const u8 eff_mask = prim_mask ? prim_mask : 0x7F;
		const u16 eff_max = std::clamp<u16>(max_prims ? max_prims : DEFAULT_MAX_PRIMS, 1, HARD_MAX_PRIMS);
		s_config_state.store(PackConfigState(next_gen, PackConfig(eff_mask, flags, eff_max)), std::memory_order_release);
		s_committed.reset();
		s_enabled.store(true, std::memory_order_release);
		return s_frame_seq;
	}

	u32 SetRingConfig(bool enable, u16 capacity, bool skip_empty, RamSampleCallback ram_cb)
	{
		std::lock_guard lock(s_mutex);
		s_ring_frames.clear();
		s_ring_dropped_frames = 0;
		if (!enable)
		{
			s_ring_enabled.store(false, std::memory_order_release);
			s_ring_capacity = 0;
			s_ring_skip_empty = false;
			s_ring_ram_cb = nullptr;
			return s_frame_seq;
		}
		const u16 eff_cap = std::clamp<u16>(capacity ? capacity : 60, 1, 240);
		s_ring_enabled.store(true, std::memory_order_release);
		s_ring_capacity = eff_cap;
		s_ring_skip_empty = skip_empty;
		s_ring_ram_cb = ram_cb;
		// Ensure primary tap is enabled so RecordFlush captures primitives.
		if (!s_enabled.load(std::memory_order_relaxed))
		{
			const u64 prev_state = s_config_state.load(std::memory_order_relaxed);
			const u32 next_gen = static_cast<u32>(prev_state >> 32) + 1u;
			s_config_state.store(PackConfigState(next_gen, PackConfig(0x7F, 0, DEFAULT_MAX_PRIMS)), std::memory_order_release);
			s_enabled.store(true, std::memory_order_release);
		}
		return s_frame_seq;
	}

	void OnStateDiscontinuity()
	{
		std::lock_guard lock(s_mutex);
		const u64 prev_state = s_config_state.load(std::memory_order_relaxed);
		const u32 next_gen = static_cast<u32>(prev_state >> 32) + 1u;
		s_config_state.store(PackConfigState(next_gen, static_cast<u32>(prev_state)), std::memory_order_release);
		s_committed.reset();
		s_ring_frames.clear();
		s_ring_dropped_frames = 0;
	}

	void RecordFlush(const GSState& state, const void* vertices_ptr, const u16* indices, u32 index_count)
	{
		if (!IsEnabled() || !vertices_ptr || !indices || index_count == 0)
			return;

		const u64 cfg_state = s_config_state.load(std::memory_order_acquire);
		const u32 gen = static_cast<u32>(cfg_state >> 32);
		const u32 packed_cfg = static_cast<u32>(cfg_state);
		if (gen != s_mtgs_gen)
		{
			s_building = FrameSnapshot{};
			s_ring_head = 0;
			s_mtgs_gen = gen;
		}

		const u8 prim_mask = static_cast<u8>(packed_cfg & 0xFFu);
		const u8 cfg_flags = static_cast<u8>((packed_cfg >> 8) & 0xFFu);
		const u16 max_prims = static_cast<u16>((packed_cfg >> 16) & 0xFFFFu);

		const u8 prim_type = static_cast<u8>(state.PRIM->PRIM);
		if (prim_type > 6 || ((prim_mask & (1u << prim_type)) == 0))
			return;

		const auto& ctx = *state.m_context;
		if ((cfg_flags & FLAG_DISPLAY_FB_ONLY) && !MatchesDisplayFB(state.m_regs, ctx.FRAME.FBP))
			return;
		if ((cfg_flags & FLAG_NO_FOG_ONLY) && state.PRIM->FGE)
			return;
		if ((cfg_flags & FLAG_Z_ALWAYS_ONLY) && ctx.TEST.ZTE && ctx.TEST.ZTST != ZTST_ALWAYS)
			return;

		const GSVertex* vertices = static_cast<const GSVertex*>(vertices_ptr);
		const u8 prim_flags =
			static_cast<u8>((state.PRIM->TME ? 1 : 0) |
							((state.PRIM->FGE ? 1 : 0) << 1) |
							((state.PRIM->ABE ? 1 : 0) << 2) |
							((state.PRIM->FST ? 1 : 0) << 3) |
							((state.PRIM->CTXT ? 1 : 0) << 4) |
							((state.PRIM->IIP ? 1 : 0) << 5));

		const u64 tex0 = ctx.TEX0.U64;
		const u64 clamp = ctx.CLAMP.U64;
		const u64 alpha = ctx.ALPHA.U64;
		const u64 test = ctx.TEST.U64;
		const u64 frame = ctx.FRAME.U64;
		const u64 zbuf = ctx.ZBUF.U64;
		const u64 scissor = ctx.SCISSOR.U64;
		const u64 tex1 = ctx.TEX1.U64;
		const u32 xyof_x = ctx.XYOFFSET.OFX;
		const u32 xyof_y = ctx.XYOFFSET.OFY;

		auto make_record = [&](u32 draw_order) {
			PrimRecord rec;
			rec.draw_order = draw_order;
			rec.prim_type = prim_type;
			rec.prim_flags = prim_flags;
			rec.tex0 = tex0;
			rec.clamp = clamp;
			rec.alpha = alpha;
			rec.test = test;
			rec.frame = frame;
			rec.zbuf = zbuf;
			rec.scissor = scissor;
			rec.tex1 = tex1;
			rec.xyoffset_x = xyof_x;
			rec.xyoffset_y = xyof_y;
			return rec;
		};

		// Split batched independent primitives (points/lines/sprites/triangles) into
		// individual PrimRecords, while keeping strips/fans together as single records.
		u32 step = index_count;
		if (prim_type == GS_POINTLIST)
			step = 1;
		else if (prim_type == GS_LINELIST || prim_type == GS_SPRITE)
			step = 2;
		else if (prim_type == GS_TRIANGLELIST)
			step = 3;

		const bool keep_tail = (cfg_flags & FLAG_KEEP_TAIL) != 0;
		for (u32 base = 0; base + step <= index_count; base += step)
		{
			s_building.total_prims++;
			const bool at_cap = (s_building.prims.size() >= max_prims);
			if (at_cap && !keep_tail)
			{
				s_building.dropped_prims++;
				continue;
			}
			PrimRecord rec = make_record(s_building.total_prims - 1);
			rec.vertices.reserve(step);
			const bool is_sprite = (prim_type == GS_SPRITE);
			for (u32 k = 0; k < step; ++k)
			{
				const GSVertex& v = vertices[indices[base + k]];
				const GSVertex* second = (is_sprite && k == 0 && base + 1 < index_count) ? &vertices[indices[base + 1]] : nullptr;
				rec.vertices.push_back(ConvertVertex(v, state, is_sprite && k == 0, second));
			}
			if (at_cap)
			{
				s_building.prims[s_ring_head] = std::move(rec);
				s_ring_head = (s_ring_head + 1) % max_prims;
				s_building.head_evicted_prims++;
			}
			else
			{
				s_building.prims.push_back(std::move(rec));
			}
		}
	}

	void OnVSync(const GSPrivRegSet* regs, u32 gs_vsync_count, bool idle_frame)
	{
		if (!IsEnabled())
			return;

		std::lock_guard lock(s_mutex);
		if (!IsEnabled())
			return;

		auto reset_building = []() {
			s_building.frame_seq = 0;
			s_building.gs_vsync_count = 0;
			s_building.disp_w = 0;
			s_building.disp_h = 0;
			s_building.fb_bp = 0;
			s_building.total_prims = 0;
			s_building.dropped_prims = 0;
			s_building.head_evicted_prims = 0;
			s_building.flags = 0;
			s_building.ee_cycle = 0;
			s_building.ram_blob.clear();
			s_building.prims.clear();
			s_ring_head = 0;
		};

		const u64 cfg_state = s_config_state.load(std::memory_order_acquire);
		const u32 gen = static_cast<u32>(cfg_state >> 32);
		if (gen != s_mtgs_gen)
		{
			reset_building();
			s_mtgs_gen = gen;
			return;
		}

		const bool ring_enabled = s_ring_enabled.load(std::memory_order_relaxed);
		if (ring_enabled && s_ring_skip_empty && (idle_frame || s_building.total_prims == 0))
		{
			reset_building();
			return;
		}
		if (!ring_enabled && (idle_frame || s_building.total_prims == 0))
		{
			reset_building();
			return;
		}

		if (s_ring_head != 0 && s_ring_head < s_building.prims.size())
			std::rotate(s_building.prims.begin(), s_building.prims.begin() + static_cast<ptrdiff_t>(s_ring_head), s_building.prims.end());

		ExtractDisplayInfo(regs, s_building.disp_w, s_building.disp_h, s_building.fb_bp);
		s_building.gs_vsync_count = gs_vsync_count;
		s_building.flags = static_cast<u8>((static_cast<u32>(cfg_state) >> 8) & 0xFFu);
		const u32 committed_seq = ++s_frame_seq;
		const bool is_non_empty = (!idle_frame && s_building.total_prims > 0);
		s_building.frame_seq = committed_seq;
		if (ring_enabled && s_ring_ram_cb)
			s_ring_ram_cb(s_building.ee_cycle, s_building.ram_blob);

		auto committed = std::make_shared<const FrameSnapshot>(std::move(s_building));
		s_building = FrameSnapshot{};
		s_ring_head = 0;

		if (ring_enabled)
		{
			if (s_ring_frames.size() >= s_ring_capacity)
			{
				s_ring_frames.pop_front();
				s_ring_dropped_frames++;
			}
			s_ring_frames.push_back(committed);
		}
		s_committed = std::move(committed);
		if (is_non_empty)
			s_latest_non_empty_frame_seq.store(committed_seq, std::memory_order_release);
	}

	u32 GetLatestNonEmptyFrameSeq()
	{
		return s_latest_non_empty_frame_seq.load(std::memory_order_acquire);
	}

	std::shared_ptr<const FrameSnapshot> ReadLatestFrame()
	{
		std::lock_guard lock(s_mutex);
		return s_committed;
	}

	RingPopResult PopRingFrame()
	{
		std::lock_guard lock(s_mutex);
		RingPopResult res;
		res.ring_dropped_frames = s_ring_dropped_frames;
		if (!s_ring_frames.empty())
		{
			res.frame = std::move(s_ring_frames.front());
			s_ring_frames.pop_front();
			res.has_frame = (res.frame != nullptr);
		}
		res.buffered_remaining = static_cast<u32>(s_ring_frames.size());
		return res;
	}
} // namespace GSProbeTap
