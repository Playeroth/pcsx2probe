// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "ProbeEETrace.h"

#include "Counters.h"
#include "DebugTools/Breakpoints.h"
#include "Memory.h"
#include "PINE.h"
#include "R5900.h"
#include "R5900OpcodeTables.h"
#include "SIO/Pad/Pad.h"
#include "VMManager.h"
#include "VU.h"

#include <algorithm>
#include <array>
#include <cstring>
#include <mutex>

namespace ProbeEETrace
{
	std::atomic_bool g_has_active_exec_taps{false};
	std::atomic_bool g_has_active_hw_watches{false};

	namespace
	{
		struct ExecTapSlot
		{
			bool active = false;
			bool jit_dirty = false;
			u32 std_pc = 0;
			u32 max_hits = 0;
			u32 hits = 0;
			u16 flags = 0;
		};

		struct HwWatchSlot
		{
			bool active = false;
			u32 std_start = 0;
			u32 std_end = 0;
			u32 max_hits = 0;
			u32 hits = 0;
			u8 cond_mask = 0;
			u8 flags = 0;
		};

		struct ExecTraceState
		{
			std::array<ExecTapSlot, kMaxExecTaps> slots{};
			std::array<ExecTapEvent, kExecRingCapacity> ring{};
			u32 head = 0;
			u32 count = 0;
			u32 total_hits = 0;
			u32 overwritten = 0;
			u32 dropped = 0;
			u32 discontinuities = 0;
			u8 active_count = 0;
			u8 ring_state = 0; // 0 = running, 1 = frozen
		};

		struct HwWatchState
		{
			std::array<HwWatchSlot, kMaxHwWatchpoints> slots{};
			std::array<HwWatchEvent, kHwWatchRingCapacity> ring{};
			u32 min_start = 0xFFFFFFFFu;
			u32 max_end = 0;
			u8 cond_union = 0;
			bool jit_dirty = false;
			u32 head = 0;
			u32 count = 0;
			u32 total_hits = 0;
			u32 overwritten = 0;
			u32 dropped = 0;
			u32 discontinuities = 0;
			u8 active_count = 0;
			u8 ring_state = 0; // 0 = running, 1 = frozen
		};

		std::mutex s_exec_mutex;
		ExecTraceState s_exec;

		std::mutex s_hw_mutex;
		HwWatchState s_hw;

		inline bool IsBranchOrJumpEE(u32 addr)
		{
			const u32 op = memRead32(addr);
			const R5900::OPCODE& opcode = R5900::GetInstruction(op);
			return (opcode.flags & IS_BRANCH) != 0;
		}

		inline bool IsSafeRamOrScratchpadRange(u32 std_addr, u32 size)
		{
			if (!eeMem || size == 0 || std_addr > 0xFFFFFFFFu - size)
				return false;
			const u32 end = std_addr + size;
			// Main EE RAM (32 MB) or Scratchpad (16 KB)
			if (end <= 0x02000000u)
				return true;
			if (std_addr >= 0x70000000u && end <= 0x70004000u)
				return true;
			return false;
		}

		void RecomputeHwBoundsLocked()
		{
			u32 min_s = 0xFFFFFFFFu;
			u32 max_e = 0;
			u8 cond_u = 0;
			u8 active = 0;
			for (const HwWatchSlot& s : s_hw.slots)
			{
				if (!s.active)
					continue;
				++active;
				if (s.std_start < min_s)
					min_s = s.std_start;
				if (s.std_end > max_e)
					max_e = s.std_end;
				cond_u |= s.cond_mask;
			}
			s_hw.active_count = active;
			s_hw.min_start = min_s;
			s_hw.max_end = max_e;
			s_hw.cond_union = cond_u;
			g_has_active_hw_watches.store(active > 0, std::memory_order_release);
		}

		bool IsStdPcTappedLocked(u32 std_pc)
		{
			for (const ExecTapSlot& s : s_exec.slots)
			{
				if (s.active && s.std_pc == std_pc)
					return true;
			}
			return false;
		}
	} // namespace

	int IsExecTapNeeded(u32 pc)
	{
		if (!HasActiveExecTaps())
			return 0;
		const std::lock_guard lock(s_exec_mutex);
		int flags = 0;
		if (IsStdPcTappedLocked(standardizeBreakpointAddress(pc)))
			flags |= 1;
		if (IsBranchOrJumpEE(pc) && IsStdPcTappedLocked(standardizeBreakpointAddress(pc + 4)))
			flags |= 2;
		return flags;
	}

	int IsHwWatchNeeded(u32 pc)
	{
		if (!HasActiveHwWatchpoints())
			return 0;
		u32 addr = pc;
		if (IsBranchOrJumpEE(addr))
			addr += 4;
		const u32 op = memRead32(addr);
		const R5900::OPCODE& opcode = R5900::GetInstruction(op);
		if ((opcode.flags & IS_MEMORY) == 0)
			return 0;
		const bool is_store = (opcode.flags & IS_STORE) != 0;
		u32 min_s = 0, max_e = 0;
		u8 cond_u = 0;
		if (!GetHwWatchBounds(min_s, max_e, cond_u))
			return 0;
		if (is_store && (cond_u & (kHwCondWrite | kHwCondWriteOnChange)) == 0)
			return 0;
		if (!is_store && (cond_u & kHwCondRead) == 0)
			return 0;
		return (addr == pc) ? 1 : 2;
	}

	bool GetHwWatchBounds(u32& min_start, u32& max_end, u8& cond_union)
	{
		if (!HasActiveHwWatchpoints())
			return false;
		const std::lock_guard lock(s_hw_mutex);
		if (s_hw.active_count == 0)
			return false;
		min_start = s_hw.min_start;
		max_end = s_hw.max_end;
		cond_union = s_hw.cond_union;
		return true;
	}

	void OnExecTapHit(u32 target_pc)
	{
		if (!HasActiveExecTaps())
			return;

		const u32 std_pc = standardizeBreakpointAddress(target_pc);
		const u64 epoch = PINEServer::GetSessionEpoch();
		const u64 ee_cycles = cpuRegs.cycle;
		const u32 vsync_frame = static_cast<u32>(g_FrameCount);
		const u32 pad_seq = static_cast<u32>(Pad::GetProbePadCompletedPolls(0));

		const std::lock_guard lock(s_exec_mutex);
		for (u8 i = 0; i < kMaxExecTaps; ++i)
		{
			ExecTapSlot& slot = s_exec.slots[i];
			if (!slot.active || slot.std_pc != std_pc)
				continue;

			++slot.hits;
			++s_exec.total_hits;

			if (s_exec.ring_state == 1)
			{
				++s_exec.dropped;
			}
			else
			{
				ExecTapEvent ev{};
				ev.session_epoch = epoch;
				ev.ee_cycles = ee_cycles;
				ev.vsync_frame = vsync_frame;
				ev.pad_poll_seq = pad_seq;
				ev.tap_id = i;
				ev.event_flags = 0;
				ev.reserved = 0;
				ev.pc = target_pc;
				ev.ra = cpuRegs.GPR.n.ra.UL[0];
				ev.sp = cpuRegs.GPR.n.sp.UL[0];
				ev.v0 = cpuRegs.GPR.n.v0.UL[0];
				ev.v1 = cpuRegs.GPR.n.v1.UL[0];
				ev.a0 = cpuRegs.GPR.n.a0.UL[0];
				ev.a1 = cpuRegs.GPR.n.a1.UL[0];
				ev.a2 = cpuRegs.GPR.n.a2.UL[0];
				ev.a3 = cpuRegs.GPR.n.a3.UL[0];
				ev.s0 = cpuRegs.GPR.n.s0.UL[0];
				ev.s1 = cpuRegs.GPR.n.s1.UL[0];
				ev.f12_bits = fpuRegs.fpr[12].UL;

				if (s_exec.count == kExecRingCapacity)
				{
					if ((slot.flags & kExecFlagFreezeOnFull) != 0)
					{
						s_exec.ring_state = 1;
						++s_exec.dropped;
					}
					else
					{
						const u32 write_idx = (s_exec.head + s_exec.count) % kExecRingCapacity;
						s_exec.ring[write_idx] = ev;
						s_exec.head = (s_exec.head + 1) % kExecRingCapacity;
						++s_exec.overwritten;
					}
				}
				else
				{
					const u32 write_idx = (s_exec.head + s_exec.count) % kExecRingCapacity;
					s_exec.ring[write_idx] = ev;
					++s_exec.count;
					if (s_exec.count == kExecRingCapacity && (slot.flags & kExecFlagFreezeOnFull) != 0)
						s_exec.ring_state = 1;
				}
			}

			// Safe in-JIT auto-disarm: never call Cpu->Reset()/Clear() inside executing JIT code.
			if (slot.max_hits > 0 && slot.hits >= slot.max_hits)
			{
				slot.active = false;
				if (s_exec.active_count > 0)
					--s_exec.active_count;
				g_has_active_exec_taps.store(s_exec.active_count > 0, std::memory_order_release);
			}
		}
	}

	void OnHwWatchCandidate(u32 access_addr, u32 inst_pc, u32 packed_size_write, u32 raw_op)
	{
		if (!HasActiveHwWatchpoints())
			return;

		const u32 raw_size = packed_size_write & 0xFFu;
		const bool is_write = ((packed_size_write >> 8) & 1u) != 0;
		const u32 opcode_hi = (raw_op >> 26) & 0x3Fu;
		const u32 rt = (raw_op >> 16) & 0x1Fu;

		const bool is_fpu_store = is_write && (opcode_hi == 0x39u);  // SWC1
		const bool is_cop2_store = is_write && (opcode_hi == 0x3Eu); // SQC2
		const bool is_word_left = (opcode_hi == 0x2Au || opcode_hi == 0x22u);   // SWL / LWL
		const bool is_word_right = (opcode_hi == 0x2Eu || opcode_hi == 0x26u);  // SWR / LWR
		const bool is_dword_left = (opcode_hi == 0x2Cu || opcode_hi == 0x1Au);  // SDL / LDL
		const bool is_dword_right = (opcode_hi == 0x2Du || opcode_hi == 0x1Bu); // SDR / LDR
		const bool is_partial_store = is_write && (is_word_left || is_word_right || is_dword_left || is_dword_right);

		u32 eff_addr = access_addr;
		u32 eff_size = raw_size;
		u32 mem_check_addr = access_addr;
		u32 mem_check_size = raw_size;

		if (is_word_left)
		{
			const u32 shift = access_addr & 3u;
			eff_addr = access_addr & ~3u;
			eff_size = shift + 1u;
			mem_check_addr = eff_addr;
			mem_check_size = 4u;
		}
		else if (is_word_right)
		{
			const u32 shift = access_addr & 3u;
			eff_addr = access_addr;
			eff_size = 4u - shift;
			mem_check_addr = access_addr & ~3u;
			mem_check_size = 4u;
		}
		else if (is_dword_left)
		{
			const u32 shift = access_addr & 7u;
			eff_addr = access_addr & ~7u;
			eff_size = shift + 1u;
			mem_check_addr = eff_addr;
			mem_check_size = 8u;
		}
		else if (is_dword_right)
		{
			const u32 shift = access_addr & 7u;
			eff_addr = access_addr;
			eff_size = 8u - shift;
			mem_check_addr = access_addr & ~7u;
			mem_check_size = 8u;
		}
		else if (raw_size == 16u)
		{
			eff_addr = access_addr & ~0x0Fu;
			eff_size = 16u;
			mem_check_addr = eff_addr;
			mem_check_size = 16u;
		}

		const u32 access_end = (eff_addr <= 0xFFFFFFFFu - eff_size) ? (eff_addr + eff_size) : 0xFFFFFFFFu;
		const bool safe_ram = IsSafeRamOrScratchpadRange(mem_check_addr, mem_check_size);
		const bool value_truncated = (eff_size > 4u);

		u32 old_val = 0;
		u32 new_val = 0;
		bool value_changed = false;

		if (is_word_left)
		{
			const u32 shift = access_addr & 3u;
			const u32 mask = (eff_size == 4u) ? 0xFFFFFFFFu : ((1u << (eff_size * 8u)) - 1u);
			old_val = safe_ram ? (memRead32(mem_check_addr) & mask) : 0u;
			if (is_write)
			{
				new_val = cpuRegs.GPR.r[rt].UL[0] >> ((3u - shift) * 8u);
				value_changed = !safe_ram || (old_val != new_val);
			}
			else
			{
				new_val = old_val;
			}
		}
		else if (is_word_right)
		{
			const u32 shift = access_addr & 3u;
			const u32 mask = (eff_size == 4u) ? 0xFFFFFFFFu : ((1u << (eff_size * 8u)) - 1u);
			old_val = safe_ram ? ((memRead32(mem_check_addr) >> (shift * 8u)) & mask) : 0u;
			if (is_write)
			{
				new_val = cpuRegs.GPR.r[rt].UL[0] & mask;
				value_changed = !safe_ram || (old_val != new_val);
			}
			else
			{
				new_val = old_val;
			}
		}
		else if (is_dword_left)
		{
			const u32 shift = access_addr & 7u;
			const u64 mask64 = (eff_size == 8u) ? ~0ULL : ((1ULL << (eff_size * 8u)) - 1ULL);
			const u64 old64 = safe_ram ? (memRead64(mem_check_addr) & mask64) : 0ULL;
			old_val = static_cast<u32>(old64);
			if (is_write)
			{
				const u64 new64 = cpuRegs.GPR.r[rt].UD[0] >> ((7u - shift) * 8u);
				new_val = static_cast<u32>(new64);
				value_changed = !safe_ram || (old64 != new64);
			}
			else
			{
				new_val = old_val;
			}
		}
		else if (is_dword_right)
		{
			const u32 shift = access_addr & 7u;
			const u64 mask64 = (eff_size == 8u) ? ~0ULL : ((1ULL << (eff_size * 8u)) - 1ULL);
			const u64 old64 = safe_ram ? ((memRead64(mem_check_addr) >> (shift * 8u)) & mask64) : 0ULL;
			old_val = static_cast<u32>(old64);
			if (is_write)
			{
				const u64 new64 = cpuRegs.GPR.r[rt].UD[0] & mask64;
				new_val = static_cast<u32>(new64);
				value_changed = !safe_ram || (old64 != new64);
			}
			else
			{
				new_val = old_val;
			}
		}
		else
		{
			if (safe_ram)
			{
				if (eff_size == 1u)
					old_val = memRead8(eff_addr);
				else if (eff_size == 2u)
					old_val = memRead16(eff_addr);
				else
					old_val = memRead32(eff_addr);
			}

			if (is_write)
			{
				if (is_fpu_store)
				{
					new_val = fpuRegs.fpr[rt].UL;
					value_changed = !safe_ram || (old_val != new_val);
				}
				else if (is_cop2_store)
				{
					new_val = VU0.VF[rt].UL[0];
					if (safe_ram)
					{
						const u64 old_lo = memRead64(eff_addr);
						const u64 old_hi = memRead64(eff_addr + 8u);
						value_changed = (old_lo != VU0.VF[rt].UD[0]) || (old_hi != VU0.VF[rt].UD[1]);
					}
					else
					{
						value_changed = true;
					}
				}
				else if (eff_size == 1u)
				{
					new_val = cpuRegs.GPR.r[rt].UL[0] & 0xFFu;
					value_changed = !safe_ram || (old_val != new_val);
				}
				else if (eff_size == 2u)
				{
					new_val = cpuRegs.GPR.r[rt].UL[0] & 0xFFFFu;
					value_changed = !safe_ram || (old_val != new_val);
				}
				else if (eff_size == 4u)
				{
					new_val = cpuRegs.GPR.r[rt].UL[0];
					value_changed = !safe_ram || (old_val != new_val);
				}
				else if (eff_size == 8u)
				{
					new_val = cpuRegs.GPR.r[rt].UL[0];
					if (safe_ram)
					{
						const u64 old64 = memRead64(eff_addr);
						value_changed = (old64 != cpuRegs.GPR.r[rt].UD[0]);
					}
					else
					{
						value_changed = true;
					}
				}
				else if (eff_size == 16u)
				{
					new_val = cpuRegs.GPR.r[rt].UL[0];
					if (safe_ram)
					{
						const u64 old_lo = memRead64(eff_addr);
						const u64 old_hi = memRead64(eff_addr + 8u);
						value_changed = (old_lo != cpuRegs.GPR.r[rt].UD[0]) ||
							(old_hi != cpuRegs.GPR.r[rt].UD[1]);
					}
					else
					{
						value_changed = true;
					}
				}
				else
				{
					new_val = cpuRegs.GPR.r[rt].UL[0];
					value_changed = !safe_ram || (old_val != new_val);
				}
			}
			else
			{
				new_val = old_val;
				value_changed = false;
			}
		}

		const u64 epoch = PINEServer::GetSessionEpoch();
		const u64 ee_cycles = cpuRegs.cycle;
		const u32 vsync_frame = static_cast<u32>(g_FrameCount);
		const u32 pad_seq = static_cast<u32>(Pad::GetProbePadCompletedPolls(0));
		const u32 ra = cpuRegs.GPR.n.ra.UL[0];

		const std::lock_guard lock(s_hw_mutex);
		bool any_disarmed = false;
		for (u8 i = 0; i < kMaxHwWatchpoints; ++i)
		{
			HwWatchSlot& slot = s_hw.slots[i];
			if (!slot.active)
				continue;
			if (!(eff_addr < slot.std_end && slot.std_start < access_end))
				continue;

			if (is_write)
			{
				const bool want_write = (slot.cond_mask & kHwCondWrite) != 0;
				const bool want_change = (slot.cond_mask & kHwCondWriteOnChange) != 0;
				if (!want_write && !(want_change && value_changed))
					continue;
			}
			else
			{
				if ((slot.cond_mask & kHwCondRead) == 0)
					continue;
			}

			++slot.hits;
			++s_hw.total_hits;

			if (s_hw.ring_state == 1)
			{
				++s_hw.dropped;
			}
			else
			{
				HwWatchEvent ev{};
				ev.session_epoch = epoch;
				ev.ee_cycles = ee_cycles;
				ev.vsync_frame = vsync_frame;
				ev.pad_poll_seq = pad_seq;
				ev.watch_id = i;
				ev.access_size = static_cast<u8>(eff_size);
				ev.access_flags = (is_write ? kAccessFlagIsWrite : 0u) |
					(value_changed ? kAccessFlagValueChanged : 0u) |
					(is_fpu_store ? kAccessFlagIsFpuStore : 0u) |
					(is_cop2_store ? kAccessFlagIsCop2Store : 0u) |
					(value_truncated ? kAccessFlagValueTruncated : 0u) |
					(is_partial_store ? kAccessFlagPartialStore : 0u) |
					(!safe_ram ? kAccessFlagMemoryUnreadable : 0u);
				ev.reserved = 0;
				ev.pc = inst_pc;
				ev.ra = ra;
				ev.access_addr = eff_addr;
				ev.old_val = old_val;
				ev.new_val = new_val;

				if (s_hw.count == kHwWatchRingCapacity)
				{
					if ((slot.flags & kHwFlagFreezeOnFull) != 0)
					{
						s_hw.ring_state = 1;
						++s_hw.dropped;
					}
					else
					{
						const u32 write_idx = (s_hw.head + s_hw.count) % kHwWatchRingCapacity;
						s_hw.ring[write_idx] = ev;
						s_hw.head = (s_hw.head + 1) % kHwWatchRingCapacity;
						++s_hw.overwritten;
					}
				}
				else
				{
					const u32 write_idx = (s_hw.head + s_hw.count) % kHwWatchRingCapacity;
					s_hw.ring[write_idx] = ev;
					++s_hw.count;
					if (s_hw.count == kHwWatchRingCapacity && (slot.flags & kHwFlagFreezeOnFull) != 0)
						s_hw.ring_state = 1;
				}
			}

			// Safe in-JIT auto-disarm: never call Cpu->Reset() inside executing JIT code.
			if (slot.max_hits > 0 && slot.hits >= slot.max_hits)
			{
				slot.active = false;
				any_disarmed = true;
			}
		}

		if (any_disarmed)
			RecomputeHwBoundsLocked();
	}

	bool SetExecTap(u8 slot_id, u8 action, u16 flags, u32 pc_addr, u32 max_hits,
		u8& out_active_count, u32& out_ring_capacity)
	{
		if (slot_id >= kMaxExecTaps || action > 1)
			return false;
		if ((flags & ~kExecFlagFreezeOnFull) != 0)
			return false;

		u32 clear_old_pc = 0;
		bool has_old_pc = false;
		u32 clear_new_pc = 0;
		bool has_new_pc = false;

		{
			const std::lock_guard lock(s_exec_mutex);
			ExecTapSlot& slot = s_exec.slots[slot_id];

			if (action == 0)
			{
				if (slot.active || slot.jit_dirty)
				{
					clear_old_pc = slot.std_pc;
					has_old_pc = true;
					const bool was_active = slot.active;
					slot = {};
					if (was_active && s_exec.active_count > 0)
						--s_exec.active_count;
					g_has_active_exec_taps.store(s_exec.active_count > 0, std::memory_order_release);
				}
				out_active_count = s_exec.active_count;
				out_ring_capacity = kExecRingCapacity;
			}
			else
			{
				if ((pc_addr & 3u) != 0)
					return false;
				const u32 std_pc = standardizeBreakpointAddress(pc_addr);
				if (slot.active || slot.jit_dirty)
				{
					clear_old_pc = slot.std_pc;
					has_old_pc = true;
				}
				if (!slot.active)
				{
					++s_exec.active_count;
				}
				slot.active = true;
				slot.jit_dirty = true;
				slot.std_pc = std_pc;
				slot.max_hits = max_hits;
				slot.hits = 0;
				slot.flags = flags;
				clear_new_pc = std_pc;
				has_new_pc = true;
				g_has_active_exec_taps.store(true, std::memory_order_release);
				out_active_count = s_exec.active_count;
				out_ring_capacity = kExecRingCapacity;
			}
		}

		// Flush affected JIT blocks (including preceding branch if tapped PC is a delay slot).
		if (VMManager::HasValidVM() && Cpu)
		{
			if (has_old_pc)
			{
				Cpu->Clear(clear_old_pc >= 4 ? clear_old_pc - 4 : clear_old_pc, 2);
			}
			if (has_new_pc && (!has_old_pc || clear_new_pc != clear_old_pc))
			{
				Cpu->Clear(clear_new_pc >= 4 ? clear_new_pc - 4 : clear_new_pc, 2);
			}
		}
		return true;
	}

	bool ReadExecTrace(u16 max_events, u8 flags, RingReadHeader& out_hdr, std::vector<ExecTapEvent>& out_events)
	{
		if (max_events > kMaxReadEvents || (flags & ~(kReadFlagPeek | kReadFlagUnfreeze)) != 0)
			return false;
		if ((flags & (kReadFlagPeek | kReadFlagUnfreeze)) == (kReadFlagPeek | kReadFlagUnfreeze))
			return false;

		const bool peek = (flags & kReadFlagPeek) != 0;
		const bool unfreeze = (flags & kReadFlagUnfreeze) != 0;

		const std::lock_guard lock(s_exec_mutex);
		const u32 to_return = std::min<u32>(s_exec.count, max_events);
		const u32 remaining = peek ? s_exec.count : (s_exec.count - to_return);

		out_events.clear();
		out_events.reserve(to_return);
		for (u32 i = 0; i < to_return; ++i)
		{
			const u32 idx = (s_exec.head + i) % kExecRingCapacity;
			out_events.push_back(s_exec.ring[idx]);
		}
		if (!peek && to_return > 0)
		{
			s_exec.head = (s_exec.head + to_return) % kExecRingCapacity;
			s_exec.count -= to_return;
		}
		if (unfreeze && s_exec.ring_state == 1 && s_exec.count == 0)
			s_exec.ring_state = 0;

		out_hdr.session_epoch = PINEServer::GetSessionEpoch();
		out_hdr.returned = to_return;
		out_hdr.remaining = remaining;
		out_hdr.total_hits = s_exec.total_hits;
		out_hdr.overwritten = s_exec.overwritten;
		out_hdr.dropped = s_exec.dropped;
		out_hdr.discontinuities = s_exec.discontinuities;
		out_hdr.active_count = s_exec.active_count;
		out_hdr.ring_state = s_exec.ring_state;
		out_hdr.reserved = 0;
		return true;
	}

	void ResetExecTaps(bool disarm_all, u8& out_active_count, u8& out_ring_state)
	{
		std::vector<u32> cleared_pcs;
		{
			const std::lock_guard lock(s_exec_mutex);
			s_exec.head = 0;
			s_exec.count = 0;
			s_exec.total_hits = 0;
			s_exec.overwritten = 0;
			s_exec.dropped = 0;
			s_exec.discontinuities = 0;
			s_exec.ring_state = 0;
			if (disarm_all)
			{
				for (ExecTapSlot& slot : s_exec.slots)
				{
					if (slot.active || slot.jit_dirty)
						cleared_pcs.push_back(slot.std_pc);
					slot = {};
				}
				s_exec.active_count = 0;
				g_has_active_exec_taps.store(false, std::memory_order_release);
			}
			out_active_count = s_exec.active_count;
			out_ring_state = s_exec.ring_state;
		}

		if (disarm_all && !cleared_pcs.empty() && VMManager::HasValidVM() && Cpu)
		{
			for (u32 pc : cleared_pcs)
				Cpu->Clear(pc >= 4 ? pc - 4 : pc, 2);
		}
	}

	bool SetHwWatchpoint(u8 slot_id, u8 action, u8 cond_mask, u8 flags, u32 start_addr, u32 end_addr, u32 max_hits,
		u8& out_active_count, u32& out_ring_capacity)
	{
		if (slot_id >= kMaxHwWatchpoints || action > 1)
			return false;
		if ((flags & ~kHwFlagFreezeOnFull) != 0)
			return false;

		bool need_jit_reset = false;
		{
			const std::lock_guard lock(s_hw_mutex);
			HwWatchSlot& slot = s_hw.slots[slot_id];
			if (action == 0)
			{
				if (slot.active)
				{
					slot = {};
					RecomputeHwBoundsLocked();
					need_jit_reset = true;
				}
				else if (s_hw.active_count == 0 && s_hw.jit_dirty)
				{
					need_jit_reset = true;
				}
				if (need_jit_reset)
					s_hw.jit_dirty = (s_hw.active_count > 0);
				out_active_count = s_hw.active_count;
				out_ring_capacity = kHwWatchRingCapacity;
			}
			else
			{
				if (cond_mask == 0 || (cond_mask & ~(kHwCondRead | kHwCondWrite | kHwCondWriteOnChange)) != 0)
					return false;
				if (end_addr <= start_addr)
					return false;
				const u32 std_start = standardizeBreakpointAddress(start_addr);
				// Standardize inclusive last byte and add 1 so mirror-crossing ranges cannot invert silently.
				const u32 std_last = standardizeBreakpointAddress(end_addr - 1u);
				if (std_last < std_start || std_last == 0xFFFFFFFFu)
					return false;
				const u32 std_end = std_last + 1u;

				slot.active = true;
				slot.std_start = std_start;
				slot.std_end = std_end;
				slot.max_hits = max_hits;
				slot.hits = 0;
				slot.cond_mask = cond_mask;
				slot.flags = flags;
				RecomputeHwBoundsLocked();
				s_hw.jit_dirty = true;
				need_jit_reset = true;
				out_active_count = s_hw.active_count;
				out_ring_capacity = kHwWatchRingCapacity;
			}
		}

		if (need_jit_reset && VMManager::HasValidVM() && Cpu)
			Cpu->Reset();
		return true;
	}

	bool ReadHwWatchEvents(u16 max_events, u8 flags, RingReadHeader& out_hdr, std::vector<HwWatchEvent>& out_events)
	{
		if (max_events > kMaxReadEvents || (flags & ~(kReadFlagPeek | kReadFlagUnfreeze)) != 0)
			return false;
		if ((flags & (kReadFlagPeek | kReadFlagUnfreeze)) == (kReadFlagPeek | kReadFlagUnfreeze))
			return false;

		const bool peek = (flags & kReadFlagPeek) != 0;
		const bool unfreeze = (flags & kReadFlagUnfreeze) != 0;

		const std::lock_guard lock(s_hw_mutex);
		const u32 to_return = std::min<u32>(s_hw.count, max_events);
		const u32 remaining = peek ? s_hw.count : (s_hw.count - to_return);

		out_events.clear();
		out_events.reserve(to_return);
		for (u32 i = 0; i < to_return; ++i)
		{
			const u32 idx = (s_hw.head + i) % kHwWatchRingCapacity;
			out_events.push_back(s_hw.ring[idx]);
		}
		if (!peek && to_return > 0)
		{
			s_hw.head = (s_hw.head + to_return) % kHwWatchRingCapacity;
			s_hw.count -= to_return;
		}
		if (unfreeze && s_hw.ring_state == 1 && s_hw.count == 0)
			s_hw.ring_state = 0;

		out_hdr.session_epoch = PINEServer::GetSessionEpoch();
		out_hdr.returned = to_return;
		out_hdr.remaining = remaining;
		out_hdr.total_hits = s_hw.total_hits;
		out_hdr.overwritten = s_hw.overwritten;
		out_hdr.dropped = s_hw.dropped;
		out_hdr.discontinuities = s_hw.discontinuities;
		out_hdr.active_count = s_hw.active_count;
		out_hdr.ring_state = s_hw.ring_state;
		out_hdr.reserved = 0;
		return true;
	}

	void ResetHwWatchpoints(bool disarm_all, u8& out_active_count, u8& out_ring_state)
	{
		bool had_active = false;
		{
			const std::lock_guard lock(s_hw_mutex);
			s_hw.head = 0;
			s_hw.count = 0;
			s_hw.total_hits = 0;
			s_hw.overwritten = 0;
			s_hw.dropped = 0;
			s_hw.discontinuities = 0;
			s_hw.ring_state = 0;
			if (disarm_all)
			{
				had_active = (s_hw.active_count > 0) || s_hw.jit_dirty;
				for (HwWatchSlot& slot : s_hw.slots)
					slot = {};
				RecomputeHwBoundsLocked();
				s_hw.jit_dirty = false;
			}
			out_active_count = s_hw.active_count;
			out_ring_state = s_hw.ring_state;
		}

		if (disarm_all && had_active && VMManager::HasValidVM() && Cpu)
			Cpu->Reset();
	}

	void NotifyDiscontinuity()
	{
		{
			const std::lock_guard lock(s_exec_mutex);
			++s_exec.discontinuities;
		}
		{
			const std::lock_guard lock(s_hw_mutex);
			++s_hw.discontinuities;
		}
	}
} // namespace ProbeEETrace
