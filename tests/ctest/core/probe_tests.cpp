// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "DebugTools/Breakpoints.h"
#include "GS/GSProbeTap.h"
#include "IopMem.h"
#include "Memory.h"
#include "PINE.h"
#include "ProbeEETrace.h"
#include "R5900.h"
#include "SIO/Pad/Pad.h"
#include "SIO/Pad/PadDualshock2.h"
#include "SPU2/defs.h"
#include "SPU2/spu2.h"
#include "StateWrapper.h"
#include "VU.h"
#include "common/MemorySettingsInterface.h"

#include <array>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>

namespace
{
	class ProbeMemoryEnvironment final : public testing::Environment
	{
	public:
		void SetUp() override
		{
			ASSERT_TRUE(SysMemory::Allocate());
			SysMemory::Reset();
		}

		void TearDown() override
		{
			SysMemory::Release();
		}
	};

	testing::Environment* const g_probe_mem_env = testing::AddGlobalTestEnvironment(new ProbeMemoryEnvironment());

	void PrepareCleanSPU2Cores()
	{
		for (int c = 0; c < 2; ++c)
		{
			Cores[c].DMAPtr = nullptr;
			Cores[c].DMARPtr = nullptr;
			for (int v = 0; v < 24; ++v)
			{
				Cores[c].Voices[v].NextA = 0;
				Cores[c].Voices[v].SBuffer = nullptr;
			}
		}
	}

	void SendDS2Poll(PadBase* pad)
	{
		ASSERT_NE(pad, nullptr);
		// SoftReset() sets commandBytesReceived = 1 (byte 0 was device address 0x01).
		auto run_one_poll = [pad]() {
			pad->SoftReset();
			pad->SendCommandByte(0x42); // byte 1: POLL command
			pad->SendCommandByte(0x00); // byte 2: 0x5A header
			for (int i = 0; i < 6; ++i)
				pad->SendCommandByte(0x00); // bytes 3..8: latch + payload
		};
		// First poll latches poll_in_progress; second poll flushes the first at byte 3.
		run_one_poll();
		run_one_poll();
	}

	u64 g_test_ram_cycle = 0;
	std::vector<u8> g_test_ram_blob;

	void TestRingRamCallback(u64& out_ee_cycle, std::vector<u8>& out_ram_blob)
	{
		out_ee_cycle = g_test_ram_cycle;
		out_ram_blob = g_test_ram_blob;
	}
} // namespace

TEST(ProbeSPU2, FreezeLoadResetsProbeAfterCyclesThawed)
{
	PrepareCleanSPU2Cores();

	Cycles = 1234;
	lClocks = 1234ULL * 768ULL;

	freezeData sz{};
	ASSERT_EQ(SPU2freeze(FreezeAction::Size, &sz), 0);
	ASSERT_GT(sz.size, 0);

	std::vector<u8> saved_blob(static_cast<size_t>(sz.size), 0);
	freezeData save_fd{sz.size, saved_blob.data()};
	ASSERT_EQ(SPU2freeze(FreezeAction::Save, &save_fd), 0);

	// Advance cycles and actively record pre-restore PCM frames with a non-zero read cursor.
	Cycles = 5000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	Cycles = 5001;
	SPU2::PushProbePCM(11, 22);
	Cycles = 5002;
	SPU2::PushProbePCM(33, 44);
	std::array<s16, 2> drain{};
	const SPU2::ProbePCMRead pre_read = SPU2::ReadProbePCM(drain.data(), 1);
	ASSERT_EQ(pre_read.frames, 1u);
	ASSERT_EQ(pre_read.first_tick, 5001u);

	const u32 epoch_before = SPU2::GetProbeEpoch();
	const u32 resets_before = SPU2::GetProbeResetCount();

	// Null data buffer must fail without mutating probe state or epochs.
	freezeData null_buf{sz.size, nullptr};
	EXPECT_EQ(SPU2freeze(FreezeAction::Load, &null_buf), -1);
	EXPECT_EQ(SPU2::GetProbeEpoch(), epoch_before);
	EXPECT_EQ(SPU2::GetProbeResetCount(), resets_before);

	// Valid load must restore Cycles first, then reset probe exactly once aligned to restored Cycles + 1.
	freezeData load_fd{sz.size, saved_blob.data()};
	ASSERT_EQ(SPU2freeze(FreezeAction::Load, &load_fd), 0);
	EXPECT_EQ(Cycles, 1234u);
	EXPECT_EQ(SPU2::GetProbeEpoch(), epoch_before + 1u);
	EXPECT_EQ(SPU2::GetProbeResetCount(), resets_before + 1u);

	const SPU2::ProbePCMRead post_read = SPU2::ReadProbePCM(drain.data(), 1);
	EXPECT_EQ(post_read.frames, 0u);
	EXPECT_EQ(post_read.dropped, 0u);
	EXPECT_EQ(post_read.first_tick, 1235u);
}

TEST(ProbeSPU2, FreezeLoadRejectsIncompatibleAndCorruptDataWithoutResettingProbe)
{
	PrepareCleanSPU2Cores();

	Cycles = 2345;
	lClocks = 2345ULL * 768ULL;
	_spu2mem[0] = 0x1357u;
	Cores[0].DMAPtr = reinterpret_cast<u16*>(iopPhysMem(0) + 0x00013578u);
	Cores[0].Voices[0].NextA = 0x00012340u;

	freezeData sz{};
	ASSERT_EQ(SPU2freeze(FreezeAction::Size, &sz), 0);
	ASSERT_GT(sz.size, 0);

	std::vector<u8> valid_blob(static_cast<size_t>(sz.size), 0);
	freezeData save_fd{sz.size, valid_blob.data()};
	ASSERT_EQ(SPU2freeze(FreezeAction::Save, &save_fd), 0);
	Cores[0].DMAPtr = nullptr;

	// Locate spu2id (offset 0) and version (after 4B spu2id + 0x10000 unkregs + 0x200000 mem).
	constexpr size_t kVersionOffset = 4u + 0x10000u + 0x200000u;
	ASSERT_GT(valid_blob.size(), kVersionOffset + 4u);
	u32 saved_id = 0;
	u32 saved_ver = 0;
	std::memcpy(&saved_id, valid_blob.data(), sizeof(saved_id));
	std::memcpy(&saved_ver, valid_blob.data() + kVersionOffset, sizeof(saved_ver));
	ASSERT_EQ(saved_id, 0x1227521u);
	ASSERT_EQ(saved_ver, 0x000eu);

	// Locate NextA and DMAPtr sentinels inside saved blob for out-of-bounds validation.
	const u32 nexta_sentinel = 0x00012340u;
	size_t nexta_offset = 0;
	for (size_t off = kVersionOffset + 4u; off + sizeof(u32) <= valid_blob.size(); off += 4u)
	{
		u32 word = 0;
		std::memcpy(&word, valid_blob.data() + off, sizeof(word));
		if (word == nexta_sentinel)
		{
			nexta_offset = off;
			break;
		}
	}
	ASSERT_GT(nexta_offset, 0u);

	const size_t dmaptr_sentinel = 0x00013578u;
	size_t dmaptr_offset = 0;
	for (size_t off = kVersionOffset + 4u; off + sizeof(size_t) <= valid_blob.size(); off += sizeof(size_t))
	{
		size_t ptr_off = 0;
		std::memcpy(&ptr_off, valid_blob.data() + off, sizeof(ptr_off));
		if (ptr_off == dmaptr_sentinel)
		{
			dmaptr_offset = off;
			break;
		}
	}
	ASSERT_GT(dmaptr_offset, 0u);

	// Establish distinct live SPU2 + active probe recording state that MUST survive failed loads untouched.
	Cycles = 7777;
	lClocks = 7777ULL * 768ULL;
	_spu2mem[0] = static_cast<s16>(0xBEEFu);
	Cores[0].Voices[0].NextA = 0x00000100u;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	Cycles = 7778;
	SPU2::PushProbePCM(55, 66);

	const u32 epoch_before = SPU2::GetProbeEpoch();
	const u32 resets_before = SPU2::GetProbeResetCount();

	auto expect_rejected_without_mutation = [&](freezeData& bad_fd) {
		EXPECT_EQ(SPU2freeze(FreezeAction::Load, &bad_fd), -1);
		EXPECT_EQ(Cycles, 7778u);
		EXPECT_EQ(static_cast<u16>(_spu2mem[0]), 0xBEEFu);
		EXPECT_EQ(Cores[0].Voices[0].NextA, 0x00000100u);
		EXPECT_EQ(SPU2::GetProbeEpoch(), epoch_before);
		EXPECT_EQ(SPU2::GetProbeResetCount(), resets_before);
		const SPU2::ProbeStatus st = SPU2::GetProbeStatus();
		EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Final);
		EXPECT_EQ(st.buffered_frames, 1u);
		EXPECT_EQ(st.first_tick, 7778u);
	};

	// 1. Undersized buffer (non-null, size < SizeIt()) must fail closed.
	std::vector<u8> short_blob(valid_blob.begin(), valid_blob.end() - 1);
	freezeData short_fd{static_cast<s32>(short_blob.size()), short_blob.data()};
	expect_rejected_without_mutation(short_fd);

	// 2. Zeroed / wrong spu2id blob must fail closed without bumping probe epoch.
	std::vector<u8> zero_blob(static_cast<size_t>(sz.size), 0);
	freezeData zero_fd{sz.size, zero_blob.data()};
	expect_rejected_without_mutation(zero_fd);

	// 3. Valid spu2id with older incompatible version must fail closed.
	std::vector<u8> older_blob = valid_blob;
	const u32 older_ver = saved_ver - 1u;
	std::memcpy(older_blob.data() + kVersionOffset, &older_ver, sizeof(older_ver));
	freezeData older_fd{sz.size, older_blob.data()};
	expect_rejected_without_mutation(older_fd);

	// 4. Valid spu2id with newer/future incompatible version must fail closed.
	std::vector<u8> newer_blob = valid_blob;
	const u32 newer_ver = saved_ver + 1u;
	std::memcpy(newer_blob.data() + kVersionOffset, &newer_ver, sizeof(newer_ver));
	freezeData newer_fd{sz.size, newer_blob.data()};
	expect_rejected_without_mutation(newer_fd);

	// 5. Valid spu2id & version with out-of-bounds voice NextA must fail closed without mutating live state.
	std::vector<u8> bad_nexta_blob = valid_blob;
	const u32 oob_nexta = 0x00200000u;
	std::memcpy(bad_nexta_blob.data() + nexta_offset, &oob_nexta, sizeof(oob_nexta));
	freezeData bad_nexta_fd{sz.size, bad_nexta_blob.data()};
	expect_rejected_without_mutation(bad_nexta_fd);

	// 6. Valid spu2id & version with out-of-bounds u16* DMAPtr offset (0x1fffff extends past 2 MB IOP RAM) must fail closed.
	std::vector<u8> bad_dma_blob = valid_blob;
	const size_t oob_dma = 0x001fffffu;
	std::memcpy(bad_dma_blob.data() + dmaptr_offset, &oob_dma, sizeof(oob_dma));
	freezeData bad_dma_fd{sz.size, bad_dma_blob.data()};
	expect_rejected_without_mutation(bad_dma_fd);

	// Buffered pre-failure PCM frame must still be intact and drainable.
	std::array<s16, 2> drained{};
	const SPU2::ProbePCMRead intact = SPU2::ReadProbePCM(drained.data(), 1);
	EXPECT_EQ(intact.frames, 1u);
	EXPECT_EQ(intact.first_tick, 7778u);
	EXPECT_EQ(drained[0], 55);
	EXPECT_EQ(drained[1], 66);

	SPU2::ResetProbe();
}

TEST(ProbePad, FreezeReadClearsAllSlotsAndBufferedHistoryPreservingPollCounter)
{
	MemorySettingsInterface si;
	si.SetStringValue("Pad1", "Type", "DualShock2");
	si.SetStringValue("Pad2", "Type", "None");
	Pad::Initialize();
	Pad::LoadConfig(si);

	// Capture a valid serialized PAD state.
	StateWrapper::VectorMemoryStream write_stream;
	{
		StateWrapper sw(&write_stream, StateWrapper::Mode::Write, 1);
		ASSERT_TRUE(Pad::Freeze(sw));
	}

	// Arm an override on slot 0 (DS2), slot 1 (unplugged), and a tick schedule on slot 2.
	vtlb_memWrite<mem32_t>(0x00100100u, 10u);
	Pad::ProbePadScheduleResult sched0{};
	Pad::ProbePadScheduleResult sched1{};
	ASSERT_TRUE(Pad::SetProbePadOverride(0, 1, 0xFFFEu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 0, 0, 101u, sched0));
	ASSERT_TRUE(Pad::SetProbePadOverride(1, 1, 0xFFFDu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 0, 0, 202u, sched1));

	const std::array<Pad::ProbePadScheduleSegment, 1> segs{{{5u, 0xFFFB, 0x7F, 0x7F, 0x7F, 0x7F}}};
	Pad::ProbePadTickScheduleResult tick_sched{};
	ASSERT_TRUE(Pad::SetProbePadSchedule(2, 1, 0x00100100u, 303u, segs, tick_sched));
	ASSERT_EQ(tick_sched.active, 1u);

	// Perform a real DS2 poll on slot 0 so completed_polls increments and a buffered event is queued.
	const u64 polls_before = Pad::GetProbePadCompletedPolls(0);
	SendDS2Poll(Pad::GetPad(0));
	const u64 polls_after = Pad::GetProbePadCompletedPolls(0);
	ASSERT_GT(polls_after, polls_before);

	// Failed/incompatible PAD stream must fail without clobbering active state or buffered history.
	const std::array<u8, 8> bad_bytes{'B', 'A', 'D', '!', 0, 0, 0, 0};
	StateWrapper::ReadOnlyMemoryStream bad_stream(bad_bytes.data(), static_cast<u32>(bad_bytes.size()));
	{
		StateWrapper sw(&bad_stream, StateWrapper::Mode::Read, 1);
		EXPECT_FALSE(Pad::Freeze(sw));
	}
	Pad::ProbePadTickScheduleResult still_active{};
	ASSERT_TRUE(Pad::ReadProbePadScheduleStatus(2, still_active));
	EXPECT_EQ(still_active.active, 1u);

	// Valid PAD load must clear active overrides/schedules on ALL slots AND invalidate pre-restore buffered events,
	// while preserving the monotonic completed_polls counter.
	StateWrapper::ReadOnlyMemoryStream read_stream(
		write_stream.GetBuffer().data(), static_cast<u32>(write_stream.GetBuffer().size()));
	{
		StateWrapper sw(&read_stream, StateWrapper::Mode::Read, 1);
		ASSERT_TRUE(Pad::Freeze(sw));
	}

	EXPECT_EQ(Pad::GetProbePadCompletedPolls(0), polls_after);

	Pad::ProbePadEventsResult ev0{};
	ASSERT_TRUE(Pad::ReadProbePadEvents(0, ev0));
	EXPECT_EQ(ev0.current_completed_polls, polls_after);
	EXPECT_TRUE(ev0.events.empty());
	EXPECT_EQ(ev0.dropped, 0u);

	Pad::ProbePadTickScheduleResult cleared_sched{};
	ASSERT_TRUE(Pad::ReadProbePadScheduleStatus(2, cleared_sched));
	EXPECT_EQ(cleared_sched.active, 0u);

	Pad::Shutdown();
}

TEST(ProbePad, FreezeReadRejectsInvalidTypeAndCorruptMismatchWithoutClearingProbe)
{
	const bool prev_mtap1 = EmuConfig.Pad.MultitapPort1_Enabled;
	const Pad::ControllerType prev_slot0_type = EmuConfig.Pad.Ports[0].Type;
	const Pad::ControllerType prev_slot7_type = EmuConfig.Pad.Ports[7].Type;

	MemorySettingsInterface si;
	Pad::Initialize();

	// 1. Capture a valid PAD stream where slot 0 and slot 7 are DualShock2.
	EmuConfig.Pad.MultitapPort1_Enabled = true;
	EmuConfig.Pad.Ports[0].Type = Pad::ControllerType::DualShock2;
	EmuConfig.Pad.Ports[7].Type = Pad::ControllerType::DualShock2;
	Pad::LoadConfig(si);
	ASSERT_EQ(Pad::GetPad(7)->GetType(), Pad::ControllerType::DualShock2);

	StateWrapper::VectorMemoryStream slot7_ds2_stream;
	{
		StateWrapper sw(&slot7_ds2_stream, StateWrapper::Mode::Write, 1);
		ASSERT_TRUE(Pad::Freeze(sw));
	}

	// 2. Capture a valid PAD stream where slot 7 is NotConnected (so overwriting its type to 99 still matches PadBase bytes).
	EmuConfig.Pad.Ports[7].Type = Pad::ControllerType::NotConnected;
	Pad::LoadConfig(si);
	ASSERT_EQ(Pad::GetPad(7)->GetType(), Pad::ControllerType::NotConnected);

	StateWrapper::VectorMemoryStream slot7_none_stream;
	{
		StateWrapper sw(&slot7_none_stream, StateWrapper::Mode::Write, 1);
		ASSERT_TRUE(Pad::Freeze(sw));
	}

	// Set up active schedule on slot 2 and buffered poll event on slot 0.
	Pad::ResetAllProbePadStateOnDiscontinuity();
	vtlb_memWrite<mem32_t>(0x00100104u, 20u);
	const std::array<Pad::ProbePadScheduleSegment, 1> segs{{{5u, 0xFFFB, 0x7F, 0x7F, 0x7F, 0x7F}}};
	Pad::ProbePadTickScheduleResult tick_sched{};
	ASSERT_TRUE(Pad::SetProbePadSchedule(2, 1, 0x00100104u, 404u, segs, tick_sched));
	ASSERT_EQ(tick_sched.active, 1u);
	SendDS2Poll(Pad::GetPad(0));
	const u64 polls_before = Pad::GetProbePadCompletedPolls(0);

	// Case A: Corrupt slot 7's "PadDualshock2" marker on the type-mismatch branch (live=None, state=DualShock2).
	// Unpatched Pad::Freeze ignores currentPad->Freeze(sw)==false and still returns true + clears probe state!
	const std::string marker = "PadDualshock2";
	const auto& orig_ds2 = slot7_ds2_stream.GetBuffer();
	std::vector<u8> corrupt_mismatch(orig_ds2.begin(), orig_ds2.end());
	size_t found = 0;
	size_t second_pos = std::string::npos;
	for (size_t i = 0; i + marker.size() <= corrupt_mismatch.size(); ++i)
	{
		if (std::memcmp(corrupt_mismatch.data() + i, marker.data(), marker.size()) == 0)
		{
			++found;
			if (found == 2u)
			{
				second_pos = i;
				break;
			}
		}
	}
	ASSERT_NE(second_pos, std::string::npos);
	corrupt_mismatch[second_pos + marker.size() - 1u] = static_cast<u8>('X');

	{
		StateWrapper::ReadOnlyMemoryStream rs(corrupt_mismatch.data(), static_cast<u32>(corrupt_mismatch.size()));
		StateWrapper sw(&rs, StateWrapper::Mode::Read, 1);
		EXPECT_FALSE(Pad::Freeze(sw));
	}
	EXPECT_EQ(Pad::GetPad(7)->GetType(), Pad::ControllerType::NotConnected);
	Pad::ProbePadTickScheduleResult sched_after_fail{};
	ASSERT_TRUE(Pad::ReadProbePadScheduleStatus(2, sched_after_fail));
	EXPECT_EQ(sched_after_fail.active, 1u);

	// Case B: Out-of-range ControllerType enum (99) on slot 7 (last slot).
	// Locate slot 7's ControllerType byte right before the 8th "PadBase" marker (4B len + 7B "PadBase").
	const auto& orig_none = slot7_none_stream.GetBuffer();
	std::vector<u8> invalid_type(orig_none.begin(), orig_none.end());
	const std::string base_marker = "PadBase";
	size_t base_found = 0;
	size_t eighth_base_pos = std::string::npos;
	for (size_t i = 0; i + base_marker.size() <= invalid_type.size(); ++i)
	{
		if (std::memcmp(invalid_type.data() + i, base_marker.data(), base_marker.size()) == 0)
		{
			++base_found;
			if (base_found == 8u)
			{
				eighth_base_pos = i;
				break;
			}
		}
	}
	ASSERT_NE(eighth_base_pos, std::string::npos);
	ASSERT_GE(eighth_base_pos, 5u);
	const size_t slot7_type_pos = eighth_base_pos - 5u; // 1B ControllerType + 4B string length
	ASSERT_EQ(invalid_type[slot7_type_pos], static_cast<u8>(Pad::ControllerType::NotConnected));
	invalid_type[slot7_type_pos] = 99u;

	{
		StateWrapper::ReadOnlyMemoryStream rs(invalid_type.data(), static_cast<u32>(invalid_type.size()));
		StateWrapper sw(&rs, StateWrapper::Mode::Read, 1);
		EXPECT_FALSE(Pad::Freeze(sw));
	}
	ASSERT_TRUE(Pad::ReadProbePadScheduleStatus(2, sched_after_fail));
	EXPECT_EQ(sched_after_fail.active, 1u);

	// Buffered pre-failure poll event on slot 0 MUST still be intact after both failed loads.
	Pad::ProbePadEventsResult ev_after_fails{};
	ASSERT_TRUE(Pad::ReadProbePadEvents(0, ev_after_fails));
	EXPECT_FALSE(ev_after_fails.events.empty());

	// Queue one more event so positive control verifies valid mismatch DOES clear buffered history + schedule.
	SendDS2Poll(Pad::GetPad(0));
	const u64 polls_before_valid = Pad::GetProbePadCompletedPolls(0);
	ASSERT_GT(polls_before_valid, polls_before);

	// Case C (positive control): valid type-mismatch PAD stream succeeds, preserves live slot 7 type (None),
	// clears active schedule + buffered events, and preserves monotonic completed_polls.
	{
		StateWrapper::ReadOnlyMemoryStream rs(orig_ds2.data(), static_cast<u32>(orig_ds2.size()));
		StateWrapper sw(&rs, StateWrapper::Mode::Read, 1);
		ASSERT_TRUE(Pad::Freeze(sw));
	}
	EXPECT_EQ(Pad::GetPad(7)->GetType(), Pad::ControllerType::NotConnected);
	EXPECT_EQ(Pad::GetProbePadCompletedPolls(0), polls_before_valid);
	Pad::ProbePadTickScheduleResult sched_after_valid{};
	ASSERT_TRUE(Pad::ReadProbePadScheduleStatus(2, sched_after_valid));
	EXPECT_EQ(sched_after_valid.active, 0u);
	Pad::ProbePadEventsResult ev_after_valid{};
	ASSERT_TRUE(Pad::ReadProbePadEvents(0, ev_after_valid));
	EXPECT_TRUE(ev_after_valid.events.empty());

	EmuConfig.Pad.MultitapPort1_Enabled = prev_mtap1;
	EmuConfig.Pad.Ports[0].Type = prev_slot0_type;
	EmuConfig.Pad.Ports[7].Type = prev_slot7_type;
	Pad::Shutdown();
}

TEST(ProbeGS, DiscontinuityInvalidatesCommittedAndRingFramesPreservingMonotonicSeq)
{
	GSProbeTap::SetConfig(true, 0x7F, 0, 64);
	GSProbeTap::SetRingConfig(true, 1, false, &TestRingRamCallback);

	g_test_ram_cycle = 111111ULL;
	g_test_ram_blob = {0xAA, 0xBB, 0xCC, 0xDD};
	// Push 2 frames into capacity-1 ring so ring_dropped_frames becomes 1.
	GSProbeTap::OnVSync(nullptr, 10u, false);
	GSProbeTap::OnVSync(nullptr, 11u, false);

	GSProbeTap::FrameSnapshot before_snap;
	GSProbeTap::ReadLatestFrame(before_snap);
	ASSERT_GT(before_snap.frame_seq, 0u);
	ASSERT_EQ(before_snap.ee_cycle, 111111ULL);
	const u32 pre_restore_seq = before_snap.frame_seq;

	// Timeline discontinuity (savestate / RAM snapshot load or VM reset) must flush stale committed and ring frames.
	PINEServer::NotifyProbeWatchDiscontinuity();

	GSProbeTap::FrameSnapshot after_snap;
	GSProbeTap::ReadLatestFrame(after_snap);
	EXPECT_EQ(after_snap.frame_seq, 0u);
	EXPECT_TRUE(after_snap.ram_blob.empty());

	const GSProbeTap::RingPopResult popped = GSProbeTap::PopRingFrame();
	EXPECT_FALSE(popped.has_frame);
	EXPECT_EQ(popped.buffered_remaining, 0u);
	EXPECT_EQ(popped.ring_dropped_frames, 0u);

	// Subsequent genuine post-restore frame: first OnVSync resyncs generation (discarding any stale
	// pre-restore s_building), second OnVSync commits the clean post-restore frame with monotonic frame_seq.
	g_test_ram_cycle = 222222ULL;
	g_test_ram_blob = {0x11, 0x22, 0x33, 0x44};
	GSProbeTap::OnVSync(nullptr, 12u, false);
	EXPECT_FALSE(GSProbeTap::PopRingFrame().has_frame);
	GSProbeTap::OnVSync(nullptr, 13u, false);
	const GSProbeTap::RingPopResult post_pop = GSProbeTap::PopRingFrame();
	ASSERT_TRUE(post_pop.has_frame);
	EXPECT_GT(post_pop.frame.frame_seq, pre_restore_seq);
	EXPECT_EQ(post_pop.frame.ee_cycle, 222222ULL);
	EXPECT_EQ(post_pop.frame.ram_blob, g_test_ram_blob);

	GSProbeTap::SetRingConfig(false, 0, false, nullptr);
	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
}

TEST(ProbeEETrace, SQC2UsesVU0RegisterAndFull128BitChangeDetection)
{
	u8 active_tmp = 0;
	u8 state_tmp = 0;
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);

	constexpr u32 kAddr = 0x00100200u;
	constexpr u32 kRt = 5u;
	constexpr u32 kSqc2Op = (0x3Eu << 26) | (kRt << 16);

	vtlb_memWrite<mem32_t>(kAddr + 0u, 0x11111111u);
	vtlb_memWrite<mem32_t>(kAddr + 4u, 0x22222222u);
	vtlb_memWrite<mem32_t>(kAddr + 8u, 0x33333333u);
	vtlb_memWrite<mem32_t>(kAddr + 12u, 0x44444444u);

	u8 active = 0;
	u32 cap = 0;
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kAddr, kAddr + 16u, 0, active, cap));

	// Case 1: GPR matches memory, VU0.VF[5].w differs while .x matches memory -> MUST fire on change.
	cpuRegs.GPR.r[kRt].UL[0] = 0x11111111u;
	cpuRegs.GPR.r[kRt].UL[1] = 0x22222222u;
	cpuRegs.GPR.r[kRt].UL[2] = 0x33333333u;
	cpuRegs.GPR.r[kRt].UL[3] = 0x44444444u;
	VU0.VF[kRt].UL[0] = 0x11111111u;
	VU0.VF[kRt].UL[1] = 0x22222222u;
	VU0.VF[kRt].UL[2] = 0x33333333u;
	VU0.VF[kRt].UL[3] = 0x99999999u;

	ProbeEETrace::OnHwWatchCandidate(kAddr, 0x00200010u, 16u | (1u << 8), kSqc2Op);

	ProbeEETrace::RingReadHeader hdr{};
	std::vector<ProbeEETrace::HwWatchEvent> events;
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 1u);
	EXPECT_EQ(events[0].access_addr, kAddr);
	EXPECT_EQ(events[0].access_size, 16u);
	EXPECT_EQ(events[0].old_val, 0x11111111u);
	EXPECT_EQ(events[0].new_val, 0x11111111u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagValueChanged, 0u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagIsCop2Store, 0u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagValueTruncated, 0u);

	// Case 2: VU0.VF[5] matches memory while GPR differs -> MUST NOT fire on WriteOnChange.
	VU0.VF[kRt].UL[3] = 0x44444444u;
	cpuRegs.GPR.r[kRt].UL[0] = 0xDEADBEEFu;
	ProbeEETrace::OnHwWatchCandidate(kAddr, 0x00200014u, 16u | (1u << 8), kSqc2Op);

	events.clear();
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	EXPECT_TRUE(events.empty());

	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
}

TEST(ProbeEETrace, PartialStoresMatchExactByteSpanAndValue)
{
	u8 active_tmp = 0;
	u8 state_tmp = 0;
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);

	constexpr u32 kBase = 0x00100300u;
	constexpr u32 kRt = 6u;
	constexpr u32 kSwlOp = (0x2Au << 26) | (kRt << 16);
	constexpr u32 kSwrOp = (0x2Eu << 26) | (kRt << 16);
	constexpr u32 kSdlOp = (0x2Cu << 26) | (kRt << 16);
	constexpr u32 kSdrOp = (0x2Du << 26) | (kRt << 16);

	vtlb_memWrite<mem32_t>(kBase, 0x12345678u);
	vtlb_memWrite<mem32_t>(kBase + 4u, 0x9ABCDEF0u);

	// SWL at kBase+1 writes [kBase, kBase+2) (2 bytes) with (reg >> 16).
	cpuRegs.GPR.r[kRt].UL[0] = 0xAABBCCDDu;
	u8 active = 0;
	u32 cap = 0;
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kBase, kBase + 1u, 0, active, cap));
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		1, 1, ProbeEETrace::kHwCondWrite, 0, kBase + 2u, kBase + 4u, 0, active, cap));

	ProbeEETrace::OnHwWatchCandidate(kBase + 1u, 0x00200100u, 4u | (1u << 8), kSwlOp);

	ProbeEETrace::RingReadHeader hdr{};
	std::vector<ProbeEETrace::HwWatchEvent> events;
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 1u);
	EXPECT_EQ(events[0].watch_id, 0u);
	EXPECT_EQ(events[0].access_addr, kBase);
	EXPECT_EQ(events[0].access_size, 2u);
	EXPECT_EQ(events[0].old_val, 0x00005678u);
	EXPECT_EQ(events[0].new_val, 0x0000AABBu);

	// SWR at kBase+1 writes [kBase+1, kBase+4) (3 bytes) with (reg & 0xFFFFFF).
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWrite, 0, kBase, kBase + 1u, 0, active, cap));
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		1, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kBase + 3u, kBase + 4u, 0, active, cap));

	ProbeEETrace::OnHwWatchCandidate(kBase + 1u, 0x00200104u, 4u | (1u << 8), kSwrOp);
	events.clear();
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 1u);
	EXPECT_EQ(events[0].watch_id, 1u);
	EXPECT_EQ(events[0].access_addr, kBase + 1u);
	EXPECT_EQ(events[0].access_size, 3u);
	EXPECT_EQ(events[0].old_val, 0x00123456u);
	EXPECT_EQ(events[0].new_val, 0x00BBCCDDu);

	// SDL at kBase+5 writes [kBase, kBase+6) (6 bytes); change ONLY in byte 5 (MSB of written 6 bytes).
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kBase, kBase + 1u, 0, active, cap));
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		1, 1, ProbeEETrace::kHwCondWrite, 0, kBase + 6u, kBase + 8u, 0, active, cap));
	// Memory 8B little-endian: 0x9ABCDEF0_12345678 -> low 6 bytes = 0xDEF0_12345678.
	// Set reg64 so (reg64 >> 16) = 0xEEF0_12345678 (low 4 bytes identical, byte 5 differs: 0xDE -> 0xEE).
	cpuRegs.GPR.r[kRt].UD[0] = 0xEEF0123456780000ULL;

	ProbeEETrace::OnHwWatchCandidate(kBase + 5u, 0x00200108u, 8u | (1u << 8), kSdlOp);
	events.clear();
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 1u);
	EXPECT_EQ(events[0].watch_id, 0u);
	EXPECT_EQ(events[0].access_addr, kBase);
	EXPECT_EQ(events[0].access_size, 6u);
	EXPECT_EQ(events[0].old_val, 0x12345678u);
	EXPECT_EQ(events[0].new_val, 0x12345678u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagValueChanged, 0u);

	// SDR at kBase+2 writes [kBase+2, kBase+8) (6 bytes); change ONLY in byte 7.
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWrite, 0, kBase, kBase + 2u, 0, active, cap));
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		1, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kBase + 7u, kBase + 8u, 0, active, cap));
	// Memory bytes [2..7] = (0x9ABCDEF012345678 >> 16) = 0x0000_9ABCDEF01234.
	// Change top byte (byte 7) 0x9A -> 0xAA, keeping low 4 bytes (0xDEF01234) identical.
	cpuRegs.GPR.r[kRt].UD[0] = 0x0000AABCDEF01234ULL;

	ProbeEETrace::OnHwWatchCandidate(kBase + 2u, 0x0020010Cu, 8u | (1u << 8), kSdrOp);
	events.clear();
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 1u);
	EXPECT_EQ(events[0].watch_id, 1u);
	EXPECT_EQ(events[0].access_addr, kBase + 2u);
	EXPECT_EQ(events[0].access_size, 6u);
	EXPECT_EQ(events[0].old_val, 0xDEF01234u);
	EXPECT_EQ(events[0].new_val, 0xDEF01234u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagValueChanged, 0u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagValueTruncated, 0u);
	EXPECT_NE(events[0].access_flags & ProbeEETrace::kAccessFlagPartialStore, 0u);

	// 4-byte SW must NOT set ValueTruncated; 8-byte SD and 16-byte SQ MUST set ValueTruncated
	// while still detecting upper-lane changes.
	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
	ASSERT_TRUE(ProbeEETrace::SetHwWatchpoint(
		0, 1, ProbeEETrace::kHwCondWriteOnChange, 0, kBase, kBase + 16u, 0, active, cap));
	vtlb_memWrite<mem32_t>(kBase + 0u, 0x10101010u);
	vtlb_memWrite<mem32_t>(kBase + 4u, 0x20202020u);
	vtlb_memWrite<mem32_t>(kBase + 8u, 0x30303030u);
	vtlb_memWrite<mem32_t>(kBase + 12u, 0x40404040u);

	// SW (4B): exact value, NOT truncated.
	cpuRegs.GPR.r[kRt].UL[0] = 0x55555555u;
	ProbeEETrace::OnHwWatchCandidate(kBase, 0x00200200u, 4u | (1u << 8), (0x2Bu << 26) | (kRt << 16));
	// SD (8B): low 32 unchanged, high 32 changed -> fires with ValueChanged + ValueTruncated.
	cpuRegs.GPR.r[kRt].UL[0] = 0x10101010u;
	cpuRegs.GPR.r[kRt].UL[1] = 0x99999999u;
	ProbeEETrace::OnHwWatchCandidate(kBase, 0x00200204u, 8u | (1u << 8), (0x3Fu << 26) | (kRt << 16));
	// SQ (16B): low 64 unchanged, high 64 changed -> fires with ValueChanged + ValueTruncated.
	cpuRegs.GPR.r[kRt].UL[1] = 0x20202020u;
	cpuRegs.GPR.r[kRt].UL[2] = 0x30303030u;
	cpuRegs.GPR.r[kRt].UL[3] = 0x88888888u;
	ProbeEETrace::OnHwWatchCandidate(kBase, 0x00200208u, 16u | (1u << 8), (0x1Fu << 26) | (kRt << 16));

	events.clear();
	ASSERT_TRUE(ProbeEETrace::ReadHwWatchEvents(16, 0, hdr, events));
	ASSERT_EQ(events.size(), 3u);
	EXPECT_EQ(events[0].access_flags & ProbeEETrace::kAccessFlagValueTruncated, 0u);
	EXPECT_EQ(events[0].new_val, 0x55555555u);
	EXPECT_NE(events[1].access_flags & ProbeEETrace::kAccessFlagValueChanged, 0u);
	EXPECT_NE(events[1].access_flags & ProbeEETrace::kAccessFlagValueTruncated, 0u);
	EXPECT_NE(events[2].access_flags & ProbeEETrace::kAccessFlagValueChanged, 0u);
	EXPECT_NE(events[2].access_flags & ProbeEETrace::kAccessFlagValueTruncated, 0u);
	EXPECT_EQ(events[2].access_flags & ProbeEETrace::kAccessFlagIsCop2Store, 0u);

	ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
}

TEST(ProbeSPU2, FiveStateContinuityOverflowDiscontinuityShutdownResetRestart)
{
	PrepareCleanSPU2Cores();
	SPU2::ResetProbe();

	// 1. Intentional manual shutdown preserves intact prefix and sets stop_reason = Manual.
	Cycles = 1000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	const u32 manual_epoch = SPU2::GetProbeEpoch();
	for (u32 i = 0; i < 3; ++i)
	{
		++Cycles;
		SPU2::PushProbePCM(static_cast<s16>(10 + i), static_cast<s16>(-10 - i));
	}
	SPU2::SetProbeTap(SPU2::ProbeTap::Off);
	SPU2::ProbeStatus st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Off);
	EXPECT_EQ(st.last_tap, SPU2::ProbeTap::Final);
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::Manual);
	EXPECT_EQ(st.spu2_epoch, manual_epoch);
	EXPECT_EQ(st.fault_count, 0u);
	EXPECT_EQ(st.observed_lost_frames, 0ULL);
	EXPECT_EQ(st.buffered_frames, 3u);
	EXPECT_EQ(st.flags & SPU2::PROBE_STATUS_FLAG_COUNTING_LOSS, 0u);

	std::array<s16, 6> pcm{};
	const SPU2::ProbePCMRead manual_read = SPU2::ReadProbePCM(pcm.data(), 3);
	EXPECT_EQ(manual_read.first_tick, 1001u);
	EXPECT_EQ(manual_read.frames, 3u);
	EXPECT_EQ(manual_read.dropped, 0u);
	EXPECT_EQ(pcm[0], 10);
	EXPECT_EQ(pcm[5], -12);

	// 2. Overflow includes the first rejected frame, counts continuing observed ticks, and
	//    cleanup SetProbeTap(Off) MUST NOT clobber Overflow with Manual.
	Cycles = 2000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	const u32 cap = SPU2::GetProbeStatus().capacity_frames;
	ASSERT_EQ(cap, 1u << 18);
	for (u32 i = 0; i < cap; ++i)
	{
		++Cycles;
		SPU2::PushProbePCM(static_cast<s16>(i & 0x7FFF), static_cast<s16>(-(static_cast<s32>(i & 0x7FFF))));
	}
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Final);
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::None);
	EXPECT_EQ(st.buffered_frames, cap);
	EXPECT_EQ(st.observed_lost_frames, 0ULL);

	// First rejected frame triggers Overflow.
	++Cycles;
	const u32 overflow_tick = Cycles;
	SPU2::PushProbePCM(99, -99);
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Off);
	EXPECT_EQ(st.last_tap, SPU2::ProbeTap::Final);
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::Overflow);
	EXPECT_EQ(st.fault_count, 1u);
	EXPECT_EQ(st.observed_lost_frames, 1ULL);
	EXPECT_EQ(st.fault_tick, overflow_tick);
	EXPECT_EQ(st.next_tick, overflow_tick);
	EXPECT_NE(st.flags & SPU2::PROBE_STATUS_FLAG_COUNTING_LOSS, 0u);
	EXPECT_EQ(st.flags & SPU2::PROBE_STATUS_FLAG_UNOBSERVED_TICK_GAP, 0u);

	// Subsequent observed mixed ticks and voice key events while faulted accumulate accurately.
	for (int i = 0; i < 50; ++i)
	{
		++Cycles;
		SPU2::NoteProbeFaultedMixTick();
	}
	SPU2::RecordProbeKeyEvent(0, 0, true);
	SPU2::RecordProbeKeyEvent(0, 1, false);
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.observed_lost_frames, 51ULL);
	EXPECT_EQ(st.lost_voice_events, 2u);

	// Cleanup SetProbeTap(Off) stops counting without overwriting Overflow or discarding intact prefix.
	SPU2::SetProbeTap(SPU2::ProbeTap::Off);
	SPU2::NoteProbeFaultedMixTick();
	SPU2::RecordProbeKeyEvent(0, 2, true);
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::Overflow);
	EXPECT_EQ(st.observed_lost_frames, 51ULL);
	EXPECT_EQ(st.lost_voice_events, 2u);
	EXPECT_EQ(st.flags & SPU2::PROBE_STATUS_FLAG_COUNTING_LOSS, 0u);

	std::array<s16, 4> prefix{};
	const SPU2::ProbePCMRead prefix_read = SPU2::ReadProbePCM(prefix.data(), 2);
	EXPECT_EQ(prefix_read.first_tick, 2001u);
	EXPECT_EQ(prefix_read.frames, 2u);
	EXPECT_EQ(prefix_read.dropped, 1u);
	EXPECT_EQ(prefix[0], 0);
	EXPECT_EQ(prefix[2], 1);

	// 3. Tick discontinuity sets UNOBSERVED_TICK_GAP and counts ONLY observed rejected frames
	//    (never conflating skipped clock ticks into observed_lost_frames).
	Cycles = 5000;
	const u32 mix_epoch = SPU2::StartProbeMixTrace();
	SPU2::ProbeMixFrame frame{};
	frame[0] = 42;
	++Cycles; // 5001
	SPU2::PushProbeMixTrace(frame);
	++Cycles; // 5002
	SPU2::PushProbeMixTrace(frame);
	// Jump forward by 500 ticks (497 unobserved ticks).
	Cycles = 5500;
	SPU2::PushProbeMixTrace(frame);
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Off);
	EXPECT_EQ(st.last_tap, SPU2::ProbeTap::MixTrace);
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::TickDiscontinuity);
	EXPECT_NE(st.flags & SPU2::PROBE_STATUS_FLAG_MIX_TRACE, 0u);
	EXPECT_NE(st.flags & SPU2::PROBE_STATUS_FLAG_UNOBSERVED_TICK_GAP, 0u);
	EXPECT_EQ(st.observed_lost_frames, 1ULL);
	EXPECT_EQ(st.next_tick, 5003u);
	EXPECT_EQ(st.fault_tick, 5500u);

	for (int i = 0; i < 4; ++i)
		SPU2::NoteProbeFaultedMixTick();
	EXPECT_EQ(SPU2::GetProbeStatus().observed_lost_frames, 5ULL);

	// Zero-length mix-trace stop preserves TickDiscontinuity and intact prefix remains drainable.
	SPU2::ProbePCMRead mix_res{};
	ASSERT_TRUE(SPU2::ReadProbeMixTrace(mix_epoch, std::span<SPU2::ProbeMixFrame>{}, mix_res));
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::TickDiscontinuity);
	std::array<SPU2::ProbeMixFrame, 2> drained_mix{};
	ASSERT_TRUE(SPU2::ReadProbeMixTrace(mix_epoch, drained_mix, mix_res));
	EXPECT_EQ(mix_res.first_tick, 5001u);
	EXPECT_EQ(mix_res.frames, 2u);
	EXPECT_EQ(mix_res.dropped, 1u);
	EXPECT_EQ(drained_mix[0][0], 42);

	// 4. ResetProbe while active records Reset; clean ResetProbe records None; restart clears faults.
	Cycles = 8000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Core0Wet);
	SPU2::ResetProbe();
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::Reset);
	EXPECT_EQ(st.buffered_frames, 0u);
	EXPECT_EQ(st.first_tick, 8001u);
	EXPECT_EQ(st.next_tick, 8001u);

	SPU2::ResetProbe();
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::None);

	SPU2::SetProbeTap(SPU2::ProbeTap::Core1Wet);
	st = SPU2::GetProbeStatus();
	EXPECT_EQ(st.active_tap, SPU2::ProbeTap::Core1Wet);
	EXPECT_EQ(st.stop_reason, SPU2::ProbeStopReason::None);
	EXPECT_EQ(st.fault_count, 0u);
	EXPECT_EQ(st.observed_lost_frames, 0ULL);
	SPU2::ResetProbe();
}

TEST(ProbePad, OverrideClearPreservesHistoryWhileDiscontinuityClearsHistory)
{
	MemorySettingsInterface si;
	si.SetStringValue("Pad1", "Type", "DualShock2");
	Pad::Initialize();
	Pad::LoadConfig(si);
	Pad::ResetAllProbePadStateOnDiscontinuity();

	Pad::ProbePadScheduleResult sched{};
	ASSERT_TRUE(Pad::SetProbePadOverride(0, 1, 0xFFFEu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 0, 0, 77u, sched));
	SendDS2Poll(Pad::GetPad(0));
	const u64 polls_before = Pad::GetProbePadCompletedPolls(0);

	// Clearing only active overrides preserves buffered history and completed_polls.
	Pad::ResetProbePadOverride(0);
	Pad::ProbePadEventsResult ev_after_override_clear{};
	ASSERT_TRUE(Pad::ReadProbePadEvents(0, ev_after_override_clear));
	EXPECT_FALSE(ev_after_override_clear.events.empty());
	EXPECT_EQ(ev_after_override_clear.current_completed_polls, polls_before);

	// Queue another event and verify discontinuity invalidates history while preserving completed_polls.
	SendDS2Poll(Pad::GetPad(0));
	const u64 polls_after_second = Pad::GetProbePadCompletedPolls(0);
	ASSERT_GT(polls_after_second, polls_before);

	Pad::ResetAllProbePadStateOnDiscontinuity();
	Pad::ProbePadEventsResult ev_after_disc{};
	ASSERT_TRUE(Pad::ReadProbePadEvents(0, ev_after_disc));
	EXPECT_TRUE(ev_after_disc.events.empty());
	EXPECT_EQ(ev_after_disc.dropped, 0u);
	EXPECT_EQ(ev_after_disc.current_completed_polls, polls_after_second);

	Pad::Shutdown();
}

TEST(ProbePINE, CapabilitiesDispatchFramingWireAndClearRange)
{
	// Frame length validation rejects underflow, oversize, and sign-bit-set u32 values.
	EXPECT_FALSE(PINEServer::ValidateFrameLength(0u));
	EXPECT_FALSE(PINEServer::ValidateFrameLength(3u));
	EXPECT_TRUE(PINEServer::ValidateFrameLength(4u));
	EXPECT_TRUE(PINEServer::ValidateFrameLength(5u));
	EXPECT_TRUE(PINEServer::ValidateFrameLength(650000u));
	EXPECT_FALSE(PINEServer::ValidateFrameLength(650001u));
	EXPECT_FALSE(PINEServer::ValidateFrameLength(0x80000000u));
	EXPECT_FALSE(PINEServer::ValidateFrameLength(0xFFFFFFFFu));

	// Dispatch boundaries include 0x80..0xab and reject out-of-range opcodes.
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0x00u));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0x7Fu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0x80u));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xAAu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xABu));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0xACu));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0xFFu));

	// Read-only classification separates passive queries from stateful opcodes.
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::GetProbeCapabilities));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::ReadEmulationClock));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::ReadSPU2ProbeStatus));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SetPCMTap));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SetProbeOverlay));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::LoadRamSnapshot));

	// WriteEECode32 cache invalidation standardizes KSEG0/KSEG1 and covers delay-slot predecessor.
	u32 start = 0;
	u32 dwords = 0;
	PINEServer::ComputeWriteEECodeClearRange(0x00100004u, start, dwords);
	EXPECT_EQ(start, 0x00100000u);
	EXPECT_EQ(dwords, 2u);
	PINEServer::ComputeWriteEECodeClearRange(0x00000000u, start, dwords);
	EXPECT_EQ(start, 0x00000000u);
	EXPECT_EQ(dwords, 1u);
	PINEServer::ComputeWriteEECodeClearRange(0x80100008u, start, dwords);
	EXPECT_EQ(start, 0x00100004u);
	EXPECT_EQ(dwords, 2u);
	PINEServer::ComputeWriteEECodeClearRange(0xA0100008u, start, dwords);
	EXPECT_EQ(start, 0x00100004u);
	EXPECT_EQ(dwords, 2u);

	// WriteIOP32 cache invalidation normalizes KSEG0/KSEG1 offsets and covers delay-slot predecessor.
	PINEServer::ComputeWriteIOPCodeClearRange(0x00000000u, start, dwords);
	EXPECT_EQ(start, 0x00000000u);
	EXPECT_EQ(dwords, 1u);
	PINEServer::ComputeWriteIOPCodeClearRange(0x00010004u, start, dwords);
	EXPECT_EQ(start, 0x00010000u);
	EXPECT_EQ(dwords, 2u);
	PINEServer::ComputeWriteIOPCodeClearRange(0x80010008u, start, dwords);
	EXPECT_EQ(start, 0x00010004u);
	EXPECT_EQ(dwords, 2u);

	// Capability wire payload advertises 0xab and CAP_SPU2_PROBE_STATUS.
	const u64 sess_epoch = PINEServer::BumpSessionEpoch();
	std::vector<u8> caps_payload;
	PINEServer::BuildProbeCapabilitiesPayload(caps_payload);
	ASSERT_EQ(caps_payload.size(), 32u);
	u32 proto_ver = 0;
	u8 min_op = 0;
	u8 max_op = 0;
	u64 op_mask = 0;
	u64 feat_flags = 0;
	u64 wire_epoch = 0;
	std::memcpy(&proto_ver, caps_payload.data() + 0, 4);
	min_op = caps_payload[4];
	max_op = caps_payload[5];
	std::memcpy(&op_mask, caps_payload.data() + 8, 8);
	std::memcpy(&feat_flags, caps_payload.data() + 16, 8);
	std::memcpy(&wire_epoch, caps_payload.data() + 24, 8);
	EXPECT_EQ(proto_ver, 1u);
	EXPECT_EQ(min_op, 0x80u);
	EXPECT_EQ(max_op, 0xABu);
	EXPECT_NE(op_mask & (1ULL << (0xABu - 0x80u)), 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_SPU2_PROBE_STATUS, 0ULL);
	EXPECT_EQ(wire_epoch, sess_epoch);

	// SPU2 probe status wire payload matches exact 68-byte <H4BH2Q11I layout.
	Cycles = 3000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	Cycles = 3010; // Tick discontinuity
	SPU2::PushProbePCM(1, 2);
	SPU2::NoteProbeFaultedMixTick();
	std::vector<u8> status_payload;
	PINEServer::BuildSPU2ProbeStatusPayload(status_payload);
	ASSERT_EQ(status_payload.size(), 68u);
	u16 st_ver = 0;
	u64 st_sess_epoch = 0;
	u64 st_obs_lost = 0;
	u32 st_fault_tick = 0;
	u32 st_next_tick = 0;
	std::memcpy(&st_ver, status_payload.data() + 0, 2);
	std::memcpy(&st_sess_epoch, status_payload.data() + 8, 8);
	std::memcpy(&st_obs_lost, status_payload.data() + 16, 8);
	std::memcpy(&st_next_tick, status_payload.data() + 48, 4);
	std::memcpy(&st_fault_tick, status_payload.data() + 52, 4);
	EXPECT_EQ(st_ver, 1u);
	EXPECT_EQ(status_payload[2], static_cast<u8>(SPU2::ProbeTap::Off));
	EXPECT_EQ(status_payload[3], static_cast<u8>(SPU2::ProbeTap::Final));
	EXPECT_EQ(status_payload[4], static_cast<u8>(SPU2::ProbeStopReason::TickDiscontinuity));
	EXPECT_NE(status_payload[5] & SPU2::PROBE_STATUS_FLAG_UNOBSERVED_TICK_GAP, 0u);
	EXPECT_EQ(st_sess_epoch, sess_epoch);
	EXPECT_EQ(st_obs_lost, 2ULL);
	EXPECT_EQ(st_next_tick, 3001u);
	EXPECT_EQ(st_fault_tick, 3010u);
	SPU2::ResetProbe();

	// Ring RAM samples must be invalidated across state discontinuity so pre-restore RAM never leaks.
	constexpr u32 kRamAddr = 0x00100400u;
	vtlb_memWrite<mem32_t>(kRamAddr, 0xEFBEADDEu);
	cpuRegs.cycle = 987654ULL;
	const std::array<PINEServer::RingRamRange, 1> ranges{{{kRamAddr, 4u}}};
	ASSERT_TRUE(PINEServer::ConfigureRingRam(ranges, true));
	u64 sampled_cycle = 0;
	std::vector<u8> sampled_blob;
	PINEServer::SnapshotLatestRingRam(sampled_cycle, sampled_blob);
	ASSERT_EQ(sampled_cycle, 987654ULL);
	ASSERT_EQ(sampled_blob.size(), 4u);
	ASSERT_EQ(sampled_blob[0], 0xDEu);

	PINEServer::NotifyProbeWatchDiscontinuity();
	PINEServer::SnapshotLatestRingRam(sampled_cycle, sampled_blob);
	EXPECT_EQ(sampled_cycle, 0ULL);
	EXPECT_TRUE(sampled_blob.empty());
	PINEServer::ClearRingRamConfig();
}
