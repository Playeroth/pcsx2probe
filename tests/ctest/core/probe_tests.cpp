// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Config.h"
#include "DebugTools/Breakpoints.h"
#include "GS/GSProbeTap.h"
#include "GS/GSState.h"
#include "GS/Renderers/Common/GSVertex.h"
#include "IopMem.h"
#include "Memory.h"
#include "PINE.h"
#include "ProbeEETrace.h"
#include "R5900.h"
#include "SaveState.h"
#include "SIO/Pad/Pad.h"
#include "SIO/Pad/PadDualshock2.h"
#include "SPU2/defs.h"
#include "SPU2/spu2.h"
#include "StateWrapper.h"
#include "VU.h"
#include "common/Error.h"
#include "common/MemorySettingsInterface.h"
#include "common/ZipHelpers.h"

#ifdef _WIN32
#include "common/RedtapeWindows.h"
#include <WinSock2.h>
#include <ws2tcpip.h>
#else
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <zip.h>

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

	const std::shared_ptr<const GSProbeTap::FrameSnapshot> before_snap = GSProbeTap::ReadLatestFrame();
	ASSERT_NE(before_snap, nullptr);
	ASSERT_GT(before_snap->frame_seq, 0u);
	ASSERT_EQ(before_snap->ee_cycle, 111111ULL);
	const u32 pre_restore_seq = before_snap->frame_seq;

	// Timeline discontinuity (savestate / RAM snapshot load or VM reset) must flush stale committed and ring frames.
	PINEServer::NotifyProbeWatchDiscontinuity();

	const std::shared_ptr<const GSProbeTap::FrameSnapshot> after_snap = GSProbeTap::ReadLatestFrame();
	EXPECT_EQ(after_snap, nullptr);

	const GSProbeTap::RingPopResult popped = GSProbeTap::PopRingFrame();
	EXPECT_FALSE(popped.has_frame);
	EXPECT_EQ(popped.frame, nullptr);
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
	ASSERT_NE(post_pop.frame, nullptr);
	EXPECT_GT(post_pop.frame->frame_seq, pre_restore_seq);
	EXPECT_EQ(post_pop.frame->ee_cycle, 222222ULL);
	EXPECT_EQ(post_pop.frame->ram_blob, g_test_ram_blob);

	GSProbeTap::SetRingConfig(false, 0, false, nullptr);
	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
}

TEST(ProbeGS, SharedSnapshotNoDeepCopyAndDiscontinuity)
{
	GSProbeTap::SetConfig(true, 0x7F, 0, 64);
	GSProbeTap::SetRingConfig(true, 4, false, &TestRingRamCallback);
	GSProbeTap::OnVSync(nullptr, 0u, false); // resync generation after SetConfig

	g_test_ram_cycle = 1001ULL;
	g_test_ram_blob = {1u, 2u, 3u, 4u};
	GSProbeTap::OnVSync(nullptr, 1u, false);

	const std::shared_ptr<const GSProbeTap::FrameSnapshot> latest1 = GSProbeTap::ReadLatestFrame();
	const GSProbeTap::RingPopResult pop1 = GSProbeTap::PopRingFrame();
	ASSERT_NE(latest1, nullptr);
	ASSERT_TRUE(pop1.has_frame);
	ASSERT_NE(pop1.frame, nullptr);
	EXPECT_EQ(latest1.get(), pop1.frame.get());
	EXPECT_EQ(latest1->ram_blob, (std::vector<u8>{1u, 2u, 3u, 4u}));

	// Next frame must start from a freshly reset s_building while previous shared snapshot stays intact.
	g_test_ram_cycle = 2002ULL;
	g_test_ram_blob = {5u, 6u};
	GSProbeTap::OnVSync(nullptr, 2u, false);

	const std::shared_ptr<const GSProbeTap::FrameSnapshot> latest2 = GSProbeTap::ReadLatestFrame();
	const GSProbeTap::RingPopResult pop2 = GSProbeTap::PopRingFrame();
	ASSERT_NE(latest2, nullptr);
	ASSERT_TRUE(pop2.has_frame);
	ASSERT_NE(pop2.frame, nullptr);
	EXPECT_EQ(latest2.get(), pop2.frame.get());
	EXPECT_NE(latest2.get(), latest1.get());
	EXPECT_EQ(latest2->frame_seq, latest1->frame_seq + 1u);
	EXPECT_EQ(latest2->ram_blob, (std::vector<u8>{5u, 6u}));
	EXPECT_EQ(latest1->ram_blob, (std::vector<u8>{1u, 2u, 3u, 4u}));

	// Discontinuity clears both committed and ring pointers while preserving monotonic frame_seq.
	const u32 seq_before = latest2->frame_seq;
	PINEServer::NotifyProbeWatchDiscontinuity();
	EXPECT_EQ(GSProbeTap::ReadLatestFrame(), nullptr);
	const GSProbeTap::RingPopResult disc_pop = GSProbeTap::PopRingFrame();
	EXPECT_FALSE(disc_pop.has_frame);
	EXPECT_EQ(disc_pop.frame, nullptr);

	GSProbeTap::OnVSync(nullptr, 3u, false); // resync gen
	GSProbeTap::OnVSync(nullptr, 4u, false);
	const std::shared_ptr<const GSProbeTap::FrameSnapshot> after = GSProbeTap::ReadLatestFrame();
	ASSERT_NE(after, nullptr);
	EXPECT_GT(after->frame_seq, seq_before);

	GSProbeTap::SetRingConfig(false, 0, false, nullptr);
	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
}

TEST(ProbeGS, DisabledVsEnabledEmptyFrameAndVsyncPacketId)
{
	struct TestGSState final : GSState
	{
		void Draw() override {}
	};

	auto state = std::make_unique<TestGSState>();
	GIFRegPRIM prim = {};
	prim.PRIM = GS_POINTLIST;
	state->PRIM = &prim;
	state->m_context = &state->m_env.CTXT[0];
	GSPrivRegSet regs = {};
	state->m_regs = &regs;

	GSVertex v = {};
	v.XYZ.X = 160;
	v.XYZ.Y = 320;
	v.XYZ.Z = 42;
	v.RGBAQ.R = 0x11;
	v.RGBAQ.G = 0x22;
	v.RGBAQ.B = 0x33;
	v.RGBAQ.A = 0x80;
	const u16 idx = 0;

	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
	EXPECT_FALSE(GSProbeTap::IsEnabled());
	EXPECT_FALSE(GSProbeTap::IsRingEnabled());

	// Enabling ring enables both primary tap and ring.
	GSProbeTap::SetRingConfig(true, 4, false, &TestRingRamCallback);
	EXPECT_TRUE(GSProbeTap::IsEnabled());
	EXPECT_TRUE(GSProbeTap::IsRingEnabled());

	// Disabling primary tap (0x93 false) must also disable ring and clear queued frames/drops.
	GSProbeTap::OnVSync(nullptr, 90u, false); // resync gen
	GSProbeTap::OnVSync(nullptr, 91u, false);
	ASSERT_NE(GSProbeTap::ReadLatestFrame(), nullptr);
	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
	EXPECT_FALSE(GSProbeTap::IsEnabled());
	EXPECT_FALSE(GSProbeTap::IsRingEnabled());
	EXPECT_EQ(GSProbeTap::ReadLatestFrame(), nullptr);
	const GSProbeTap::RingPopResult after_disable = GSProbeTap::PopRingFrame();
	EXPECT_FALSE(after_disable.has_frame);
	EXPECT_EQ(after_disable.buffered_remaining, 0u);
	EXPECT_EQ(after_disable.ring_dropped_frames, 0u);

	// OnStateDiscontinuity preserves enabled state while clearing committed and ring frames.
	GSProbeTap::SetRingConfig(true, 4, false, &TestRingRamCallback);
	GSProbeTap::OnVSync(nullptr, 95u, false); // resync gen
	GSProbeTap::OnVSync(nullptr, 96u, false);
	ASSERT_NE(GSProbeTap::ReadLatestFrame(), nullptr);
	const u32 non_empty_before = GSProbeTap::GetLatestNonEmptyFrameSeq();
	PINEServer::NotifyProbeWatchDiscontinuity();
	EXPECT_TRUE(GSProbeTap::IsEnabled());
	EXPECT_TRUE(GSProbeTap::IsRingEnabled());
	EXPECT_EQ(GSProbeTap::ReadLatestFrame(), nullptr);
	EXPECT_FALSE(GSProbeTap::PopRingFrame().has_frame);

	// Gen-change ordering (a): OnVSync BEFORE RecordFlush skips even when skip_empty == false.
	GSProbeTap::OnVSync(nullptr, 200u, false);
	EXPECT_FALSE(GSProbeTap::PopRingFrame().has_frame);
	EXPECT_EQ(GSProbeTap::ReadLatestFrame(), nullptr);

	// Per-packet gs_vsync_count preserved verbatim in FIFO order; empty frames with skip_empty == false
	// advance frame_seq without advancing GetLatestNonEmptyFrameSeq().
	g_test_ram_cycle = 100ULL;
	g_test_ram_blob = {1u};
	GSProbeTap::OnVSync(nullptr, 100u, false);
	g_test_ram_cycle = 101ULL;
	g_test_ram_blob = {2u};
	GSProbeTap::OnVSync(nullptr, 101u, false);
	const GSProbeTap::RingPopResult p100 = GSProbeTap::PopRingFrame();
	const GSProbeTap::RingPopResult p101 = GSProbeTap::PopRingFrame();
	ASSERT_TRUE(p100.has_frame);
	ASSERT_TRUE(p101.has_frame);
	EXPECT_EQ(p100.frame->gs_vsync_count, 100u);
	EXPECT_EQ(p101.frame->gs_vsync_count, 101u);
	EXPECT_EQ(p101.frame->frame_seq, p100.frame->frame_seq + 1u);
	EXPECT_EQ(GSProbeTap::GetLatestNonEmptyFrameSeq(), non_empty_before);

	// Gen-change ordering (b): RecordFlush BEFORE OnVSync resyncs s_mtgs_gen so the very first
	// OnVSync commits normally and advances GetLatestNonEmptyFrameSeq().
	PINEServer::NotifyProbeWatchDiscontinuity();
	GSProbeTap::RecordFlush(*state, &v, &idx, 1u);
	GSProbeTap::OnVSync(nullptr, 201u, false);
	const GSProbeTap::RingPopResult first_after_flush = GSProbeTap::PopRingFrame();
	ASSERT_TRUE(first_after_flush.has_frame);
	EXPECT_EQ(first_after_flush.frame->gs_vsync_count, 201u);
	EXPECT_EQ(first_after_flush.frame->total_prims, 1u);
	EXPECT_EQ(GSProbeTap::GetLatestNonEmptyFrameSeq(), first_after_flush.frame->frame_seq);
	const u32 non_empty_seq = first_after_flush.frame->frame_seq;

	// Idle frame with total_prims > 0 must NOT advance GetLatestNonEmptyFrameSeq().
	GSProbeTap::RecordFlush(*state, &v, &idx, 1u);
	GSProbeTap::OnVSync(nullptr, 202u, true);
	const GSProbeTap::RingPopResult idle_non_zero = GSProbeTap::PopRingFrame();
	ASSERT_TRUE(idle_non_zero.has_frame);
	EXPECT_EQ(GSProbeTap::GetLatestNonEmptyFrameSeq(), non_empty_seq);

	// Ring + skip_empty == true skips idle and zero-prim frames, leaving previous s_committed unchanged.
	GSProbeTap::SetRingConfig(true, 4, true, nullptr);
	GSProbeTap::OnVSync(nullptr, 210u, false);
	GSProbeTap::OnVSync(nullptr, 211u, true);
	GSProbeTap::OnVSync(nullptr, 212u, false);
	EXPECT_FALSE(GSProbeTap::PopRingFrame().has_frame);
	ASSERT_EQ(GSProbeTap::ReadLatestFrame().get(), idle_non_zero.frame.get());
	EXPECT_EQ(GSProbeTap::ReadLatestFrame()->gs_vsync_count, 202u);
	EXPECT_EQ(GSProbeTap::GetLatestNonEmptyFrameSeq(), non_empty_seq);

	// Tap-only mode (!IsRingEnabled()) skips idle and zero-prim frames, leaving latest frame unchanged.
	GSProbeTap::SetRingConfig(false, 0, false, nullptr);
	GSProbeTap::SetConfig(true, 0x7F, 0, 64);
	GSProbeTap::RecordFlush(*state, &v, &idx, 1u);
	GSProbeTap::OnVSync(nullptr, 220u, false);
	const std::shared_ptr<const GSProbeTap::FrameSnapshot> latest_non_empty = GSProbeTap::ReadLatestFrame();
	ASSERT_NE(latest_non_empty, nullptr);
	const u32 tap_only_seq = latest_non_empty->frame_seq;
	GSProbeTap::OnVSync(nullptr, 221u, true);
	GSProbeTap::OnVSync(nullptr, 222u, false);
	ASSERT_EQ(GSProbeTap::ReadLatestFrame().get(), latest_non_empty.get());
	EXPECT_EQ(GSProbeTap::ReadLatestFrame()->frame_seq, tap_only_seq);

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

TEST(ProbeSPU2, ResetCountOnlyOnRealResetAndKeyEventsWhileOff)
{
	PrepareCleanSPU2Cores();
	SPU2::ResetProbe();
	Cycles = 10000;

	const u32 epoch0 = SPU2::GetProbeEpoch();
	const u32 reset0 = SPU2::GetProbeResetCount();

	// SetProbeTap(non-Off) bumps spu2_epoch for mix-trace fencing without bumping reset_count.
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	EXPECT_EQ(SPU2::GetProbeEpoch(), epoch0 + 1u);
	EXPECT_EQ(SPU2::GetProbeResetCount(), reset0);

	// Real ResetProbe() bumps both spu2_epoch and reset_count (and reports Reset since Final was active).
	SPU2::ResetProbe();
	EXPECT_EQ(SPU2::GetProbeEpoch(), epoch0 + 2u);
	EXPECT_EQ(SPU2::GetProbeResetCount(), reset0 + 1u);
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::Reset);

	// Second clean ResetProbe() clears stop_reason to None so idle key events record cleanly.
	SPU2::ResetProbe();
	ASSERT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::None);
	++Cycles;
	SPU2::RecordProbeKeyEvent(0, 0, true);
	++Cycles;
	SPU2::RecordProbeKeyEvent(0, 1, false);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 2u);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 0u);
	EXPECT_EQ(SPU2::GetProbeVoiceEvents().size(), 2u);

	// Idle-only events must NOT turn a clean ResetProbe() into ProbeStopReason::Reset.
	SPU2::ResetProbe();
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::None);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 0u);

	// Idle key events cap at 4096 and increment lost_voice_events thereafter.
	for (u32 i = 0; i < 4096u; ++i)
		SPU2::RecordProbeKeyEvent(0, i % 24u, (i & 1u) == 0u);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 4096u);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 0u);
	SPU2::RecordProbeKeyEvent(0, 0, true);
	SPU2::RecordProbeKeyEvent(0, 1, false);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 4096u);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 2u);

	// Starting a new non-Off tap wipes the buffered events and lost_voice_events.
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 0u);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 0u);

	// Manual stop (not a fault) still allows idle key events to record.
	SPU2::SetProbeTap(SPU2::ProbeTap::Off);
	ASSERT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::Manual);
	SPU2::RecordProbeKeyEvent(1, 0, true);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, 1u);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 0u);

	// Overflow + SetProbeTap(Off): stops appending AND stops incrementing lost_voice_events.
	Cycles = 20000;
	SPU2::SetProbeTap(SPU2::ProbeTap::Final);
	const u32 cap = SPU2::GetProbeStatus().capacity_frames;
	for (u32 i = 0; i < cap; ++i)
	{
		++Cycles;
		SPU2::PushProbePCM(1, -1);
	}
	++Cycles;
	SPU2::PushProbePCM(2, -2); // triggers Overflow (counting_loss = true)
	SPU2::RecordProbeKeyEvent(0, 0, true);
	ASSERT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::Overflow);
	ASSERT_EQ(SPU2::GetProbeStatus().lost_voice_events, 1u);
	const u32 ev_after_overflow = SPU2::GetProbeStatus().voice_event_count;
	SPU2::SetProbeTap(SPU2::ProbeTap::Off);
	SPU2::RecordProbeKeyEvent(0, 1, true);
	SPU2::RecordProbeKeyEvent(0, 2, false);
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::Overflow);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, ev_after_overflow);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 1u);

	// TickDiscontinuity + SetProbeTap(Off): stops appending AND stops incrementing lost_voice_events.
	Cycles = 30000;
	SPU2::StartProbeMixTrace();
	SPU2::ProbeMixFrame frame{};
	++Cycles;
	SPU2::PushProbeMixTrace(frame);
	Cycles = 30500;
	SPU2::PushProbeMixTrace(frame); // triggers TickDiscontinuity (counting_loss = true)
	SPU2::RecordProbeKeyEvent(0, 3, true);
	ASSERT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::TickDiscontinuity);
	ASSERT_EQ(SPU2::GetProbeStatus().lost_voice_events, 1u);
	const u32 ev_after_disc = SPU2::GetProbeStatus().voice_event_count;
	SPU2::SetProbeTap(SPU2::ProbeTap::Off);
	SPU2::RecordProbeKeyEvent(0, 4, true);
	EXPECT_EQ(SPU2::GetProbeStatus().stop_reason, SPU2::ProbeStopReason::TickDiscontinuity);
	EXPECT_EQ(SPU2::GetProbeStatus().voice_event_count, ev_after_disc);
	EXPECT_EQ(SPU2::GetProbeStatus().lost_voice_events, 1u);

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

TEST(ProbePad, OverrideMode1RejectsNonzeroStartOrDuration)
{
	MemorySettingsInterface si;
	si.SetStringValue("Pad1", "Type", "DualShock2");
	Pad::Initialize();
	Pad::LoadConfig(si);
	Pad::ResetAllProbePadStateOnDiscontinuity();

	Pad::ProbePadScheduleResult sched{};
	std::string err;

	// mode=1 rejects nonzero start_offset.
	err.clear();
	EXPECT_FALSE(Pad::SetProbePadOverride(0, 1, 0xFFFEu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 3, 0, 1u, sched, &err));
	EXPECT_FALSE(err.empty());

	// mode=1 rejects nonzero duration_polls.
	err.clear();
	EXPECT_FALSE(Pad::SetProbePadOverride(0, 1, 0xFFFEu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 0, 8, 2u, sched, &err));
	EXPECT_FALSE(err.empty());

	// mode=1 accepts start_offset=0 and duration_polls=0.
	err.clear();
	EXPECT_TRUE(Pad::SetProbePadOverride(0, 1, 0xFFFEu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 0, 0, 3u, sched, &err));
	EXPECT_TRUE(err.empty());

	// mode=0 preserves legacy behavior accepting nonzero start_offset and duration_polls.
	err.clear();
	EXPECT_TRUE(Pad::SetProbePadOverride(0, 0, 0xFFFFu, 0x7Fu, 0x7Fu, 0x7Fu, 0x7Fu, 4, 8, 4u, sched, &err));
	EXPECT_TRUE(err.empty());

	// Schedule setters/readers also populate out_err on failure.
	Pad::ProbePadTickScheduleResult tick_res{};
	err.clear();
	EXPECT_FALSE(Pad::SetProbePadSchedule(99, 0, 0, 0, {}, tick_res, &err));
	EXPECT_FALSE(err.empty());
	err.clear();
	EXPECT_FALSE(Pad::ReadProbePadScheduleStatus(99, tick_res, &err));
	EXPECT_FALSE(err.empty());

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

	// Dispatch boundaries include 0x80..0xB3 and reject out-of-range opcodes.
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0x00u));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0x7Fu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0x80u));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xAAu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xABu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xACu));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xB1u));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xB2u));
	EXPECT_TRUE(PINEServer::IsProbeOpcode(0xB3u));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0xB4u));
	EXPECT_FALSE(PINEServer::IsProbeOpcode(0xFFu));

	// Read-only classification separates passive queries from stateful opcodes.
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::GetProbeCapabilities));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::ReadEmulationClock));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::ReadSPU2ProbeStatus));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::GetLastProbeError));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::ReadMemoryBulk));
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::GetGameInfo));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SetPCMTap));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SetProbeOverlay));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::LoadRamSnapshot));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SetSpeedMode));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::SaveStateSync));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::LoadStateSync));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::WriteMemoryBulk));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeOpcode(PINEServer::ProbeOpcode::FrameAdvance));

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

	// Capability wire payload advertises 0xB3 and Phase 2A feature flags.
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
	EXPECT_EQ(max_op, 0xB3u);
	EXPECT_EQ(op_mask, (1ULL << (0xB3u - 0x80u + 1u)) - 1ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_SPU2_PROBE_STATUS, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_LAST_ERROR, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_SPEED_CONTROL, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_SYNC_SAVESTATE, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_BULK_MEMORY, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_FRAME_ADVANCE, 0ULL);
	EXPECT_NE(feat_flags & PINEServer::CAP_GAME_INFO, 0ULL);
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

TEST(ProbePINE, ReadOnlyClassificationAndCommandPeek)
{
	const std::array<u8, 13> always_ro_ops{{0x80u, 0x82u, 0x87u, 0x92u, 0x94u, 0x95u, 0x99u, 0x9Au, 0x9Eu, 0xABu, 0xACu, 0xB0u, 0xB3u}};
	for (const u8 op : always_ro_ops)
	{
		const std::array<u8, 1> cmd{{op}};
		EXPECT_TRUE(PINEServer::IsReadOnlyProbeCommand(cmd)) << "opcode 0x" << std::hex << int(op);
	}

	// 0x8B is read-only only with 1-byte read form; writing an input mask mutates state.
	EXPECT_TRUE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 1>{{0x8Bu}}));
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 5>{{0x8Bu, 0x00u, 0x00u, 0x00u, 0x00u}}));

	// 0x9C, 0xA1, 0xA4 are read-only only in exact 5-byte peek-without-unfreeze form.
	for (const u8 op : {u8(0x9Cu), u8(0xA1u), u8(0xA4u)})
	{
		EXPECT_TRUE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 5>{{op, 0x10u, 0x00u, 0x01u, 0x00u}}));
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 5>{{op, 0x10u, 0x00u, 0x00u, 0x00u}}));
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 5>{{op, 0x10u, 0x00u, 0x03u, 0x00u}}));
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 5>{{op, 0x10u, 0x00u, 0x01u, 0x01u}}));
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 4>{{op, 0x10u, 0x00u, 0x01u}}));
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 6>{{op, 0x10u, 0x00u, 0x01u, 0x00u, 0x00u}}));
	}

	// Mutating opcodes and empty spans return false.
	EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand({}));
	for (const u8 op : {u8(0x81u), u8(0x90u), u8(0x98u), u8(0xA8u), u8(0xA9u), u8(0xADu), u8(0xAEu), u8(0xAFu), u8(0xB1u), u8(0xB2u)})
		EXPECT_FALSE(PINEServer::IsReadOnlyProbeCommand(std::array<u8, 1>{{op}}));
}

TEST(ProbePINE, ReadGSPrimDisabledVsEmptyHeader)
{
	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
	std::vector<u8> reply;
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;
	std::string msg;

	// Disabled 0x94 and 0xA7 must return UnsupportedInMode with a descriptive message.
	EXPECT_FALSE(PINEServer::BuildGSPrimFrameReply(reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::UnsupportedInMode);
	EXPECT_FALSE(msg.empty());

	reply.clear();
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	EXPECT_FALSE(PINEServer::BuildGSPrimRingFrameReply(reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::UnsupportedInMode);
	EXPECT_FALSE(msg.empty());

	// Primary tap enabled (ring still disabled): 0x94 returns OK empty v2 header; 0xA7 returns UnsupportedInMode.
	GSProbeTap::SetConfig(true, 0x7F, 0, 64);
	reply.assign(5, 0);
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	ASSERT_TRUE(PINEServer::BuildGSPrimFrameReply(reply, err, msg));
	ASSERT_EQ(reply.size(), 5u + 34u);
	u16 ver = 0;
	u32 frame_seq = 99u;
	u32 total_prims = 99u;
	std::memcpy(&ver, reply.data() + 5, 2);
	std::memcpy(&frame_seq, reply.data() + 7, 4);
	std::memcpy(&total_prims, reply.data() + 23, 4);
	EXPECT_EQ(ver, 2u);
	EXPECT_EQ(frame_seq, 0u);
	EXPECT_EQ(total_prims, 0u);

	reply.assign(5, 0);
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	EXPECT_FALSE(PINEServer::BuildGSPrimRingFrameReply(reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::UnsupportedInMode);

	// Ring enabled with no queued frames: both 0x94 and 0xA7 return OK empty v2 headers.
	GSProbeTap::SetRingConfig(true, 4, false, nullptr);
	reply.assign(5, 0);
	ASSERT_TRUE(PINEServer::BuildGSPrimRingFrameReply(reply, err, msg));
	ASSERT_EQ(reply.size(), 5u + 52u);
	std::memcpy(&ver, reply.data() + 5, 2);
	std::memcpy(&frame_seq, reply.data() + 7, 4);
	std::memcpy(&total_prims, reply.data() + 23, 4);
	u32 buffered_remaining = 99u;
	u32 dropped_frames = 99u;
	std::memcpy(&buffered_remaining, reply.data() + 39, 4);
	std::memcpy(&dropped_frames, reply.data() + 43, 4);
	EXPECT_EQ(ver, 2u);
	EXPECT_EQ(frame_seq, 0u);
	EXPECT_EQ(total_prims, 0u);
	EXPECT_EQ(buffered_remaining, 0u);
	EXPECT_EQ(dropped_frames, 0u);

	GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
}

TEST(ProbePINE, LastErrorSlotUtf8AndClear)
{
	PINEServer::ClearLastProbeError();
	std::vector<u8> payload;
	PINEServer::BuildLastProbeErrorPayload(payload, false);
	ASSERT_EQ(payload.size(), 14u);
	u16 err_code = 0xFFFFu;
	u16 msg_len = 0xFFFFu;
	u64 epoch = 0xFFFFu;
	std::memcpy(&err_code, payload.data() + 0, 2);
	std::memcpy(&epoch, payload.data() + 4, 8);
	std::memcpy(&msg_len, payload.data() + 12, 2);
	EXPECT_EQ(err_code, static_cast<u16>(PINEServer::ProbeErrorCode::None));
	EXPECT_EQ(payload[2], 0u);
	EXPECT_EQ(payload[3], 0u);
	EXPECT_EQ(epoch, 0ULL);
	EXPECT_EQ(msg_len, 0u);

	// 254 ASCII bytes + 3-byte UTF-8 sequence must truncate before the 3-byte codepoint (254 bytes, no split).
	std::string long_utf8(254, 'a');
	long_utf8 += "\xE2\x80\xA6";
	long_utf8 += "tail";
	PINEServer::SetLastProbeError(PINEServer::ProbeErrorCode::InvalidArg, 0xB0u, long_utf8, 42ULL);

	// Peek preserves the stored error.
	payload.clear();
	PINEServer::BuildLastProbeErrorPayload(payload, false);
	ASSERT_EQ(payload.size(), 14u + 254u);
	std::memcpy(&err_code, payload.data() + 0, 2);
	std::memcpy(&epoch, payload.data() + 4, 8);
	std::memcpy(&msg_len, payload.data() + 12, 2);
	EXPECT_EQ(err_code, static_cast<u16>(PINEServer::ProbeErrorCode::InvalidArg));
	EXPECT_EQ(payload[2], 0xB0u);
	EXPECT_EQ(payload[3], 0u);
	EXPECT_EQ(epoch, 42ULL);
	EXPECT_EQ(msg_len, 254u);
	EXPECT_EQ(payload.back(), 'a');

	// Read with clear=true returns the error once and resets the slot afterward.
	payload.clear();
	PINEServer::BuildLastProbeErrorPayload(payload, true);
	ASSERT_EQ(payload.size(), 14u + 254u);

	payload.clear();
	PINEServer::BuildLastProbeErrorPayload(payload, false);
	ASSERT_EQ(payload.size(), 14u);
	std::memcpy(&err_code, payload.data() + 0, 2);
	std::memcpy(&msg_len, payload.data() + 12, 2);
	EXPECT_EQ(err_code, static_cast<u16>(PINEServer::ProbeErrorCode::None));
	EXPECT_EQ(payload[2], 0u);
	EXPECT_EQ(msg_len, 0u);
}

TEST(ProbePINE, BulkMemoryBoundsAndClearRange)
{
	u32 out_off = 0;
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;

	// Valid EE physical, KSEG0, KSEG1 reads and writes.
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, 0x00100000u, 64u, false, 0u, out_off, err));
	EXPECT_EQ(out_off, 0x00100000u);
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, 0x80100000u, 64u, true, 0x01u, out_off, err));
	EXPECT_EQ(out_off, 0x00100000u);
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, 0xA0100000u, 64u, false, 0u, out_off, err));
	EXPECT_EQ(out_off, 0x00100000u);

	// Exact EE end boundary succeeds; 1 byte past fails.
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, Ps2MemSize::ExposedRam - 16u, 16u, false, 0u, out_off, err));
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, Ps2MemSize::ExposedRam - 15u, 16u, false, 0u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	// Reject out-of-range alias segments on EE and IOP.
	for (const u32 bad_addr : {0x20000000u, 0x40000000u, 0xC0000000u})
	{
		EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, bad_addr, 4u, false, 0u, out_off, err));
		EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
		EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(1u, bad_addr, 4u, false, 0u, out_off, err));
		EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	}

	// IOP and SPU2 domains validate exact limits; SPU2 does not mask high bits and rejects clear_icache.
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(1u, 0x80010000u, 16u, true, 0x01u, out_off, err));
	EXPECT_EQ(out_off, 0x00010000u);
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(1u, Ps2MemSize::ExposedIopRam, 1u, false, 0u, out_off, err));
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(2u, 0x1FFFF0u, 16u, false, 0u, out_off, err));
	EXPECT_EQ(out_off, 0x1FFFF0u);
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(2u, 0x200000u, 1u, false, 0u, out_off, err));
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(2u, 0x80000000u, 4u, false, 0u, out_off, err));
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(2u, 0x000000u, 4u, true, 0x01u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	// Unknown domain, zero size, unknown flags, and exact payload caps.
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(3u, 0u, 4u, false, 0u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 0u, false, 0u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 4u, true, 0x02u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 4u, false, 0x01u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 649983u, true, 0u, out_off, err));
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 649984u, true, 0u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::TooLarge);
	EXPECT_TRUE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 1999936u, false, 0u, out_off, err));
	EXPECT_FALSE(PINEServer::ValidateBulkMemoryRequest(0u, 0u, 1999937u, false, 0u, out_off, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::TooLarge);

	// Unaligned icache clear covers predecessor instruction and trailing partial dword.
	u32 clear_start = 0;
	u32 clear_dwords = 0;
	PINEServer::ComputeWriteMemoryClearRange(0x00100001u, 4u, clear_start, clear_dwords);
	EXPECT_EQ(clear_start, 0x000FFFFCu);
	EXPECT_EQ(clear_dwords, 3u);
	PINEServer::ComputeWriteMemoryClearRange(0x00000000u, 4u, clear_start, clear_dwords);
	EXPECT_EQ(clear_start, 0x00000000u);
	EXPECT_EQ(clear_dwords, 1u);
	PINEServer::ComputeWriteMemoryClearRange(0x00100004u, 8u, clear_start, clear_dwords);
	EXPECT_EQ(clear_start, 0x00100000u);
	EXPECT_EQ(clear_dwords, 3u);
}

TEST(ProbePINE, RingRamBoundsValidation)
{
	std::vector<u32> offsets;

	// Physical and KSEG0/KSEG1 aliases resolve to validated physical offsets.
	const std::array<PINEServer::RingRamRange, 2> valid_ranges{{{0x80100400u, 4u}, {0xA0100800u, 8u}}};
	EXPECT_TRUE(PINEServer::ValidateRingRamRanges(valid_ranges, offsets));
	ASSERT_EQ(offsets.size(), 2u);
	EXPECT_EQ(offsets[0], 0x00100400u);
	EXPECT_EQ(offsets[1], 0x00100800u);

	// MMIO, KSEG2, and past-end ranges fail closed.
	for (const u32 bad_addr : {0x10000000u, 0x20000000u, 0x40000000u, 0xC0000000u, Ps2MemSize::ExposedRam})
	{
		const std::array<PINEServer::RingRamRange, 1> bad{{{bad_addr, 4u}}};
		EXPECT_FALSE(PINEServer::ValidateRingRamRanges(bad, offsets));
		EXPECT_FALSE(PINEServer::ConfigureRingRam(bad, true));
	}

	// Range crossing the end of EE RAM fails closed.
	const std::array<PINEServer::RingRamRange, 1> crossing{{{Ps2MemSize::ExposedRam - 2u, 4u}}};
	EXPECT_FALSE(PINEServer::ValidateRingRamRanges(crossing, offsets));
	EXPECT_FALSE(PINEServer::ConfigureRingRam(crossing, true));

	// Total bytes > 256 and range count > 8 fail closed.
	const std::array<PINEServer::RingRamRange, 2> oversize{{{0x00100000u, 200u}, {0x00100100u, 57u}}};
	EXPECT_FALSE(PINEServer::ValidateRingRamRanges(oversize, offsets));
	std::array<PINEServer::RingRamRange, 9> too_many{};
	EXPECT_FALSE(PINEServer::ValidateRingRamRanges(too_many, offsets));

	// Valid KSEG0 range reads physical EE memory cleanly.
	vtlb_memWrite<mem32_t>(0x00100500u, 0x11223344u);
	cpuRegs.cycle = 555ULL;
	const std::array<PINEServer::RingRamRange, 1> kseg0_ok{{{0x80100500u, 4u}}};
	ASSERT_TRUE(PINEServer::ConfigureRingRam(kseg0_ok, true));
	u64 sampled_cycle = 0;
	std::vector<u8> sampled_blob;
	PINEServer::SnapshotLatestRingRam(sampled_cycle, sampled_blob);
	ASSERT_EQ(sampled_cycle, 555ULL);
	ASSERT_EQ(sampled_blob.size(), 4u);
	EXPECT_EQ(sampled_blob[0], 0x44u);
	EXPECT_EQ(sampled_blob[3], 0x11u);
	PINEServer::ClearRingRamConfig();
}

TEST(ProbePINE, SpeedModeValidationAndRestore)
{
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;

	// Modes 0..3 with flags=0 succeed when Hardcore is inactive.
	for (u8 mode = 0; mode <= 3; ++mode)
		EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(mode, 0u, 0.0f, false, 1.0f, 2.0f, 0.5f, err));

	// Reject out-of-range mode, unknown flags, and scalar on Unlimited.
	EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(4u, 0u, 1.0f, false, 1.0f, 2.0f, 0.5f, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(0u, 0x02u, 1.0f, false, 1.0f, 2.0f, 0.5f, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(3u, 0x01u, 2.0f, false, 1.0f, 2.0f, 0.5f, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	// Reject non-finite and out-of-[0.05, 10.0] scalars when flags & 0x01.
	for (const float bad_scalar : {
			 std::numeric_limits<float>::quiet_NaN(),
			 std::numeric_limits<float>::infinity(),
			 -std::numeric_limits<float>::infinity(),
			 0.01f,
			 0.0499f,
			 10.001f,
			 100.0f,
		 })
	{
		EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(1u, 0x01u, bad_scalar, false, 1.0f, 2.0f, 0.5f, err));
		EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	}
	EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(2u, 0x01u, 0.05f, false, 1.0f, 2.0f, 0.5f, err));
	EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(0u, 0x01u, 1.0f, false, 1.0f, 2.0f, 0.5f, err));
	EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(1u, 0x01u, 10.0f, false, 1.0f, 2.0f, 0.5f, err));

	// Hardcore checks effective target speed (including when flags == 0).
	EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(2u, 0u, 0.0f, true, 1.0f, 2.0f, 0.5f, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::UnsupportedInMode);
	EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(2u, 0x01u, 1.5f, true, 1.0f, 2.0f, 0.5f, err));
	EXPECT_FALSE(PINEServer::ValidateSpeedModeRequest(0u, 0x01u, 0.99f, true, 1.0f, 2.0f, 0.5f, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::UnsupportedInMode);
	EXPECT_TRUE(PINEServer::ValidateSpeedModeRequest(3u, 0u, 0.0f, true, 1.0f, 2.0f, 0.5f, err));

	// Unconditional restore reverts runtime scalars even after subsequent changes and is idempotent.
	const float orig_nom = EmuConfig.EmulationSpeed.NominalScalar;
	const float orig_turbo = EmuConfig.EmulationSpeed.TurboScalar;
	const float orig_slomo = EmuConfig.EmulationSpeed.SlomoScalar;
	EmuConfig.EmulationSpeed.NominalScalar = 1.0f;
	EmuConfig.EmulationSpeed.TurboScalar = 2.0f;
	EmuConfig.EmulationSpeed.SlomoScalar = 0.5f;

	PINEServer::SaveSpeedOverrideIfInactive();
	EmuConfig.EmulationSpeed.NominalScalar = 1.25f;
	EmuConfig.EmulationSpeed.TurboScalar = 4.0f;
	EmuConfig.EmulationSpeed.SlomoScalar = 0.25f;
	// Second snapshot call while active must not overwrite the original snapshot.
	PINEServer::SaveSpeedOverrideIfInactive();
	PINEServer::RestoreSpeedOverrideIfActive();
	EXPECT_FLOAT_EQ(EmuConfig.EmulationSpeed.NominalScalar, 1.0f);
	EXPECT_FLOAT_EQ(EmuConfig.EmulationSpeed.TurboScalar, 2.0f);
	EXPECT_FLOAT_EQ(EmuConfig.EmulationSpeed.SlomoScalar, 0.5f);

	// Calling restore again when inactive is a no-op.
	EmuConfig.EmulationSpeed.TurboScalar = 3.0f;
	PINEServer::RestoreSpeedOverrideIfActive();
	EXPECT_FLOAT_EQ(EmuConfig.EmulationSpeed.TurboScalar, 3.0f);

	EmuConfig.EmulationSpeed.NominalScalar = orig_nom;
	EmuConfig.EmulationSpeed.TurboScalar = orig_turbo;
	EmuConfig.EmulationSpeed.SlomoScalar = orig_slomo;
}

TEST(ProbePINE, SaveLoadSyncRequestValidation)
{
	auto make_req = [](u8 kind, u8 flags, s32 slot_or_reserved, std::string_view path) {
		std::vector<u8> buf(8 + path.size(), 0);
		buf[0] = kind;
		buf[1] = flags;
		std::memcpy(buf.data() + 2, &slot_or_reserved, 4);
		const u16 path_len = static_cast<u16>(path.size());
		std::memcpy(buf.data() + 6, &path_len, 2);
		if (!path.empty())
			std::memcpy(buf.data() + 8, path.data(), path.size());
		return buf;
	};

	PINEServer::SaveLoadSyncParams out;
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;

	// Valid slot bounds 0..10 for save and load (including backup flag).
	EXPECT_TRUE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0u, 0, {}), false, out, err));
	EXPECT_EQ(out.slot, 0);
	EXPECT_FALSE(out.backup);
	EXPECT_TRUE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0x01u, 10, {}), true, out, err));
	EXPECT_EQ(out.slot, 10);
	EXPECT_TRUE(out.backup);

	// Reject out-of-range slots, nonzero path on slot target, and unknown kind/flags.
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0u, -1, {}), false, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0u, 11, {}), true, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0u, 1, "x.p2s"), false, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(2u, 0u, 0, {}), false, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(0u, 0x02u, 0, {}), false, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	// Valid path target on save (with backup allowed) and load (backup rejected).
	EXPECT_TRUE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0x01u, 0, "state.p2s"), false, out, err));
	EXPECT_EQ(out.path, "state.p2s");
	EXPECT_TRUE(out.backup);
	EXPECT_TRUE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0u, 0, "state.p2s"), true, out, err));
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0x01u, 0, "state.p2s"), true, out, err));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	// Reject empty, >512, embedded NUL, nonzero reserved slot, and mismatched length.
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0u, 0, {}), false, out, err));
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0u, 0, std::string(513, 'a')), false, out, err));
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0u, 0, std::string_view("ab\0cd", 5)), false, out, err));
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(make_req(1u, 0u, 1, "state.p2s"), false, out, err));
	auto trailing = make_req(0u, 0u, 1, {});
	trailing.push_back(0xAAu);
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(trailing, false, out, err));
	auto truncated = make_req(1u, 0u, 0, "state.p2s");
	truncated.pop_back();
	EXPECT_FALSE(PINEServer::ValidateSaveLoadSyncRequest(truncated, false, out, err));
}

TEST(ProbePINE, DisconnectCleanupCancellationAndSpeedRestore)
{
	// Completed cleanup returns true immediately.
	std::atomic_bool cleanup_ran{false};
	const bool ok = PINEServer::RunCancellableDisconnectCleanup(
		[&cleanup_ran](const std::shared_ptr<PINEServer::DisconnectCleanupRequest>& req) {
			const std::lock_guard lock(req->mutex);
			if (!req->cancelled)
			{
				cleanup_ran.store(true, std::memory_order_release);
				req->done = true;
				req->cv.notify_one();
			}
		},
		std::chrono::milliseconds(2500));
	EXPECT_TRUE(ok);
	EXPECT_TRUE(cleanup_ran.load(std::memory_order_acquire));

	// Cancelling a pending cleanup wakes immediately (no 2.5s stall) and prevents late side effects.
	std::shared_ptr<PINEServer::DisconnectCleanupRequest> held_req;
	std::thread cancel_thread;
	const auto t0 = std::chrono::steady_clock::now();
	const bool cancelled_ok = PINEServer::RunCancellableDisconnectCleanup(
		[&held_req, &cancel_thread](const std::shared_ptr<PINEServer::DisconnectCleanupRequest>& req) {
			held_req = req;
			cancel_thread = std::thread([] {
				std::this_thread::sleep_for(std::chrono::milliseconds(20));
				PINEServer::CancelPendingDisconnectCleanup();
			});
		},
		std::chrono::milliseconds(2500));
	const auto elapsed = std::chrono::steady_clock::now() - t0;
	if (cancel_thread.joinable())
		cancel_thread.join();
	EXPECT_FALSE(cancelled_ok);
	EXPECT_LT(elapsed, std::chrono::milliseconds(1000));
	ASSERT_NE(held_req, nullptr);
	{
		const std::lock_guard lock(held_req->mutex);
		EXPECT_TRUE(held_req->cancelled);
	}

	// Idempotent speed restore works even when called after cleanup cancellation.
	const float orig_turbo = EmuConfig.EmulationSpeed.TurboScalar;
	EmuConfig.EmulationSpeed.TurboScalar = 2.0f;
	PINEServer::SaveSpeedOverrideIfInactive();
	EmuConfig.EmulationSpeed.TurboScalar = 5.0f;
	PINEServer::RestoreSpeedOverrideIfActive();
	EXPECT_FLOAT_EQ(EmuConfig.EmulationSpeed.TurboScalar, 2.0f);
	EmuConfig.EmulationSpeed.TurboScalar = orig_turbo;
}

TEST(ProbeSaveState, SpanLoadingBoundsAndZeroCopy)
{
	// Raw pointer + size span load reads exact bytes with zero intermediate copy.
	const std::array<u8, 4> raw{{0x11u, 0x22u, 0x33u, 0x44u}};
	memLoadingState span_reader(raw.data(), raw.size());
	std::array<u8, 4> dst{};
	span_reader.FreezeMem(dst.data(), static_cast<int>(dst.size()));
	EXPECT_TRUE(span_reader.IsOkay());
	EXPECT_EQ(span_reader.GetCurrentPos(), 4u);
	EXPECT_EQ(dst, raw);

	// Zero-size FreezeMem on an empty/null span is a safe no-op.
	memLoadingState empty_reader(nullptr, 0u);
	empty_reader.FreezeMem(nullptr, 0);
	EXPECT_TRUE(empty_reader.IsOkay());
	EXPECT_EQ(empty_reader.GetCurrentPos(), 0u);

	// Null read data with positive size fails closed and zero-fills destination.
	memLoadingState null_pos_reader(nullptr, 4u);
	dst.fill(0xCCu);
	null_pos_reader.FreezeMem(dst.data(), 4);
	EXPECT_TRUE(null_pos_reader.HasError());
	EXPECT_EQ(dst, (std::array<u8, 4>{{0u, 0u, 0u, 0u}}));

	// Negative size sets error cleanly without crashing or advancing position.
	empty_reader.FreezeMem(dst.data(), -1);
	EXPECT_TRUE(empty_reader.HasError());
	EXPECT_EQ(empty_reader.GetCurrentPos(), 0u);

	// Over-read sets error and zero-fills destination.
	memLoadingState short_reader(raw.data(), 2u);
	dst.fill(0xAAu);
	short_reader.FreezeMem(dst.data(), 4);
	EXPECT_TRUE(short_reader.HasError());
	EXPECT_EQ(dst, (std::array<u8, 4>{{0u, 0u, 0u, 0u}}));

	// PrepBlock rejects negative size and past-end bounds cleanly.
	memLoadingState prep_reader(raw.data(), raw.size());
	prep_reader.PrepBlock(4);
	EXPECT_TRUE(prep_reader.IsOkay());
	prep_reader.PrepBlock(5);
	EXPECT_TRUE(prep_reader.HasError());

	memLoadingState neg_prep(raw.data(), raw.size());
	neg_prep.PrepBlock(-4);
	EXPECT_TRUE(neg_prep.HasError());

	// Existing VmStateBuffer overload continues reading accurately through the read-only path.
	const std::vector<u8> vec{0xDEu, 0xADu, 0xBEu, 0xEFu};
	memLoadingState vec_reader(vec);
	std::array<u8, 4> vec_dst{};
	vec_reader.FreezeMem(vec_dst.data(), 4);
	EXPECT_TRUE(vec_reader.IsOkay());
	EXPECT_EQ(vec_dst, (std::array<u8, 4>{{0xDEu, 0xADu, 0xBEu, 0xEFu}}));

	// Saving path remains intact and GetBlockPtr() works when IsSaving() is true.
	SaveStateBase::VmStateBuffer save_buf;
	memSavingState saver(save_buf);
	saver.PrepBlock(4);
	ASSERT_GE(save_buf.size(), 4u);
	u8* write_ptr = saver.GetBlockPtr();
	ASSERT_NE(write_ptr, nullptr);
	std::memcpy(write_ptr, raw.data(), raw.size());
	saver.CommitBlock(4);
	EXPECT_TRUE(saver.IsOkay());
	EXPECT_EQ(saver.GetCurrentPos(), 4u);
	EXPECT_EQ(std::memcmp(save_buf.data(), raw.data(), raw.size()), 0);
}

TEST(ProbeSaveState, ValidateArchiveRejectsBadAndMissingFiles)
{
	const auto tmp_dir = std::filesystem::temp_directory_path();
	const auto missing = tmp_dir / "pcsx2probe_missing_state_test.p2s";
	std::error_code ec;
	std::filesystem::remove(missing, ec);

	Error err;
	EXPECT_FALSE(SaveState_ValidateArchive(missing.string(), &err));
	EXPECT_TRUE(err.IsValid());

	const auto corrupt = tmp_dir / "pcsx2probe_corrupt_state_test.p2s";
	{
		std::ofstream ofs(corrupt, std::ios::binary | std::ios::trunc);
		ofs.write("not a zip archive", 17);
	}
	err.Clear();
	EXPECT_FALSE(SaveState_ValidateArchive(corrupt.string(), &err));
	EXPECT_TRUE(err.IsValid());
	std::filesystem::remove(corrupt, ec);

	auto write_test_zip = [](const std::filesystem::path& path, const std::vector<std::pair<const char*, std::vector<u8>>>& entries) {
		int ze = 0;
		zip_t* zf = zip_open(path.string().c_str(), ZIP_CREATE | ZIP_TRUNCATE, &ze);
		ASSERT_NE(zf, nullptr);
		for (const auto& [name, data] : entries)
		{
			zip_source_t* zs = zip_source_buffer(zf, data.data(), data.size(), 0);
			ASSERT_NE(zs, nullptr);
			if (zip_file_add(zf, name, zs, ZIP_FL_ENC_UTF_8) < 0)
			{
				zip_source_free(zs);
				zip_discard(zf);
				FAIL() << "zip_file_add failed for " << name;
			}
		}
		ASSERT_EQ(zip_close(zf), 0);
	};

	auto make_version_blob = [](u32 version) {
		std::vector<u8> blob(sizeof(u32) + 32u, 0u);
		std::memcpy(blob.data(), &version, sizeof(u32));
		const char* label = "test";
		std::memcpy(blob.data() + sizeof(u32), label, 4);
		return blob;
	};

	// Valid state version entry, missing PCSX2 Internal Structures.dat.
	const auto missing_internals = tmp_dir / "pcsx2probe_missing_internals_test.p2s";
	write_test_zip(missing_internals, {
		{"PCSX2 Savestate Version.id", make_version_blob(g_SaveVersion)},
	});
	err.Clear();
	EXPECT_FALSE(SaveState_ValidateArchive(missing_internals.string(), &err));
	EXPECT_TRUE(err.IsValid());
	std::filesystem::remove(missing_internals, ec);

	// Wrong major state version with Internal Structures entry present.
	const auto bad_version = tmp_dir / "pcsx2probe_bad_version_test.p2s";
	write_test_zip(bad_version, {
		{"PCSX2 Savestate Version.id", make_version_blob(g_SaveVersion + 0x10000u)},
		{"PCSX2 Internal Structures.dat", {0u, 1u, 2u, 3u}},
	});
	err.Clear();
	EXPECT_FALSE(SaveState_ValidateArchive(bad_version.string(), &err));
	EXPECT_TRUE(err.IsValid());
	std::filesystem::remove(bad_version, ec);
}

TEST(ProbePINE, FrameAdvanceValidationAndCancel)
{
	using PINEServer::FrameAdvanceAction;
	PINEServer::FrameAdvanceParams params{};
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;
	std::string msg;

	// Request bounds validation: wrong length, 0, 601, unknown flags, nonzero reserved.
	EXPECT_FALSE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 3>{{1, 0, 0}}, params, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{0, 0, 0, 0}}, params, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{0x59, 0x02, 0, 0}}, params, err, msg)); // 601
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{1, 0, 0x02, 0}}, params, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);
	EXPECT_FALSE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{1, 0, 0, 1}}, params, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InvalidArg);

	ASSERT_TRUE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{1, 0, 0, 0}}, params, err, msg));
	EXPECT_EQ(params.num_frames, 1u);
	EXPECT_EQ(params.flags, 0u);
	ASSERT_TRUE(PINEServer::ValidateFrameAdvanceRequest(std::array<u8, 4>{{0x58, 0x02, 1, 0}}, params, err, msg)); // 600
	EXPECT_EQ(params.num_frames, 600u);
	EXPECT_EQ(params.flags, 1u);

	// StepFrameAdvanceState: standard flags=0 num_frames=2 sequence.
	u32 rem = 2;
	u16 seen = 0;
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(false, 10, 10, 5, 5, false, rem, seen), FrameAdvanceAction::Continue);
	EXPECT_EQ(rem, 1u);
	EXPECT_EQ(seen, 1u);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 5, 5, false, rem, seen), FrameAdvanceAction::Continue);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(false, 10, 10, 5, 5, false, rem, seen), FrameAdvanceAction::DeferToAfterVSync);
	EXPECT_EQ(rem, 0u);
	EXPECT_EQ(seen, 2u);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 5, 5, false, rem, seen), FrameAdvanceAction::PauseCompleted);

	// Epoch jump aborts immediately in both pre-vsync and post-vsync phases.
	rem = 3;
	seen = 0;
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(false, 11, 10, 5, 5, false, rem, seen), FrameAdvanceAction::AbortEpochJump);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 11, 10, 5, 5, true, rem, seen), FrameAdvanceAction::AbortEpochJump);

	// stop_on_non_empty_draw takes precedence over remaining_frames == 0.
	rem = 1;
	seen = 0;
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(false, 10, 10, 5, 5, true, rem, seen), FrameAdvanceAction::DeferToAfterVSync);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 6, 5, true, rem, seen), FrameAdvanceAction::PauseNonEmptyDraw);

	// AdvancedFrameDisplay mid-vblank sequence: VSyncEnd arrives BEFORE VSyncStart.
	rem = 5;
	seen = 0;
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 8, 7, true, rem, seen), FrameAdvanceAction::PauseNonEmptyDraw);
	EXPECT_EQ(seen, 0u);

	rem = 1;
	seen = 0;
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 7, 7, false, rem, seen), FrameAdvanceAction::Continue);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(false, 10, 10, 7, 7, false, rem, seen), FrameAdvanceAction::DeferToAfterVSync);
	EXPECT_EQ(seen, 1u);
	EXPECT_EQ(PINEServer::StepFrameAdvanceState(true, 10, 10, 7, 7, false, rem, seen), FrameAdvanceAction::PauseCompleted);

	// Stale cancel callback fencing.
	EXPECT_TRUE(PINEServer::ShouldRunFrameAdvanceCancelCallback(42u, 42u, false));
	EXPECT_FALSE(PINEServer::ShouldRunFrameAdvanceCancelCallback(42u, 43u, false));
	EXPECT_FALSE(PINEServer::ShouldRunFrameAdvanceCancelCallback(42u, 42u, true));

	// Waiter interruption (manual pause / host hotkey) bumps vm_control_gen and wakes waiter.
	auto waiter = std::make_shared<PINEServer::FrameAdvanceWaiter>();
	waiter->run_id = 77u;
	waiter->start_epoch = 10u;
	waiter->start_non_empty_seq = 5u;
	waiter->remaining_frames = 5u;
	waiter->stop_on_non_empty_draw = false;
	const u64 gen_before = PINEServer::GetVmControlGen();
	PINEServer::SetActiveFrameAdvanceWaiter(waiter);
	EXPECT_TRUE(PINEServer::IsFrameAdvanceWaitActive());
	// Activating a waiter bumps vm_control_gen atomically under s_frame_advance_mutex so a cancel
	// capturing gen immediately after activation is never fenced out by a delayed start bump.
	const u64 gen_active = PINEServer::GetVmControlGen();
	EXPECT_GT(gen_active, gen_before);
	EXPECT_TRUE(PINEServer::ShouldRunFrameAdvanceCancelCallback(gen_active, PINEServer::GetVmControlGen(), false));
	PINEServer::InterruptFrameAdvance("FrameAdvance interrupted by host FrameAdvance.");
	EXPECT_FALSE(PINEServer::IsFrameAdvanceWaitActive());
	EXPECT_GT(PINEServer::GetVmControlGen(), gen_active);
	{
		const std::lock_guard lock(waiter->mutex);
		EXPECT_TRUE(waiter->cancelled);
		EXPECT_EQ(waiter->error_code, PINEServer::ProbeErrorCode::CorruptOrInvalidState);
		EXPECT_EQ(waiter->error_msg, "FrameAdvance interrupted by host FrameAdvance.");
	}
	EXPECT_FALSE(PINEServer::ShouldRunFrameAdvanceCancelCallback(gen_before, PINEServer::GetVmControlGen(), false));

	// Waiter epoch jump clears active waiter and reports CorruptOrInvalidState without pausing.
	auto waiter2 = std::make_shared<PINEServer::FrameAdvanceWaiter>();
	waiter2->start_epoch = 10u;
	waiter2->remaining_frames = 2u;
	PINEServer::SetActiveFrameAdvanceWaiter(waiter2);
	EXPECT_EQ(PINEServer::StepFrameAdvanceOnVSync(11u), FrameAdvanceAction::AbortEpochJump);
	EXPECT_FALSE(PINEServer::IsFrameAdvanceWaitActive());
	{
		const std::lock_guard lock(waiter2->mutex);
		EXPECT_TRUE(waiter2->done);
		EXPECT_EQ(waiter2->error_code, PINEServer::ProbeErrorCode::CorruptOrInvalidState);
	}
}

TEST(ProbePINE, ClientSocketDisconnectDetection)
{
#ifdef _WIN32
	using TestSock = SOCKET;
	constexpr TestSock kInvalidSock = INVALID_SOCKET;
	constexpr int kShutWr = SD_SEND;
	WSADATA wsa{};
	ASSERT_EQ(WSAStartup(MAKEWORD(2, 2), &wsa), 0);
	auto close_sock = [](TestSock& s) {
		if (s != INVALID_SOCKET)
		{
			closesocket(s);
			s = INVALID_SOCKET;
		}
	};
	auto make_pair = [](TestSock& server, TestSock& client) {
		server = INVALID_SOCKET;
		client = INVALID_SOCKET;
		SOCKET listener = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
		ASSERT_NE(listener, INVALID_SOCKET);
		sockaddr_in addr{};
		addr.sin_family = AF_INET;
		addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
		addr.sin_port = 0;
		ASSERT_EQ(bind(listener, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
		ASSERT_EQ(listen(listener, 1), 0);
		int alen = sizeof(addr);
		ASSERT_EQ(getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &alen), 0);
		client = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
		ASSERT_NE(client, INVALID_SOCKET);
		ASSERT_EQ(connect(client, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)), 0);
		server = accept(listener, nullptr, nullptr);
		closesocket(listener);
		ASSERT_NE(server, INVALID_SOCKET);
	};
	auto set_rst = [](TestSock s) {
		linger lg{1, 0};
		ASSERT_EQ(setsockopt(s, SOL_SOCKET, SO_LINGER, reinterpret_cast<const char*>(&lg), sizeof(lg)), 0);
	};
#else
	using TestSock = int;
	constexpr TestSock kInvalidSock = -1;
	constexpr int kShutWr = SHUT_WR;
	auto close_sock = [](TestSock& s) {
		if (s >= 0)
		{
			close(s);
			s = -1;
		}
	};
	auto make_pair = [](TestSock& server, TestSock& client) {
		int fds[2] = {-1, -1};
		ASSERT_EQ(socketpair(AF_UNIX, SOCK_STREAM, 0, fds), 0);
		server = fds[0];
		client = fds[1];
	};
	auto set_rst = [](TestSock s) {
		linger lg{1, 0};
		ASSERT_EQ(setsockopt(s, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg)), 0);
	};
#endif

	auto wait_disc = [](TestSock s, bool want) {
		const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
		while (std::chrono::steady_clock::now() < deadline)
		{
			if (PINEServer::IsClientSocketDisconnected(static_cast<intptr_t>(s)) == want)
				return true;
			std::this_thread::sleep_for(std::chrono::milliseconds(5));
		}
		return PINEServer::IsClientSocketDisconnected(static_cast<intptr_t>(s)) == want;
	};

	// (f) Invalid socket -> true.
	EXPECT_TRUE(PINEServer::IsClientSocketDisconnected(static_cast<intptr_t>(kInvalidSock)));

	// (a) Idle connected -> false; (b) pipelined unread byte -> false and byte preserved verbatim; (c) FIN -> true.
	{
		TestSock srv = kInvalidSock, cli = kInvalidSock;
		make_pair(srv, cli);
		EXPECT_FALSE(PINEServer::IsClientSocketDisconnected(static_cast<intptr_t>(srv)));
		const char sent = 0x5A;
		ASSERT_EQ(send(cli, &sent, 1, 0), 1);
		std::this_thread::sleep_for(std::chrono::milliseconds(15));
		EXPECT_FALSE(PINEServer::IsClientSocketDisconnected(static_cast<intptr_t>(srv)));
		char recvd = 0;
		ASSERT_EQ(recv(srv, &recvd, 1, 0), 1);
		EXPECT_EQ(recvd, sent);
		close_sock(cli);
		EXPECT_TRUE(wait_disc(srv, true));
		close_sock(srv);
	}

	// (d) RST close (SO_LINGER {1,0}) -> true.
	{
		TestSock srv = kInvalidSock, cli = kInvalidSock;
		make_pair(srv, cli);
		set_rst(cli);
		close_sock(cli);
		EXPECT_TRUE(wait_disc(srv, true));
		close_sock(srv);
	}

	// (e) Half-close (shutdown write side) -> true (documented limit).
	{
		TestSock srv = kInvalidSock, cli = kInvalidSock;
		make_pair(srv, cli);
		ASSERT_EQ(shutdown(cli, kShutWr), 0);
		EXPECT_TRUE(wait_disc(srv, true));
		close_sock(cli);
		close_sock(srv);
	}

#if defined(_WIN32) || defined(__linux__)
	// (g) Pipelined unread byte followed by FIN -> true on Windows 10 2004+ / Linux.
	{
		TestSock srv = kInvalidSock, cli = kInvalidSock;
		make_pair(srv, cli);
		const char sent = 0x33;
		ASSERT_EQ(send(cli, &sent, 1, 0), 1);
		close_sock(cli);
		EXPECT_TRUE(wait_disc(srv, true));
		close_sock(srv);
	}

	// (h) Pipelined unread byte followed by RST -> true.
	{
		TestSock srv = kInvalidSock, cli = kInvalidSock;
		make_pair(srv, cli);
		const char sent = 0x44;
		ASSERT_EQ(send(cli, &sent, 1, 0), 1);
		set_rst(cli);
		close_sock(cli);
		EXPECT_TRUE(wait_disc(srv, true));
		close_sock(srv);
	}
#endif

#ifdef _WIN32
	WSACleanup();
#endif
}

TEST(ProbePINE, GameInfoPayloadClamping)
{
	const std::string long_serial(80, 'S');
	const std::string long_version(80, 'V');
	const std::string long_title(300, 'T');
	const std::string long_elf(1200, 'E');

	std::vector<u8> reply(5, 0);
	PINEServer::BuildGameInfoPayload(0x1122334455667788ULL, 0xAABBCCDDu, 0x12345678u,
		long_serial, long_version, long_title, long_elf, reply);

	ASSERT_GE(reply.size(), 5u + 24u);
	u64 epoch = 0;
	u32 disc_crc = 0;
	u32 cur_crc = 0;
	u16 serial_len = 0, version_len = 0, title_len = 0, elf_len = 0;
	std::memcpy(&epoch, reply.data() + 5, 8);
	std::memcpy(&disc_crc, reply.data() + 13, 4);
	std::memcpy(&cur_crc, reply.data() + 17, 4);
	std::memcpy(&serial_len, reply.data() + 21, 2);
	std::memcpy(&version_len, reply.data() + 23, 2);
	std::memcpy(&title_len, reply.data() + 25, 2);
	std::memcpy(&elf_len, reply.data() + 27, 2);
	EXPECT_EQ(epoch, 0x1122334455667788ULL);
	EXPECT_EQ(disc_crc, 0xAABBCCDDu);
	EXPECT_EQ(cur_crc, 0x12345678u);
	EXPECT_EQ(serial_len, 64u);
	EXPECT_EQ(version_len, 64u);
	EXPECT_EQ(title_len, 255u);
	EXPECT_EQ(elf_len, 1024u);
	ASSERT_EQ(reply.size(), 5u + 24u + 64u + 64u + 255u + 1024u);
}

TEST(ProbePINE, CaptureGSFrameNoFrameAndBorderDefaults)
{
	std::vector<u8> reply(5, 0);
	PINEServer::ProbeErrorCode err = PINEServer::ProbeErrorCode::None;
	std::string msg;

	// no_frame maps to CorruptOrInvalidState.
	EXPECT_FALSE(PINEServer::EncodeCaptureGSFrameReply(false, true, 0, 0, {}, 1024, reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::CorruptOrInvalidState);
	EXPECT_FALSE(msg.empty());

	// Non-no_frame failure maps to InternalError.
	reply.assign(5, 0);
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	EXPECT_FALSE(PINEServer::EncodeCaptureGSFrameReply(false, false, 0, 0, {}, 1024, reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::InternalError);
	EXPECT_FALSE(msg.empty());

	// Valid 2x2 opaque RGBA frame compresses to lossless PNG with magic header.
	const std::vector<u32> pixels{0xFF000000u, 0xFF0000FFu, 0xFF00FF00u, 0xFFFF0000u};
	reply.assign(5, 0);
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	ASSERT_TRUE(PINEServer::EncodeCaptureGSFrameReply(true, false, 2, 2, pixels, 4096, reply, err, msg));
	ASSERT_GT(reply.size(), 5u + 8u + 8u);
	u16 w = 0, h = 0;
	u32 png_len = 0;
	std::memcpy(&w, reply.data() + 5, 2);
	std::memcpy(&h, reply.data() + 7, 2);
	std::memcpy(&png_len, reply.data() + 9, 4);
	EXPECT_EQ(w, 2u);
	EXPECT_EQ(h, 2u);
	EXPECT_EQ(reply.size(), 5u + 8u + png_len);
	const std::array<u8, 8> png_sig{{0x89u, 'P', 'N', 'G', 0x0Du, 0x0Au, 0x1Au, 0x0Au}};
	EXPECT_EQ(std::memcmp(reply.data() + 13, png_sig.data(), png_sig.size()), 0);

	// Tight max_reply_bytes maps to TooLarge.
	reply.assign(5, 0);
	err = PINEServer::ProbeErrorCode::None;
	msg.clear();
	EXPECT_FALSE(PINEServer::EncodeCaptureGSFrameReply(true, false, 2, 2, pixels, 10, reply, err, msg));
	EXPECT_EQ(err, PINEServer::ProbeErrorCode::TooLarge);
}
