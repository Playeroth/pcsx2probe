// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Host/AudioStream.h"
#include "SPU2/Debug.h"
#include "SPU2/defs.h"
#include "SPU2/spu2.h"
#include "SPU2/interpolate_table.h"

#include "common/Assertions.h"

// LOOP/END sets the ENDX bit and sets NAX to LSA, and the voice is muted if LOOP is not set
// LOOP seems to only have any effect on the block with LOOP/END set, where it prevents muting the voice
// (the documented requirement that every block in a loop has the LOOP bit set is nonsense according to tests)
// LOOP/START sets LSA to NAX unless LSA was written manually since sound generation started
// (see LoopMode, the method by which this is achieved on the real SPU2 is unknown)
#define XAFLAG_LOOP_END (1ul << 0)
#define XAFLAG_LOOP (1ul << 1)
#define XAFLAG_LOOP_START (1ul << 2)

#if MULTI_ISA_COMPILE_ONCE
// decoded pcm data, used to cache the decoded data so that it needn't be decoded
// multiple times.  Cache chunks are decoded when the mixer requests the blocks, and
// invalided when DMA transfers and memory writes are performed.
PcmCacheEntry pcm_cache_data[pcm_BlockCount];

int g_counter_cache_hits = 0;
int g_counter_cache_misses = 0;
int g_counter_cache_ignores = 0;

namespace
{
	constexpr u32 PROBE_PCM_CAPACITY = 1 << 18;
	SPU2::ProbeMixerSettings s_probe_settings;
	std::array<std::array<s16, 2>, PROBE_PCM_CAPACITY> s_probe_pcm{};
	std::array<SPU2::ProbeMixFrame, PROBE_PCM_CAPACITY> s_probe_mix{};
	u32 s_probe_epoch = 0;
	bool s_probe_mix_trace = false;
	SPU2::ProbeTap s_probe_last_tap = SPU2::ProbeTap::Off;
	SPU2::ProbeStopReason s_probe_stop_reason = SPU2::ProbeStopReason::None;
	bool s_probe_counting_loss = false;
	u32 s_probe_read = 0;
	u32 s_probe_size = 0;
	u32 s_probe_first_tick = 0;
	u32 s_probe_next_tick = 0;
	u32 s_probe_dropped = 0;
	u32 s_probe_fault_tick = 0;
	u64 s_probe_observed_lost_frames = 0;
	std::array<SPU2::ProbeVoiceEvent, 4096> s_probe_events{};
	u32 s_probe_event_count = 0;
	u32 s_probe_event_loss = 0;
	u32 s_probe_reset_count = 0;
} // namespace

SPU2::ProbeMixerSettings SPU2::GetProbeMixerSettings()
{
	return s_probe_settings;
}

void SPU2::SetProbeVoiceMask(u64 mask)
{
	s_probe_settings.voice_mask = mask;
}

void SPU2::SetProbeReverbReturns(u8 mask)
{
	s_probe_settings.reverb_returns = mask;
}

void SPU2::SetProbeInputMask(u8 mask)
{
	s_probe_settings.input_mask = mask;
}

void SPU2::SetProbeTap(ProbeTap tap)
{
	if (tap != ProbeTap::Off)
	{
		s_probe_settings.tap = tap;
		s_probe_last_tap = tap;
		++s_probe_epoch;
		s_probe_mix_trace = (tap == ProbeTap::MixTrace);
		s_probe_read = 0;
		s_probe_size = 0;
		s_probe_first_tick = Cycles + 1;
		s_probe_next_tick = s_probe_first_tick;
		s_probe_dropped = 0;
		s_probe_fault_tick = 0;
		s_probe_observed_lost_frames = 0;
		s_probe_stop_reason = ProbeStopReason::None;
		s_probe_counting_loss = false;
		s_probe_event_count = 0;
		s_probe_event_loss = 0;
		return;
	}

	const bool was_active = (s_probe_settings.tap != ProbeTap::Off);
	s_probe_settings.tap = ProbeTap::Off;
	s_probe_counting_loss = false;
	if (was_active)
		s_probe_stop_reason = ProbeStopReason::Manual;
}

void SPU2::ResetProbe()
{
	const bool interrupted = (s_probe_settings.tap != ProbeTap::Off) || s_probe_counting_loss || (s_probe_size > 0);
	++s_probe_epoch;
	++s_probe_reset_count;
	s_probe_mix_trace = false;
	s_probe_settings = {};
	s_probe_last_tap = ProbeTap::Off;
	s_probe_read = 0;
	s_probe_size = 0;
	s_probe_dropped = 0;
	s_probe_fault_tick = 0;
	s_probe_observed_lost_frames = 0;
	s_probe_counting_loss = false;
	s_probe_stop_reason = interrupted ? ProbeStopReason::Reset : ProbeStopReason::None;
	s_probe_event_count = 0;
	s_probe_event_loss = 0;
	s_probe_first_tick = Cycles + 1;
	s_probe_next_tick = s_probe_first_tick;
}

void SPU2::RecordProbeKeyEvent(u32 core, u32 voice, bool key_on)
{
	if (s_probe_counting_loss)
	{
		++s_probe_event_loss;
		return;
	}
	if (s_probe_settings.tap == ProbeTap::Off &&
		(s_probe_stop_reason == ProbeStopReason::Overflow || s_probe_stop_reason == ProbeStopReason::TickDiscontinuity))
		return;
	if (s_probe_event_count == s_probe_events.size())
	{
		++s_probe_event_loss;
		return;
	}

	const V_Voice& state = Cores[core].Voices[voice];
	s_probe_events[s_probe_event_count++] = {
		Cycles, state.StartA, state.Volume.Left.Value, state.Volume.Right.Value,
		state.Pitch, state.ADSR.regADSR1, state.ADSR.regADSR2,
		static_cast<u8>(core * V_Core::NumVoices + voice), static_cast<u8>(key_on)};
}

std::span<const SPU2::ProbeVoiceEvent> SPU2::GetProbeVoiceEvents()
{
	return std::span(s_probe_events).first(s_probe_event_count);
}

u32 SPU2::GetProbeLostVoiceEvents()
{
	return s_probe_event_loss;
}

u32 SPU2::GetProbeEpoch()
{
	return s_probe_epoch;
}

u32 SPU2::GetProbeResetCount()
{
	return s_probe_reset_count;
}

SPU2::ProbeStatus SPU2::GetProbeStatus()
{
	ProbeStatus status;
	status.active_tap = s_probe_settings.tap;
	status.last_tap = s_probe_last_tap;
	status.stop_reason = s_probe_stop_reason;
	status.flags = static_cast<u8>(
		(s_probe_counting_loss ? PROBE_STATUS_FLAG_COUNTING_LOSS : 0u) |
		(s_probe_mix_trace ? PROBE_STATUS_FLAG_MIX_TRACE : 0u) |
		(s_probe_stop_reason == ProbeStopReason::TickDiscontinuity ? PROBE_STATUS_FLAG_UNOBSERVED_TICK_GAP : 0u));
	status.spu2_epoch = s_probe_epoch;
	status.reset_count = s_probe_reset_count;
	status.fault_count = s_probe_dropped;
	status.buffered_frames = s_probe_size;
	status.capacity_frames = PROBE_PCM_CAPACITY;
	status.first_tick = s_probe_first_tick;
	status.next_tick = s_probe_next_tick;
	status.fault_tick = s_probe_fault_tick;
	status.current_tick = Cycles;
	status.voice_event_count = s_probe_event_count;
	status.lost_voice_events = s_probe_event_loss;
	status.observed_lost_frames = s_probe_observed_lost_frames;
	return status;
}

bool SPU2::IsProbeCountingLoss()
{
	return s_probe_counting_loss;
}

void SPU2::NoteProbeFaultedMixTick()
{
	if (s_probe_counting_loss)
		++s_probe_observed_lost_frames;
}

static bool ReserveProbeFrame(u32& index)
{
	// Stop at the first discontinuity. Allow the client to drain the intact prefix.
	const bool tick_gap = (Cycles != s_probe_next_tick);
	if (tick_gap || s_probe_size == PROBE_PCM_CAPACITY)
	{
		s_probe_stop_reason = tick_gap ? SPU2::ProbeStopReason::TickDiscontinuity : SPU2::ProbeStopReason::Overflow;
		s_probe_fault_tick = Cycles;
		++s_probe_dropped;
		++s_probe_observed_lost_frames; // Includes this first rejected frame.
		s_probe_settings.tap = SPU2::ProbeTap::Off;
		s_probe_counting_loss = true;
		return false;
	}

	index = (s_probe_read + s_probe_size) & (PROBE_PCM_CAPACITY - 1);
	++s_probe_size;
	++s_probe_next_tick;
	return true;
}

void SPU2::PushProbePCM(s16 left, s16 right)
{
	u32 index;
	if (ReserveProbeFrame(index))
		s_probe_pcm[index] = {left, right};
}

u32 SPU2::StartProbeMixTrace()
{
	SetProbeTap(ProbeTap::MixTrace);
	return s_probe_epoch;
}

void SPU2::PushProbeMixTrace(const ProbeMixFrame& frame)
{
	u32 index;
	if (ReserveProbeFrame(index))
		s_probe_mix[index] = frame;
}

bool SPU2::ReadProbeMixTrace(u32 epoch, std::span<ProbeMixFrame> dst, ProbePCMRead& result)
{
	if (epoch != s_probe_epoch || !s_probe_mix_trace)
		return false;

	// A zero-length read stops this epoch without discarding its buffered frames.
	if (dst.empty())
		SetProbeTap(ProbeTap::Off);

	const u32 frames = std::min(static_cast<u32>(dst.size()), s_probe_size);
	result = {s_probe_first_tick, frames, s_probe_dropped};
	for (ProbeMixFrame& frame : dst.first(frames))
	{
		frame = s_probe_mix[s_probe_read];
		s_probe_read = (s_probe_read + 1) & (PROBE_PCM_CAPACITY - 1);
	}
	s_probe_size -= frames;
	s_probe_first_tick += frames;
	return true;
}

SPU2::ProbePCMRead SPU2::ReadProbePCM(s16* dst, u32 frames)
{
	frames = s_probe_mix_trace ? 0 : std::min(frames, s_probe_size);
	const ProbePCMRead result{s_probe_first_tick, frames, s_probe_dropped};
	for (u32 i = 0; i < frames; ++i)
	{
		*dst++ = s_probe_pcm[s_probe_read][0];
		*dst++ = s_probe_pcm[s_probe_read][1];
		s_probe_read = (s_probe_read + 1) & (PROBE_PCM_CAPACITY - 1);
	}
	s_probe_size -= frames;
	s_probe_first_tick += frames;
	return result;
}
#endif

MULTI_ISA_UNSHARED_START

static const s32 tbl_XA_Factor[16][2] =
	{
		{0, 0},
		{60, 0},
		{115, -52},
		{98, -55},
		{122, -60}};

static void __forceinline XA_decode_block(s16* buffer, const s16* block, s32& prev1, s32& prev2)
{
	const s32 header = *block;
	const s32 shift = (header & 0xF) + 16;
	const int id = header >> 4 & 0xF;
	if (id > 4 && SPU2::MsgToConsole())
		SPU2::ConLog("* SPU2: Unknown ADPCM coefficients table id %d\n", id);
	const s32 pred1 = tbl_XA_Factor[id][0];
	const s32 pred2 = tbl_XA_Factor[id][1];

	const s8* blockbytes = (s8*)&block[1];
	const s8* blockend = &blockbytes[13];

	for (; blockbytes <= blockend; ++blockbytes)
	{
		s32 data = ((*blockbytes) << 28) & 0xF0000000;
		s32 pcm = (data >> shift) + (((pred1 * prev1) + (pred2 * prev2) + 32) >> 6);

		pcm = std::clamp<s32>(pcm, -0x8000, 0x7fff);
		*(buffer++) = pcm;

		data = ((*blockbytes) << 24) & 0xF0000000;
		s32 pcm2 = (data >> shift) + (((pred1 * pcm) + (pred2 * prev1) + 32) >> 6);

		pcm2 = std::clamp<s32>(pcm2, -0x8000, 0x7fff);
		*(buffer++) = pcm2;

		prev2 = pcm;
		prev1 = pcm2;
	}
}

static void __forceinline IncrementNextA(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	// Important!  Both cores signal IRQ when an address is read, regardless of
	// which core actually reads the address.

	for (int i = 0; i < 2; i++)
	{
		if (Cores[i].IRQEnable && (vc.NextA == Cores[i].IRQA))
		{
			//if( IsDevBuild )
			//	ConLog(" * SPU2 Core %d: IRQ Requested (IRQA (%05X) passed; voice %d).\n", i, Cores[i].IRQA, thiscore.Index * 24 + voiceidx);

			SetIrqCall(i);
		}
	}

	vc.NextA++;
	vc.NextA &= 0xFFFFF;
}

static __forceinline void GetNextDataBuffered(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	if (vc.SBuffer == nullptr)
	{
		const int cacheIdx = (vc.NextA & 0xFFFF8) / pcm_WordsPerBlock;
		PcmCacheEntry& cacheLine = pcm_cache_data[cacheIdx];
		vc.SBuffer = cacheLine.Sampledata;

		if (cacheLine.Validated && vc.Prev1 == cacheLine.Prev1 && vc.Prev2 == cacheLine.Prev2)
		{
			// Cached block!  Read from the cache directly.
			// Make sure to propagate the prev1/prev2 ADPCM:

			vc.Prev1 = vc.SBuffer[27];
			vc.Prev2 = vc.SBuffer[26];

			//ConLog( "* SPU2: Cache Hit! NextA=0x%x, cacheIdx=0x%x\n", vc.NextA, cacheIdx );

			if (IsDevBuild)
				g_counter_cache_hits++;
		}
		else
		{
			// Only flag the cache if it's a non-dynamic memory range.
			if (vc.NextA >= SPU2_DYN_MEMLINE)
			{
				cacheLine.Validated = true;
				cacheLine.Prev1 = vc.Prev1;
				cacheLine.Prev2 = vc.Prev2;
			}

			if (IsDevBuild)
			{
				if (vc.NextA < SPU2_DYN_MEMLINE)
					g_counter_cache_ignores++;
				else
					g_counter_cache_misses++;
			}


			s16* memptr = GetMemPtr(vc.NextA & 0xFFFF8);
			XA_decode_block(vc.SBuffer, memptr, vc.Prev1, vc.Prev2);
		}
	}

	// Get the sample index for NextA, we have to subtract 1 to ignore the loop header
	int sampleIdx = ((vc.NextA % pcm_WordsPerBlock) - 1) * 4;
	for (int i = 0; i < 4; i++)
	{
		vc.DecodeFifo[(vc.DecPosWrite + i) % 32] = vc.SBuffer[sampleIdx + i];
	}
}

/////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////
//                                                                                     //

static __forceinline s32 ApplyVolume(s32 data, s32 volume)
{
	return (volume * data) >> 15;
}

static __forceinline StereoOut32 ApplyVolume(const StereoOut32& data, const V_VolumeLR& volume)
{
	return StereoOut32(
		ApplyVolume(data.Left, volume.Left),
		ApplyVolume(data.Right, volume.Right));
}

static __forceinline StereoOut32 ApplyVolume(const StereoOut32& data, const V_VolumeSlideLR& volume)
{
	return StereoOut32(
		ApplyVolume(data.Left, volume.Left.Value),
		ApplyVolume(data.Right, volume.Right.Value));
}

static __forceinline void UpdateBlockHeader(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	for (int i = 0; i < 2; i++)
		if (Cores[i].IRQEnable && Cores[i].IRQA == (vc.NextA & 0xFFFF8))
			SetIrqCall(i);

	s16* memptr = GetMemPtr(vc.NextA & 0xFFFF8);
	vc.LoopFlags = *memptr >> 8; // grab loop flags from the upper byte.

	if ((vc.LoopFlags & XAFLAG_LOOP_START) && !vc.LoopMode)
	{
		vc.LoopStartA = vc.NextA & 0xFFFF8;
	}
}

static __forceinline void DecodeSamples(uint coreidx, uint voiceidx)
{
	V_Core& thiscore(Cores[coreidx]);
	V_Voice& vc(thiscore.Voices[voiceidx]);

	// Update the block header on every audio frame
	UpdateBlockHeader(thiscore, voiceidx);

	// When a voice is started at 0 pitch, NAX quickly advances to SSA + 5
	// So that would mean the decode buffer holds around 12 samples
	if (((int)(vc.DecPosWrite - vc.DecPosRead)) > 12) {
		// Sufficient data buffered
		return;
	}

	if (vc.ADSR.Phase > V_ADSR::PHASE_STOPPED)
	{
		GetNextDataBuffered(thiscore, voiceidx);
	}

	vc.DecPosWrite += 4;

	IncrementNextA(thiscore, voiceidx);
	if ((vc.NextA & 7) == 0)
	{
		if (vc.LoopFlags & XAFLAG_LOOP_END)
		{
			thiscore.Regs.ENDX |= (1 << voiceidx);
			vc.NextA = vc.LoopStartA;
			if (!(vc.LoopFlags & XAFLAG_LOOP))
			{
				vc.Stop();

				if (IsDevBuild)
				{
					if (SPU2::MsgVoiceOff())
						SPU2::ConLog("* SPU2: Voice Off by EndPoint: %d \n", voiceidx);
				}
			}
		}

		IncrementNextA(thiscore, voiceidx);
		vc.SBuffer = nullptr;
	}
}

static void __forceinline UpdatePitch(uint coreidx, uint voiceidx)
{
	V_Voice& vc(Cores[coreidx].Voices[voiceidx]);
	s32 pitch;

	// [Air] : re-ordered comparisons: Modulated is much more likely to be zero than voice,
	//   and so the way it was before it's have to check both voice and modulated values
	//   most of the time.  Now it'll just check Modulated and short-circuit past the voice
	//   check (not that it amounts to much, but eh every little bit helps).
	if ((vc.Modulated == 0) || (voiceidx == 0))
		pitch = vc.Pitch;
	else
		pitch = std::clamp((vc.Pitch * (32768 + Cores[coreidx].Voices[voiceidx - 1].OutX)) >> 15, 0, 0x3fff);

	pitch = std::min(pitch, 0x3FFF);
	vc.SP += pitch;
}

static __forceinline void CalculateADSR(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	if (vc.ADSR.Phase == V_ADSR::PHASE_STOPPED)
	{
		vc.ADSR.Value = 0;
		return;
	}

	if (!vc.ADSR.Calculate(thiscore.Index | (voiceidx << 1)))
	{
		if (IsDevBuild)
		{
			if (SPU2::MsgVoiceOff())
				SPU2::ConLog("* SPU2: Voice Off by ADSR: %d \n", voiceidx);
		}
		vc.Stop();
	}

	pxAssume(vc.ADSR.Value >= 0); // ADSR should never be negative...
}

static __forceinline void ConsumeSamples(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	int consumed = vc.SP >> 12;
	vc.SP &= 0xfff;
	vc.DecPosRead += consumed;
}

static __forceinline s32 GetVoiceValues(V_Core& thiscore, uint voiceidx)
{
	V_Voice& vc(thiscore.Voices[voiceidx]);

	int phase = (vc.SP & 0x0ff0) >> 4;
	s32 out = 0;
	out += (interpTable[phase][0] * vc.DecodeFifo[(vc.DecPosRead + 0) % 32]) >> 15;
	out += (interpTable[phase][1] * vc.DecodeFifo[(vc.DecPosRead + 1) % 32]) >> 15;
	out += (interpTable[phase][2] * vc.DecodeFifo[(vc.DecPosRead + 2) % 32]) >> 15;
	out += (interpTable[phase][3] * vc.DecodeFifo[(vc.DecPosRead + 3) % 32]) >> 15;

	return out;
}

// This is Dr. Hell's noise algorithm as implemented in pcsxr
// Supposedly this is 100% accurate
static __forceinline void UpdateNoise(V_Core& thiscore)
{
	static const uint8_t noise_add[64] = {
		1, 0, 0, 1, 0, 1, 1, 0,
		1, 0, 0, 1, 0, 1, 1, 0,
		1, 0, 0, 1, 0, 1, 1, 0,
		1, 0, 0, 1, 0, 1, 1, 0,
		0, 1, 1, 0, 1, 0, 0, 1,
		0, 1, 1, 0, 1, 0, 0, 1,
		0, 1, 1, 0, 1, 0, 0, 1,
		0, 1, 1, 0, 1, 0, 0, 1};

	static const uint16_t noise_freq_add[5] = {
		0, 84, 140, 180, 210};


	u32 level = 0x8000 >> (thiscore.NoiseClk >> 2);
	level <<= 16;

	thiscore.NoiseCnt += 0x10000;

	thiscore.NoiseCnt += noise_freq_add[thiscore.NoiseClk & 3];
	if ((thiscore.NoiseCnt & 0xffff) >= noise_freq_add[4])
	{
		thiscore.NoiseCnt += 0x10000;
		thiscore.NoiseCnt -= noise_freq_add[thiscore.NoiseClk & 3];
	}

	if (thiscore.NoiseCnt >= level)
	{
		while (thiscore.NoiseCnt >= level)
			thiscore.NoiseCnt -= level;

		thiscore.NoiseOut = (thiscore.NoiseOut << 1) | noise_add[(thiscore.NoiseOut >> 10) & 63];
	}
}

static __forceinline s32 GetNoiseValues(V_Core& thiscore)
{
	return (s16)thiscore.NoiseOut;
}

/////////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////
//                                                                                     //

// writes a signed value to the SPU2 ram
// Performs no cache invalidation -- use only for dynamic memory ranges
// of the SPU2 (between 0x0000 and SPU2_DYN_MEMLINE)
static __forceinline void spu2M_WriteFast(u32 addr, s16 value)
{
	// Fixes some of the oldest hangs in pcsx2's history! :p
	for (int i = 0; i < 2; i++)
	{
		if (Cores[i].IRQEnable && Cores[i].IRQA == addr)
		{
			//printf("Core %d special write IRQ Called (IRQ passed). IRQA = %x\n",i,addr);
			SetIrqCall(i);
		}
	}
// throw an assertion if the memory range is invalid:
#ifndef DEBUG_FAST
	pxAssume(addr < SPU2_DYN_MEMLINE);
#endif
	*GetMemPtr(addr) = value;
}


static __forceinline StereoOut32 MixVoice(uint coreidx, uint voiceidx)
{
	V_Core& thiscore(Cores[coreidx]);
	V_Voice& vc(thiscore.Voices[voiceidx]);

	// Most games don't use much volume slide effects.  So only call the UpdateVolume
	// methods when needed by checking the flag outside the method here...
	// (Note: Ys 6 : Ark of Nephistm uses these effects)

	vc.Volume.Update();

	DecodeSamples(coreidx, voiceidx);

	StereoOut32 voiceOut(0, 0);
	s32 Value = 0;

	if (vc.ADSR.Phase > V_ADSR::PHASE_STOPPED)
	{
		if (vc.Noise)
			Value = GetNoiseValues(thiscore);
		else
			Value = GetVoiceValues(thiscore, voiceidx);

		// Update and Apply ADSR  (applies to normal and noise sources)

		CalculateADSR(thiscore, voiceidx);
		Value = ApplyVolume(Value, vc.ADSR.Value);
		vc.OutX = Value;

		if (IsDevBuild)
			DebugCores[coreidx].Voices[voiceidx].displayPeak = std::max(DebugCores[coreidx].Voices[voiceidx].displayPeak, (s32)vc.OutX);

		voiceOut = ApplyVolume(StereoOut32(Value, Value), vc.Volume);
	}

	// SPU2 Note: The spu2 continues to process voices for eternity, always, so we
	// have to run through all the motions of updating the voice regardless of it's
	// audible status.  Otherwise IRQs might not trigger and emulation might fail.

	UpdatePitch(coreidx, voiceidx);

	ConsumeSamples(thiscore, voiceidx);

	// Write-back of raw voice data (post ADSR applied)
	if (voiceidx == 1)
		spu2M_WriteFast(((0 == coreidx) ? 0x400 : 0xc00) + OutPos, Value);
	else if (voiceidx == 3)
		spu2M_WriteFast(((0 == coreidx) ? 0x600 : 0xe00) + OutPos, Value);

	return voiceOut;
}

static __forceinline void MixCoreVoices(VoiceMixSet& dest, const uint coreidx, u64 voice_mask)
{
	V_Core& thiscore(Cores[coreidx]);

	for (uint voiceidx = 0; voiceidx < V_Core::NumVoices; ++voiceidx)
	{
		StereoOut32 VVal(MixVoice(coreidx, voiceidx));

		// Keep modulation, decode, envelopes, and voice RAM writes running.
		if (!(voice_mask & (1ULL << (coreidx * V_Core::NumVoices + voiceidx))))
			continue;

		// Note: Results from MixVoice are ranged at 16 bits.

		dest.Dry.Left += VVal.Left & thiscore.VoiceGates[voiceidx].DryL;
		dest.Dry.Right += VVal.Right & thiscore.VoiceGates[voiceidx].DryR;
		dest.Wet.Left += VVal.Left & thiscore.VoiceGates[voiceidx].WetL;
		dest.Wet.Right += VVal.Right & thiscore.VoiceGates[voiceidx].WetR;
	}
}

static __forceinline StereoOut32 MixCore(const uint coreidx, const VoiceMixSet& inVoices, const StereoOut32& Input,
	const StereoOut32& Ext, bool return_enabled, StereoOut32& wet_return, StereoOut32& dry)
{
	V_Core& thiscore(Cores[coreidx]);

	thiscore.MasterVol.Update();
	UpdateNoise(thiscore);

	// Saturate final result to standard 16 bit range.
	const VoiceMixSet Voices(clamp_mix(inVoices.Dry), clamp_mix(inVoices.Wet));

	// Write Mixed results To Output Area
	spu2M_WriteFast(((0 == thiscore.Index) ? 0x1000 : 0x1800) + OutPos, Voices.Dry.Left);
	spu2M_WriteFast(((0 == thiscore.Index) ? 0x1200 : 0x1A00) + OutPos, Voices.Dry.Right);
	spu2M_WriteFast(((0 == thiscore.Index) ? 0x1400 : 0x1C00) + OutPos, Voices.Wet.Left);
	spu2M_WriteFast(((0 == thiscore.Index) ? 0x1600 : 0x1E00) + OutPos, Voices.Wet.Right);

	// Write mixed results to logfile (if enabled)

#ifdef PCSX2_DEVBUILD
	WaveDump::WriteCore(thiscore.Index, CoreSrc_DryVoiceMix, Voices.Dry);
	WaveDump::WriteCore(thiscore.Index, CoreSrc_WetVoiceMix, Voices.Wet);
#endif

	// Mix in the Input data

	StereoOut32 TD(
		Input.Left & thiscore.DryGate.InpL,
		Input.Right & thiscore.DryGate.InpR);

	// Mix in the Voice data
	TD.Left += Voices.Dry.Left & thiscore.DryGate.SndL;
	TD.Right += Voices.Dry.Right & thiscore.DryGate.SndR;

	// Mix in the External (nothing/core0) data
	TD.Left += Ext.Left & thiscore.DryGate.ExtL;
	TD.Right += Ext.Right & thiscore.DryGate.ExtR;

	// ----------------------------------------------------------------------------
	//    Reverberation Effects Processing
	// ----------------------------------------------------------------------------
	// SPU2 has an FxEnable bit which seems to disable all reverb processing *and*
	// output, but does *not* disable the advancing buffers.  IRQs are not triggered
	// and reverb is rendered silent.
	//
	// Technically we should advance the buffers even when fx are disabled.  However
	// there are two things that make this very unlikely to matter:
	//
	//  1. Any SPU2 app wanting to avoid noise or pops needs to clear the reverb buffers
	//     when adjusting settings anyway; so the read/write positions in the reverb
	//     buffer after FxEnabled is set back to 1 doesn't really matter.
	//
	//  2. Writes to ESA (and possibly EEA) reset the buffer pointers to 0.
	//
	// On the other hand, updating the buffer is cheap and easy, so might as well. ;)

	StereoOut32 TW;

	// Mix Input, Voice, and External data:

	TW.Left = Input.Left & thiscore.WetGate.InpL;
	TW.Right = Input.Right & thiscore.WetGate.InpR;

	TW.Left += Voices.Wet.Left & thiscore.WetGate.SndL;
	TW.Right += Voices.Wet.Right & thiscore.WetGate.SndR;
	TW.Left += Ext.Left & thiscore.WetGate.ExtL;
	TW.Right += Ext.Right & thiscore.WetGate.ExtR;

#ifdef PCSX2_DEVBUILD
	WaveDump::WriteCore(thiscore.Index, CoreSrc_PreReverb, TW);
#endif

	StereoOut32 RV = thiscore.DoReverb(TW);

#ifdef PCSX2_DEVBUILD
	WaveDump::WriteCore(thiscore.Index, CoreSrc_PostReverb, RV);
#endif

	// Mix Dry + Wet
	// (master volume is applied later to the result of both outputs added together).
	dry = TD;
	wet_return = ApplyVolume(RV, thiscore.FxVol);
	return return_enabled ? TD + wet_return : TD;
}

void spu2Mix()
{
	// Note: Playmode 4 is SPDIF, which overrides other inputs.
	StereoOut32 InputData[2] =
		{
			// SPDIF is on Core 0:
			// Fixme:
			// 1. We do not have an AC3 decoder for the bitstream.
			// 2. Games usually provide a normal ADMA stream as well and want to see it getting read!
			/*(PlayMode&4) ? StereoOut32::Empty : */ ApplyVolume(Cores[0].ReadInput(), Cores[0].InpVol),

			// CDDA is on Core 1:
			(PlayMode & 8) ? StereoOut32::Empty : ApplyVolume(Cores[1].ReadInput(), Cores[1].InpVol)};

	// Todo: Replace me with memzero initializer!
	VoiceMixSet VoiceData[2] = {{StereoOut32(), StereoOut32()}, {StereoOut32(), StereoOut32()}}; // mixed voice data for each core.

	const SPU2::ProbeMixerSettings probe = SPU2::GetProbeMixerSettings();

	// Core input streams bypass the voice mixer entirely, so they need their own gate.
	if (!(probe.input_mask & 1))
		InputData[0] = StereoOut32();
	if (!(probe.input_mask & 2))
		InputData[1] = StereoOut32();

#ifdef PCSX2_DEVBUILD
	WaveDump::WriteCore(0, CoreSrc_Input, InputData[0]);
	WaveDump::WriteCore(1, CoreSrc_Input, InputData[1]);
#endif

	MixCoreVoices(VoiceData[0], 0, probe.voice_mask);
	MixCoreVoices(VoiceData[1], 1, probe.voice_mask);

	StereoOut32 dry0, dry1, wet0, wet1;
	StereoOut32 Ext(MixCore(0, VoiceData[0], InputData[0], StereoOut32::Empty, probe.reverb_returns & 1, wet0, dry0));

	if ((PlayMode & 4) || (Cores[0].Mute != 0))
		Ext = StereoOut32::Empty;
	else
	{
		Ext = ApplyVolume(clamp_mix(Ext), Cores[0].MasterVol);
	}

	// Commit Core 0 output to ram before mixing Core 1:
	spu2M_WriteFast(0x800 + OutPos, Ext.Left);
	spu2M_WriteFast(0xA00 + OutPos, Ext.Right);

#ifdef PCSX2_DEVBUILD
	WaveDump::WriteCore(0, CoreSrc_External, Ext);
#endif

	const StereoOut32 core0_feed = Ext;
	Ext = ApplyVolume(Ext, Cores[1].ExtVol);
	StereoOut32 Out(MixCore(1, VoiceData[1], InputData[1], Ext, probe.reverb_returns & 2, wet1, dry1));

	if (PlayMode & 8)
	{
		// Experimental CDDA support
		// The CDDA overrides all other mixer output.  It's a direct feed!

		// Consume the input even when muted so DMA and its IRQs still advance.
		Out = Cores[1].ReadInput_HiFi();
		if (!(probe.input_mask & 2))
			Out = StereoOut32::Empty;
		//WaveLog::WriteCore( 1, "CDDA-32", OutL, OutR );
	}
	else
	{
		Out = ApplyVolume(clamp_mix(Out), Cores[1].MasterVol);
	}

#ifdef PCSX2_DEVBUILD
	// Log final output to wavefile.
	WaveDump::WriteCore(1, CoreSrc_External, Out);
#endif

	if (probe.tap == SPU2::ProbeTap::MixTrace) [[unlikely]]
	{
		SPU2::PushProbeMixTrace({
			clamp_mix(Out.Left), clamp_mix(Out.Right),
			core0_feed.Left, core0_feed.Right,
			dry0.Left, dry0.Right, wet0.Left, wet0.Right,
			dry1.Left, dry1.Right, wet1.Left, wet1.Right,
		});
	}
	else if (probe.tap != SPU2::ProbeTap::Off) [[unlikely]]
	{
		const StereoOut32& sample = probe.tap == SPU2::ProbeTap::Final ? Out :
		                                                                 (probe.tap == SPU2::ProbeTap::Core0Wet ? wet0 : wet1);
		SPU2::PushProbePCM(static_cast<s16>(clamp_mix(sample.Left)), static_cast<s16>(clamp_mix(sample.Right)));
	}
	else if (SPU2::IsProbeCountingLoss()) [[unlikely]]
	{
		SPU2::NoteProbeFaultedMixTick();
	}

	spu2Output(Out);

	// Update AutoDMA output positioning
	OutPos++;
	if (OutPos >= 0x200)
		OutPos = 0;

	if constexpr (IsDevBuild)
	{
		// used to throttle the output rate of cache stat reports
		static int p_cachestat_counter = 0;

		p_cachestat_counter++;
		if (p_cachestat_counter > (48000 * 10))
		{
			p_cachestat_counter = 0;
			if (SPU2::MsgCache())
			{
				SPU2::ConLog(" * SPU2 > CacheStats > Hits: %d  Misses: %d  Ignores: %d\n",
					g_counter_cache_hits,
					g_counter_cache_misses,
					g_counter_cache_ignores);
			}

			g_counter_cache_hits =
				g_counter_cache_misses =
					g_counter_cache_ignores = 0;
		}
	}
}

MULTI_ISA_UNSHARED_END
