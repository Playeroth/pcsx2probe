// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "Achievements.h"
#include "BuildVersion.h"
#include "Common.h"
#include "Counters.h"
#include "DebugTools/Breakpoints.h"
#include "GSDumpReplayer.h"
#include "IopMem.h"
#include "Memory.h"
#include "Host.h"
#include "ImGui/ImGuiOverlays.h"
#include "Elfheader.h"
#include "R3000A.h"
#include "R5900.h"
#include "SaveState.h"
#include "SIO/Pad/Pad.h"
#include "SIO/Sio.h"
#include "SPU2/defs.h"
#include "SPU2/spu2.h"
#include "GS/GSProbeTap.h"
#include "MTGS.h"
#include "common/FileSystem.h"
#include "common/Image.h"
#include "PINE.h"
#include "ProbeEETrace.h"
#include "VMManager.h"
#include "vtlb.h"
#include "common/Error.h"
#include "common/Threading.h"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <cstdio>
#include <cstdlib>
#include <span>
#include <string>
#include <string_view>
#include <sys/types.h>
#include <thread>

#include "fmt/format.h"

#if defined(_WIN32)
#define read_portable(a, b, c) (recv(a, (char*)b, c, 0))
#define write_portable(a, b, c) (send(a, (const char*)b, c, 0))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) != INVALID_SOCKET) \
		{ \
			closesocket((a)); \
			(a) = INVALID_SOCKET; \
		} \
	} while (0)
#include "common/RedtapeWindows.h"
#include <WinSock2.h>
#elif defined(__linux__) || defined(__FreeBSD__)
#define read_portable(a, b, c) (read(a, b, c))
#define write_portable(a, b, c) (send(a, b, c, MSG_NOSIGNAL))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) >= 0) \
		{ \
			close((a)); \
			(a) = -1; \
		} \
	} while (0)
#include <cerrno>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#else
#define read_portable(a, b, c) (read(a, b, c))
#define write_portable(a, b, c) (write(a, b, c))
#define safe_close_portable(a) \
	do \
	{ \
		if ((a) >= 0) \
		{ \
			close((a)); \
			(a) = -1; \
		} \
	} while (0)
#include <cerrno>
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#endif

#define PINE_EMULATOR_NAME "pcsx2"

#ifdef _WIN32

static bool InitializeWinsock()
{
	static bool initialized = false;
	if (initialized)
		return true;

	WSADATA wsa = {};
	if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0)
		return false;

	initialized = true;
	std::atexit([]() { WSACleanup(); });
	return true;
}

#endif

namespace PINEServer
{
	static std::thread s_thread;
	static int s_slot;

#ifdef _WIN32
	// windows claim to have support for AF_UNIX sockets but that is a blatant lie,
	// their SDK won't even run their own examples, so we go on TCP sockets.
	static SOCKET s_sock = INVALID_SOCKET;
	// the message socket used in thread's accept().
	static SOCKET s_msgsock = INVALID_SOCKET;
#else
	// absolute path of the socket. Stored in XDG_RUNTIME_DIR, if unset /tmp
	static std::string s_socket_name;
	static int s_sock = -1;
	// the message socket used in thread's accept().
	static int s_msgsock = -1;
#endif

	// Whether the socket processing thread should stop executing/is stopped.
	static std::atomic_bool s_end{true};

	// Monotonic counter incremented on VM boot, reset, savestate load, and shutdown.
	static std::atomic<u64> s_session_epoch{0};

	static constexpr u32 kMaxWatchSlots = 32;
	static constexpr u32 kWatchRingCapacity = 4096;
	static constexpr u16 kMaxReadWatchEvents = 1024;
	static constexpr u8 kWatchFlagTrigger = 0x01;
	static constexpr u8 kWatchReadPeek = 0x01;
	static constexpr u8 kWatchReadUnfreeze = 0x02;
	static constexpr u16 kWatchEventTriggered = 0x01;
	static constexpr u16 kWatchEventDomainIOP = 0x02;

	struct ProbeWatchSlot
	{
		bool active = false;
		u8 domain = 0; // 0 = EE RAM, 1 = IOP RAM
		u8 width = 4;
		u8 sample_mask = 1; // bit 0 = VSyncEnd, bit 1 = Pad0 poll
		u8 flags = 0; // bit 0 = FLAG_TRIGGER
		u32 offset = 0;
		u32 condition = 0; // 0=ANY_CHANGE, 1=EQUALS, 2=NOT_EQUALS, 3=MASK_SET, 4=MASK_CLEAR
		u32 eff_mask = 0xFFFFFFFFu;
		u32 masked_cmp = 0;
		u16 post_trigger_events = 0;
		u32 last_val = 0;
		bool last_matched = false;
		u64 last_ee_cycles = 0;
		u32 last_spu2_ticks = 0;
		u32 last_vsync_frame = 0;
	};

	struct ProbeWatchEvent
	{
		u64 session_epoch = 0;
		u64 prev_ee_cycles = 0;
		u64 ee_cycles = 0;
		u32 prev_spu2_ticks = 0;
		u32 spu2_ticks = 0;
		u32 prev_vsync_frame = 0;
		u32 vsync_frame = 0;
		u32 pad_poll_seq = 0;
		u8 watch_id = 0;
		u8 sample_point = 0;
		u16 event_flags = 0;
		u32 old_val = 0;
		u32 new_val = 0;
	};

	struct ProbeWatchState
	{
		std::array<ProbeWatchSlot, kMaxWatchSlots> slots{};
		std::array<ProbeWatchEvent, kWatchRingCapacity> ring{};
		u8 active_count = 0;
		u8 ring_state = 0; // 0 = Active, 1 = TriggeredCollectingPost, 2 = Frozen
		u16 post_remaining = 0;
		u32 head = 0;
		u32 count = 0;
		u32 total_hits = 0;
		u32 overwritten_events = 0;
		u32 dropped_events = 0;
		u32 discontinuities = 0;
	};

	static std::atomic_bool s_watch_active{false};
	static std::mutex s_watch_mutex;
	static ProbeWatchState s_watch_state;

	static bool ValidateWatchAddress(u8 domain, u32 address, u8 width, u32& out_offset)
	{
		if (width != 1 && width != 2 && width != 4)
			return false;
		if (address >= 0x20000000u && (address < 0x80000000u || address >= 0xC0000000u))
			return false;
		const u32 offset = address & 0x1FFFFFFFu;
		if ((offset & (width - 1)) != 0)
			return false;
		if (domain == 0)
		{
			const u32 ee_limit = std::min<u32>(0x02000000u, Ps2MemSize::ExposedRam);
			if (offset > ee_limit || width > ee_limit - offset)
				return false;
		}
		else if (domain == 1)
		{
			if (offset > Ps2MemSize::ExposedIopRam || width > Ps2MemSize::ExposedIopRam - offset)
				return false;
		}
		else
		{
			return false;
		}
		out_offset = offset;
		return true;
	}

	static bool ReadWatchMemory(u8 domain, u32 offset, u8 width, u32& out_val)
	{
		out_val = 0;
		if (domain == 0)
		{
			if (!eeMem)
				return false;
			std::memcpy(&out_val, eeMem->Main + offset, width);
			return true;
		}
		if (domain == 1)
		{
			if (!iopMem)
				return false;
			if (width == 1)
				out_val = iopMemRead8(offset);
			else if (width == 2)
				out_val = iopMemRead16(offset);
			else if (width == 4)
				out_val = iopMemRead32(offset);
			else
				return false;
			return true;
		}
		return false;
	}

	static bool EvalWatchCondition(u32 condition, u32 val, u32 eff_mask, u32 masked_cmp)
	{
		const u32 masked_val = val & eff_mask;
		switch (condition)
		{
			case 1: // EQUALS
				return masked_val == masked_cmp;
			case 2: // NOT_EQUALS
				return masked_val != masked_cmp;
			case 3: // MASK_SET
				return (masked_val & masked_cmp) == masked_cmp;
			case 4: // MASK_CLEAR
				return (masked_val & masked_cmp) == 0;
			default:
				return false;
		}
	}

	struct ValidatedRingRamRange
	{
		u32 phys_offset = 0;
		u16 size = 0;
	};

	static constexpr u8 kMaxRingRamRanges = 8;
	static constexpr u16 kMaxRingRamTotalBytes = 256;
	static std::atomic<bool> s_ring_ram_active{false};
	static std::mutex s_ring_ram_mutex;
	static std::vector<ValidatedRingRamRange> s_ring_ram_ranges;
	static u64 s_ring_ram_latest_cycle = 0;
	static std::vector<u8> s_ring_ram_latest_blob;

	struct LastProbeErrorState
	{
		ProbeErrorCode code = ProbeErrorCode::None;
		u8 failed_opcode = 0;
		u64 session_epoch = 0;
		std::string message;
	};
	static std::mutex s_last_error_mutex;
	static LastProbeErrorState s_last_error;

	struct SpeedOverrideState
	{
		bool active = false;
		LimiterModeType mode = LimiterModeType::Nominal;
		float nominal = 1.0f;
		float turbo = 2.0f;
		float slomo = 0.5f;
	};
	static std::mutex s_speed_override_mutex;
	static SpeedOverrideState s_speed_override;

	static std::mutex s_cleanup_mutex;
	static std::shared_ptr<DisconnectCleanupRequest> s_pending_cleanup;
	static std::function<void()> s_cancel_inflight_command;

	static std::mutex s_frame_advance_mutex;
	static std::shared_ptr<FrameAdvanceWaiter> s_active_frame_advance;
	static std::atomic<bool> s_frame_advance_active{false};
	static std::atomic<u64> s_next_frame_advance_id{1};
	static std::atomic<u64> s_vm_control_gen{0};

	static std::string_view ClampUtf8Bytes(std::string_view text, size_t max_bytes)
	{
		if (text.size() <= max_bytes)
			return text;
		size_t end = max_bytes;
		// Back up over any UTF-8 continuation bytes (10xxxxxx) so we never split a codepoint.
		while (end > 0 && (static_cast<u8>(text[end]) & 0xC0) == 0x80)
			--end;
		return text.substr(0, end);
	}

	static void AppendRingRamBytesLocked()
	{
		if (eeMem == nullptr)
			return;
		s_ring_ram_latest_cycle = cpuRegs.cycle;
		for (const ValidatedRingRamRange& r : s_ring_ram_ranges)
		{
			if (r.size == 0)
				continue;
			const u8* src = &eeMem->Main[r.phys_offset];
			s_ring_ram_latest_blob.insert(s_ring_ram_latest_blob.end(), src, src + r.size);
		}
	}

	bool ValidateRingRamRanges(std::span<const RingRamRange> ranges, std::vector<u32>& out_offsets)
	{
		out_offsets.clear();
		if (ranges.size() > kMaxRingRamRanges)
			return false;
		const u32 ee_limit = std::min<u32>(0x02000000u, Ps2MemSize::ExposedRam);
		u32 total_bytes = 0;
		std::vector<u32> offsets;
		offsets.reserve(ranges.size());
		for (const RingRamRange& r : ranges)
		{
			total_bytes += r.size;
			if (total_bytes > kMaxRingRamTotalBytes)
				return false;
			if (r.ee_addr >= 0x20000000u && (r.ee_addr < 0x80000000u || r.ee_addr >= 0xC0000000u))
				return false;
			const u32 offset = r.ee_addr & 0x1FFFFFFFu;
			if (offset > ee_limit || r.size > ee_limit - offset)
				return false;
			offsets.push_back(offset);
		}
		out_offsets = std::move(offsets);
		return true;
	}

	void SnapshotLatestRingRam(u64& out_ee_cycle, std::vector<u8>& out_ram_blob)
	{
		const std::lock_guard lock(s_ring_ram_mutex);
		out_ee_cycle = s_ring_ram_latest_cycle;
		out_ram_blob = s_ring_ram_latest_blob;
	}

	bool ConfigureRingRam(std::span<const RingRamRange> ranges, bool sample_now)
	{
		std::vector<u32> offsets;
		if (!ValidateRingRamRanges(ranges, offsets))
			return false;
		const std::lock_guard lock(s_ring_ram_mutex);
		s_ring_ram_ranges.clear();
		s_ring_ram_ranges.reserve(ranges.size());
		for (size_t i = 0; i < ranges.size(); ++i)
			s_ring_ram_ranges.push_back(ValidatedRingRamRange{offsets[i], ranges[i].size});
		s_ring_ram_latest_cycle = 0;
		s_ring_ram_latest_blob.clear();
		if (sample_now)
			AppendRingRamBytesLocked();
		s_ring_ram_active.store(true, std::memory_order_release);
		return true;
	}

	void ClearRingRamConfig()
	{
		const std::lock_guard lock(s_ring_ram_mutex);
		s_ring_ram_active.store(false, std::memory_order_release);
		s_ring_ram_ranges.clear();
		s_ring_ram_latest_cycle = 0;
		s_ring_ram_latest_blob.clear();
	}

	static void RefreshOrClearRingRamAfterDiscontinuity()
	{
		const std::lock_guard lock(s_ring_ram_mutex);
		s_ring_ram_latest_cycle = 0;
		s_ring_ram_latest_blob.clear();
		if (s_ring_ram_active.load(std::memory_order_acquire) && VMManager::HasValidVM())
			AppendRingRamBytesLocked();
	}

	static constexpr u8 kMaxRamSnapshotSlots = 32;
	static constexpr size_t kMaxActiveRamSnapshots = 16;
	static std::mutex s_ram_snapshots_mutex;
	static std::array<std::shared_ptr<ArchiveEntryList>, kMaxRamSnapshotSlots> s_ram_snapshots;

	static u8 ClearAllRamSnapshots()
	{
		const std::lock_guard lock(s_ram_snapshots_mutex);
		u8 cleared = 0;
		for (auto& slot : s_ram_snapshots)
		{
			if (slot)
			{
				slot.reset();
				++cleared;
			}
		}
		return cleared;
	}

	/**
	 * Maximum memory used by an IPC message request.
	 * Equivalent to 50,000 Write64 requests.
	 */
#define MAX_IPC_SIZE 650000

	/**
	 * Maximum memory used by an IPC message reply (2,000,000 bytes).
	 */
#define MAX_IPC_RETURN_SIZE 2000000

	/**
	 * IPC return buffer.
	 * A preallocated buffer used to store all IPC replies.
	 * to the size of 50.000 MsgWrite64 IPC calls.
	 */
	static std::vector<u8> s_ret_buffer;

	/**
	 * IPC messages buffer.
	 * A preallocated buffer used to store all IPC messages.
	 */
	static std::vector<u8> s_ipc_buffer;

	/**
	 * IPC Command messages opcodes.
	 * A list of possible operations possible by the IPC.
	 * Each one of them is what we call an "opcode" and is the first
	 * byte sent by the IPC to differentiate between commands.
	 */
	enum IPCCommand : unsigned char
	{
		MsgRead8 = 0, /**< Read 8 bit value to memory. */
		MsgRead16 = 1, /**< Read 16 bit value to memory. */
		MsgRead32 = 2, /**< Read 32 bit value to memory. */
		MsgRead64 = 3, /**< Read 64 bit value to memory. */
		MsgWrite8 = 4, /**< Write 8 bit value to memory. */
		MsgWrite16 = 5, /**< Write 16 bit value to memory. */
		MsgWrite32 = 6, /**< Write 32 bit value to memory. */
		MsgWrite64 = 7, /**< Write 64 bit value to memory. */
		MsgVersion = 8, /**< Returns PCSX2 version. */
		MsgSaveState = 9, /**< Saves a savestate. */
		MsgLoadState = 0xA, /**< Loads a savestate. */
		MsgTitle = 0xB, /**< Returns the game title. */
		MsgID = 0xC, /**< Returns the game ID. */
		MsgUUID = 0xD, /**< Returns the game UUID. */
		MsgGameVersion = 0xE, /**< Returns the game verion. */
		MsgStatus = 0xF, /**< Returns the emulator status. */
		MsgUnimplemented = 0xFF /**< Unimplemented IPC message. */
	};

	/**
	 * Emulator status enum.
	 * A list of possible emulator statuses.
	 */
	enum EmuStatus : uint32_t
	{
		Running = 0, /**< Game is running */
		Paused = 1, /**< Game is paused */
		Shutdown = 2 /**< Game is shutdown */
	};

	/**
	 * IPC message buffer.
	 * A list of all needed fields to store an IPC message.
	 */
	struct IPCBuffer
	{
		int size; /**< Size of the buffer. */
		std::vector<u8> buffer; /**< Buffer. */
	};

	/**
	 * IPC result codes.
	 * A list of possible result codes the IPC can send back.
	 * Each one of them is what we call an "opcode" or "tag" and is the
	 * first byte sent by the IPC to differentiate between results.
	 */
	enum IPCResult : unsigned char
	{
		IPC_OK = 0, /**< IPC command successfully completed. */
		IPC_FAIL = 0xFF /**< IPC command failed to complete. */
	};

	// Thread used to relay IPC commands.
	void MainLoop();
	void ClientLoop(bool& used_probe);

	/**
	 * Internal function, Parses an IPC command.
	 * buf: buffer containing the IPC command.
	 * buf_size: size of the buffer announced.
	 * ret_buffer: buffer that will be used to send the reply.
	 * return value: IPCBuffer containing a buffer with the result
	 *               of the command and its size.
	 */
	static IPCBuffer ParseCommand(std::span<u8> buf, std::vector<u8>& ret_buffer, u32 buf_size);

	/**
	 * Formats an IPC buffer
	 * ret_buffer: return buffer to use.
	 * size: size of the IPC buffer.
	 * return value: buffer containing the status code allocated of size
	 */
	static std::vector<u8>& MakeOkIPC(std::vector<u8>& ret_buffer, uint32_t size);
	static std::vector<u8>& MakeFailIPC(std::vector<u8>& ret_buffer, uint32_t size);

	/**
	 * Initializes an open socket for IPC communication.
	 */
	bool AcceptClient();

	/**
	 * Converts a primitive value to bytes in little endian
	 * res_vector: the vector to modify
	 * res: the value to convert
	 * i: where to insert it into the vector
	 * NB: implicitely inlined
	 */
	template <typename T>
	static void ToResultVector(std::vector<u8>& res_vector, T res, int i)
	{
		memcpy(&res_vector[i], (char*)&res, sizeof(T));
	}

	/**
	 * Converts bytes in little endian to a primitive value
	 * span: the span to convert
	 * i: where to load it from the span
	 * return value: the converted value
	 * NB: implicitely inlined
	 */
	template <typename T>
	static T FromSpan(std::span<u8> span, int i)
	{
		return *(T*)(&span[i]);
	}

	/**
	 * Ensures an IPC message isn't too big.
	 * return value: false if checks failed, true otherwise.
	 */
	static inline bool SafetyChecks(u32 command_len, int command_size, u32 reply_len, int reply_size = 0, u32 buf_size = MAX_IPC_SIZE - 1)
	{
		return !((command_len + command_size) > buf_size ||
				 (reply_len + reply_size) >= MAX_IPC_RETURN_SIZE);
	}
} // namespace PINEServer

bool PINEServer::Initialize(int slot)
{
	s_end.store(false, std::memory_order_release);
	s_slot = slot;

#ifdef _WIN32
	if (!InitializeWinsock())
	{
		Console.WriteLn(Color_Red, "PINE: Cannot initialize winsock! Shutting down...");
		Deinitialize();
		return false;
	}

	s_sock = socket(AF_INET, SOCK_STREAM, 0);
	if ((s_sock == INVALID_SOCKET) || slot > 65536)
	{
		Console.WriteLn(Color_Red, "PINE: Cannot open socket! Shutting down...");
		Deinitialize();
		return false;
	}

	sockaddr_in server = {};
	server.sin_family = AF_INET;
	server.sin_addr.s_addr = htonl(INADDR_LOOPBACK); // localhost only
	server.sin_port = htons(slot);

	if (bind(s_sock, (struct sockaddr*)&server, sizeof(server)) == SOCKET_ERROR)
	{
		Console.WriteLn(Color_Red, "PINE: Error while binding to socket! Shutting down...");
		Deinitialize();
		return false;
	}

#else
	char* runtime_dir = nullptr;
#ifdef __APPLE__
	runtime_dir = std::getenv("TMPDIR");
#else
	runtime_dir = std::getenv("XDG_RUNTIME_DIR");
#endif
	// fallback in case macOS or other OSes don't implement the XDG base
	// spec
	if (runtime_dir == nullptr)
		s_socket_name = "/tmp/" PINE_EMULATOR_NAME ".sock";
	else
	{
		s_socket_name = runtime_dir;
		s_socket_name += "/" PINE_EMULATOR_NAME ".sock";
	}

	if (slot != PINE_DEFAULT_SLOT)
		s_socket_name += "." + std::to_string(slot);

	struct sockaddr_un server;

	s_sock = socket(AF_UNIX, SOCK_STREAM, 0);
	if (s_sock < 0)
	{
		Console.WriteLn(Color_Red, "PINE: Cannot open socket! Shutting down...");
		Deinitialize();
		return false;
	}
	server.sun_family = AF_UNIX;
	StringUtil::Strlcpy(server.sun_path, s_socket_name, sizeof(server.sun_path));

	// we unlink the socket so that when releasing this thread the socket gets
	// freed even if we didn't close correctly the loop
	unlink(s_socket_name.c_str());
	if (bind(s_sock, (struct sockaddr*)&server, sizeof(struct sockaddr_un)))
	{
		Console.WriteLn(Color_Red, "PINE: Error while binding to socket! Shutting down...");
		Deinitialize();
		return false;
	}
#endif

	// maximum queue of 4096 commands before refusing, approximated to the
	// nearest legal value. We do not use SOMAXCONN as windows have this idea
	// that a "reasonable" value is 5, which is not.
	if (listen(s_sock, 4096))
	{
		Console.WriteLn(Color_Red, "PINE: Cannot listen for connections! Shutting down...");
		Deinitialize();
		return false;
	}

	// we allocate once buffers to not have to do mallocs for each IPC
	// request, as malloc is expansive when we optimize for µs.
	s_ret_buffer.resize(MAX_IPC_RETURN_SIZE);
	s_ipc_buffer.resize(MAX_IPC_SIZE);

	// we start the thread
	s_thread = std::thread(&PINEServer::MainLoop);

	return true;
}

bool PINEServer::IsInitialized()
{
	return !s_end.load(std::memory_order_acquire);
}

int PINEServer::GetSlot()
{
	return s_slot;
}

u64 PINEServer::BumpSessionEpoch()
{
	return s_session_epoch.fetch_add(1, std::memory_order_acq_rel) + 1;
}

u64 PINEServer::GetSessionEpoch()
{
	return s_session_epoch.load(std::memory_order_acquire);
}

void PINEServer::PollProbeWatches(u8 sample_point)
{
	if (sample_point == 1 && s_ring_ram_active.load(std::memory_order_acquire))
	{
		const std::lock_guard lock(s_ring_ram_mutex);
		s_ring_ram_latest_cycle = 0;
		s_ring_ram_latest_blob.clear();
		AppendRingRamBytesLocked();
	}

	if (!s_watch_active.load(std::memory_order_acquire))
		return;

	const std::lock_guard lock(s_watch_mutex);
	if (s_watch_state.active_count == 0)
		return;

	const u64 cur_epoch = GetSessionEpoch();
	const u64 cur_ee = cpuRegs.cycle;
	const u32 cur_spu2 = Cycles;
	const u32 cur_vsync = static_cast<u32>(g_FrameCount);
	const u32 cur_pad = static_cast<u32>(Pad::GetProbePadCompletedPolls(0));

	for (u32 i = 0; i < kMaxWatchSlots; ++i)
	{
		ProbeWatchSlot& slot = s_watch_state.slots[i];
		if (!slot.active || (slot.sample_mask & sample_point) == 0)
			continue;

		u32 cur_val = 0;
		if (!ReadWatchMemory(slot.domain, slot.offset, slot.width, cur_val))
			continue;

		bool cur_matched = false;
		bool fired = false;
		if (slot.condition == 0)
		{
			fired = ((cur_val & slot.eff_mask) != (slot.last_val & slot.eff_mask));
		}
		else
		{
			cur_matched = EvalWatchCondition(slot.condition, cur_val, slot.eff_mask, slot.masked_cmp);
			fired = (!slot.last_matched && cur_matched);
		}

		if (fired)
		{
			++s_watch_state.total_hits;
			if (s_watch_state.ring_state == 2)
			{
				++s_watch_state.dropped_events;
			}
			else
			{
				ProbeWatchEvent ev;
				ev.session_epoch = cur_epoch;
				ev.prev_ee_cycles = slot.last_ee_cycles;
				ev.ee_cycles = cur_ee;
				ev.prev_spu2_ticks = slot.last_spu2_ticks;
				ev.spu2_ticks = cur_spu2;
				ev.prev_vsync_frame = slot.last_vsync_frame;
				ev.vsync_frame = cur_vsync;
				ev.pad_poll_seq = cur_pad;
				ev.watch_id = static_cast<u8>(i);
				ev.sample_point = sample_point;
				ev.event_flags = (slot.domain == 1) ? kWatchEventDomainIOP : 0;
				ev.old_val = slot.last_val;
				ev.new_val = cur_val;

				if (s_watch_state.ring_state == 0 && (slot.flags & kWatchFlagTrigger) != 0)
				{
					ev.event_flags |= kWatchEventTriggered;
					if (slot.post_trigger_events == 0)
					{
						s_watch_state.ring_state = 2;
						s_watch_state.post_remaining = 0;
					}
					else
					{
						s_watch_state.ring_state = 1;
						s_watch_state.post_remaining = slot.post_trigger_events;
					}
				}
				else if (s_watch_state.ring_state == 1)
				{
					if (s_watch_state.post_remaining > 0)
						--s_watch_state.post_remaining;
					if (s_watch_state.post_remaining == 0)
						s_watch_state.ring_state = 2;
				}

				const u32 write_idx = (s_watch_state.head + s_watch_state.count) % kWatchRingCapacity;
				s_watch_state.ring[write_idx] = ev;
				if (s_watch_state.count == kWatchRingCapacity)
				{
					s_watch_state.head = (s_watch_state.head + 1) % kWatchRingCapacity;
					++s_watch_state.overwritten_events;
				}
				else
				{
					++s_watch_state.count;
				}
			}
		}

		slot.last_val = cur_val;
		slot.last_matched = cur_matched;
		slot.last_ee_cycles = cur_ee;
		slot.last_spu2_ticks = cur_spu2;
		slot.last_vsync_frame = cur_vsync;
	}
}

void PINEServer::NotifyProbeWatchDiscontinuity()
{
	{
		const std::lock_guard lock(s_watch_mutex);
		for (ProbeWatchSlot& slot : s_watch_state.slots)
			slot.active = false;
		s_watch_state.active_count = 0;
		s_watch_active.store(false, std::memory_order_release);
		++s_watch_state.discontinuities;
	}
	ProbeEETrace::NotifyDiscontinuity();
	GSProbeTap::OnStateDiscontinuity();
	RefreshOrClearRingRamAfterDiscontinuity();
	VMManager::CancelFrameAdvance();
	InterruptFrameAdvance("FrameAdvance interrupted by state discontinuity.", ProbeErrorCode::CorruptOrInvalidState);
}

void PINEServer::NotifyVMShutdown()
{
	ResetProbeWatches(true);
	GSProbeTap::OnStateDiscontinuity();
	ClearRingRamConfig();
	Pad::ResetAllProbePadStateOnDiscontinuity();
	VMManager::CancelFrameAdvance();
	InterruptFrameAdvance("Virtual machine shut down during FrameAdvance.", ProbeErrorCode::VmNotRunning);
}

void PINEServer::ResetProbeWatches(bool disarm_all)
{
	const std::lock_guard lock(s_watch_mutex);
	s_watch_state.head = 0;
	s_watch_state.count = 0;
	s_watch_state.total_hits = 0;
	s_watch_state.overwritten_events = 0;
	s_watch_state.dropped_events = 0;
	s_watch_state.discontinuities = 0;
	s_watch_state.ring_state = 0;
	s_watch_state.post_remaining = 0;
	if (disarm_all)
	{
		for (ProbeWatchSlot& slot : s_watch_state.slots)
			slot = {};
		s_watch_state.active_count = 0;
		s_watch_active.store(false, std::memory_order_release);
	}
	else if (VMManager::HasValidVM())
	{
		const u64 cur_ee = cpuRegs.cycle;
		const u32 cur_spu2 = Cycles;
		const u32 cur_vsync = static_cast<u32>(g_FrameCount);
		for (ProbeWatchSlot& slot : s_watch_state.slots)
		{
			if (!slot.active)
				continue;
			u32 val = 0;
			if (ReadWatchMemory(slot.domain, slot.offset, slot.width, val))
			{
				slot.last_val = val;
				slot.last_matched = (slot.condition == 0)
					? false
					: EvalWatchCondition(slot.condition, val, slot.eff_mask, slot.masked_cmp);
			}
			slot.last_ee_cycles = cur_ee;
			slot.last_spu2_ticks = cur_spu2;
			slot.last_vsync_frame = cur_vsync;
		}
	}
}

std::vector<u8>& PINEServer::MakeOkIPC(std::vector<u8>& ret_buffer, uint32_t size = 5)
{
	ToResultVector<uint32_t>(ret_buffer, size, 0);
	ret_buffer[4] = IPC_OK;
	return ret_buffer;
}

std::vector<u8>& PINEServer::MakeFailIPC(std::vector<u8>& ret_buffer, uint32_t size = 5)
{
	ToResultVector<uint32_t>(ret_buffer, size, 0);
	ret_buffer[4] = IPC_FAIL;
	return ret_buffer;
}

bool PINEServer::AcceptClient()
{
	s_msgsock = accept(s_sock, 0, 0);
	if (s_msgsock < 0)
	{
		// everything else is non recoverable in our scope
		// we also mark as recoverable socket errors where it would block a
		// non blocking socket, even though our socket is blocking, in case
		// we ever have to implement a non blocking socket.
#ifdef _WIN32
		const int errno_w = WSAGetLastError();
		if (!(errno_w == WSAECONNRESET || errno_w == WSAEINTR || errno_w == WSAEINPROGRESS || errno_w == WSAEMFILE || errno_w == WSAEWOULDBLOCK) && s_sock != INVALID_SOCKET)
			Console.Error("PINE: accept() returned error %d", errno_w);
#else
		if (!(errno == ECONNABORTED || errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) && s_sock >= 0)
			Console.Error("PINE: accept() returned error %d", errno);
#endif

		return false;
	}

#ifdef __APPLE__
	int nosigpipe = 1;
	setsockopt(s_msgsock, SOL_SOCKET, SO_NOSIGPIPE, &nosigpipe, sizeof(nosigpipe));
#endif

	// Gross C-style cast, but SOCKET is a handle on Windows.
	Console.WriteLn("PINE: New client with FD %d connected.", (int)s_msgsock);
	return true;
}

namespace PINEServer
{
	template <typename T>
	static T ReadProbeValue(std::span<const u8> bytes, size_t offset = 0)
	{
		T value;
		std::memcpy(&value, bytes.data() + offset, sizeof(value));
		return value;
	}

	template <typename T>
	static void AppendProbeValue(std::vector<u8>& reply, T value)
	{
		const size_t offset = reply.size();
		reply.resize(offset + sizeof(value));
		std::memcpy(reply.data() + offset, &value, sizeof(value));
	}

	static void AppendProbeBytes(std::vector<u8>& reply, const void* data, size_t size)
	{
		if (size == 0)
			return;
		const size_t offset = reply.size();
		reply.resize(offset + size);
		std::memcpy(reply.data() + offset, data, size);
	}

	static void AppendReverbState(std::vector<u8>& reply, const V_Reverb& rv)
	{
		for (const u32 value : {rv.APF1_SIZE, rv.APF2_SIZE, rv.SAME_L_SRC, rv.SAME_R_SRC, rv.DIFF_L_SRC,
				 rv.DIFF_R_SRC, rv.SAME_L_DST, rv.SAME_R_DST, rv.DIFF_L_DST, rv.DIFF_R_DST, rv.COMB1_L_SRC,
				 rv.COMB1_R_SRC, rv.COMB2_L_SRC, rv.COMB2_R_SRC, rv.COMB3_L_SRC, rv.COMB3_R_SRC, rv.COMB4_L_SRC,
				 rv.COMB4_R_SRC, rv.APF1_L_DST, rv.APF1_R_DST, rv.APF2_L_DST, rv.APF2_R_DST})
			AppendProbeValue(reply, value);
		for (const s16 value : {rv.IN_COEF_L, rv.IN_COEF_R, rv.APF1_VOL, rv.APF2_VOL, rv.IIR_VOL, rv.WALL_VOL,
				 rv.COMB1_VOL, rv.COMB2_VOL, rv.COMB3_VOL, rv.COMB4_VOL})
			AppendProbeValue(reply, value);
	}

	static void AppendSPU2Snapshot(std::vector<u8>& reply)
	{
		const SPU2::ProbeMixerSettings probe = SPU2::GetProbeMixerSettings();
		AppendProbeValue<u16>(reply, 1); // Wire layout version.
		AppendProbeValue<u32>(reply, SPU2::GetConsoleSampleRate());
		AppendProbeValue<u32>(reply, g_FrameCount);
		AppendProbeValue(reply, Cycles);
		AppendProbeValue(reply, probe.voice_mask);
		AppendProbeValue(reply, probe.reverb_returns);
		AppendProbeValue(reply, static_cast<u8>(probe.tap));
		for (const V_Core& core : Cores)
		{
			for (const u32 value : {core.KeyOn, core.KeyOff, core.Regs.VMIXL, core.Regs.VMIXR, core.Regs.VMIXEL,
					 core.Regs.VMIXER, core.Regs.ENDX, core.EffectsStartA, core.EffectsEndA, core.RevbSampleBufPos})
				AppendProbeValue(reply, value);
			AppendProbeValue(reply, core.Regs.ATTR);
			AppendProbeValue(reply, core.Regs.MMIX);
			AppendProbeValue<u8>(reply, core.FxEnable);
			AppendProbeValue<u8>(reply, core.Mute);
			for (const s32 value : {core.FxVol.Left, core.FxVol.Right, core.MasterVol.Left.Value,
					 core.MasterVol.Right.Value, core.InpVol.Left, core.InpVol.Right, core.ExtVol.Left, core.ExtVol.Right})
				AppendProbeValue(reply, value);
			AppendReverbState(reply, core.Revb);

			for (u32 i = 0; i < V_Core::NumVoices; i++)
			{
				const V_Voice& voice = core.Voices[i];
				const V_VoiceGates& gates = core.VoiceGates[i];
				for (const u32 value : {voice.StartA, voice.LoopStartA, voice.NextA, voice.ADSR.Counter})
					AppendProbeValue(reply, value);
				for (const s32 value : {voice.Volume.Left.Value, voice.Volume.Right.Value, voice.ADSR.Value, voice.SP, voice.OutX})
					AppendProbeValue(reply, value);
				for (const u16 value : {voice.Pitch, voice.ADSR.regADSR1, voice.ADSR.regADSR2, voice.Volume.Left.Reg_VOL,
						 voice.Volume.Right.Reg_VOL})
					AppendProbeValue(reply, value);
				AppendProbeValue(reply, voice.ADSR.Phase);
				AppendProbeValue<u8>(reply, (gates.DryL != 0) | ((gates.DryR != 0) << 1) |
												((gates.WetL != 0) << 2) | ((gates.WetR != 0) << 3));
				AppendProbeValue<u8>(reply, static_cast<u8>(voice.Noise) | (voice.Modulated << 1));
			}
		}
	}

	static bool ExecuteProbeCommand(std::span<const u8> command, std::vector<u8>& reply, ProbeErrorCode& out_err, std::string& out_msg)
	{
		out_err = ProbeErrorCode::InvalidArg;
		out_msg.clear();
		if (!VMManager::HasValidVM())
		{
			out_err = ProbeErrorCode::VmNotRunning;
			out_msg = "Virtual machine is not running.";
			return false;
		}

		const auto op = static_cast<ProbeOpcode>(command.front());
		const auto args = command.subspan(1);
		const bool tracing = SPU2::GetProbeMixerSettings().tap == SPU2::ProbeTap::MixTrace;
		switch (op)
		{
			case ProbeOpcode::ReadIOP32:
			case ProbeOpcode::WriteIOP32:
			{
				if (args.size() != (op == ProbeOpcode::ReadIOP32 ? 4 : 8))
					return false;
				const u32 address = ReadProbeValue<u32>(args);
				const u32 offset = address & 0x1fffffff;
				// Physical RAM and its KSEG0/KSEG1 aliases; exclude device registers.
				if ((address & 3) || offset >= Ps2MemSize::ExposedIopRam ||
					(address >= 0x20000000 && (address < 0x80000000 || address >= 0xc0000000)))
					return false;
				if (op == ProbeOpcode::ReadIOP32)
					AppendProbeValue(reply, iopMemRead32(offset));
				else
				{
					const u32 value = ReadProbeValue<u32>(args, 4);
					if (!iopMemSafeWriteBytes(offset, &value, sizeof(value)))
						return false;
					u32 clear_start = 0;
					u32 clear_dwords = 0;
					ComputeWriteIOPCodeClearRange(offset, clear_start, clear_dwords);
					psxCpu->Clear(clear_start, clear_dwords);
				}
				return true;
			}
			case ProbeOpcode::SPU2Snapshot:
				if (!args.empty())
					return false;
				AppendSPU2Snapshot(reply);
				return true;
			case ProbeOpcode::SetVoiceMask:
			{
				if (tracing || args.size() != 8)
					return false;
				const u64 mask = ReadProbeValue<u64>(args);
				if (mask & ~SPU2::PROBE_ALL_VOICES)
					return false;
				SPU2::SetProbeVoiceMask(mask);
				return true;
			}
			case ProbeOpcode::SetPCMTap:
				if (tracing || args.size() != 1 || args.front() > static_cast<u8>(SPU2::ProbeTap::Core1Wet))
					return false;
				SPU2::SetProbeTap(static_cast<SPU2::ProbeTap>(args.front()));
				return true;
			case ProbeOpcode::ReadPCM:
			{
				if (args.size() != 4)
					return false;
				const u32 count = ReadProbeValue<u32>(args);
				if (!count || count > 4096)
					return false;
				std::array<s16, 4096 * 2> pcm;
				const SPU2::ProbePCMRead result = SPU2::ReadProbePCM(pcm.data(), count);
				AppendProbeValue(reply, result.first_tick);
				AppendProbeValue(reply, result.frames);
				AppendProbeValue(reply, result.dropped);
				const size_t pos = reply.size();
				const size_t size = result.frames * 2 * sizeof(s16);
				reply.resize(pos + size);
				std::memcpy(reply.data() + pos, pcm.data(), size);
				return true;
			}
			case ProbeOpcode::SetReverbReturns:
				if (tracing || args.size() != 1 || args.front() > 3)
					return false;
				SPU2::SetProbeReverbReturns(args.front());
				return true;
			case ProbeOpcode::SetInputMask:
				if (args.empty())
				{
					AppendProbeValue(reply, SPU2::GetProbeMixerSettings().input_mask);
					return true;
				}
				if (tracing || args.size() != 1 || args.front() > 3)
					return false;
				SPU2::SetProbeInputMask(args.front());
				return true;
			case ProbeOpcode::ReadVoiceEvents:
			{
				if (!args.empty())
					return false;
				const auto events = SPU2::GetProbeVoiceEvents();
				reply.reserve(reply.size() + 8 + events.size() * 24);
				AppendProbeValue<u32>(reply, static_cast<u32>(events.size()));
				AppendProbeValue(reply, SPU2::GetProbeLostVoiceEvents());
				for (const SPU2::ProbeVoiceEvent& event : events)
				{
					AppendProbeValue(reply, event.tick);
					AppendProbeValue(reply, event.ssa);
					AppendProbeValue(reply, event.gain_left);
					AppendProbeValue(reply, event.gain_right);
					AppendProbeValue(reply, event.pitch);
					AppendProbeValue(reply, event.adsr1);
					AppendProbeValue(reply, event.adsr2);
					AppendProbeValue(reply, event.id);
					AppendProbeValue(reply, event.key_on);
				}
				return true;
			}
			case ProbeOpcode::StartMixTrace:
			{
				const SPU2::ProbeMixerSettings settings = SPU2::GetProbeMixerSettings();
				if (args.size() != 4 && args.size() != 5)
				{
					out_msg = "StartMixTrace requires 4 or 5 argument bytes.";
					return false;
				}
				const u8 expected_input_mask = args.size() == 5 ? args[4] : 3;
				if (settings.tap != SPU2::ProbeTap::Off)
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "StartMixTrace requires active SPU2 tap to be Off.";
					return false;
				}
				if (settings.input_mask != expected_input_mask ||
					settings.voice_mask != SPU2::PROBE_ALL_VOICES || settings.reverb_returns != 3)
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "StartMixTrace requires default voice mask, reverb returns, and matching input mask.";
					return false;
				}
				if (ReadProbeValue<u32>(args) != VMManager::GetCurrentCRC())
				{
					out_err = ProbeErrorCode::CorruptOrInvalidState;
					out_msg = "StartMixTrace CRC does not match currently running executable.";
					return false;
				}
				AppendProbeValue<u32>(reply, 1); // Mix schema version.
				AppendProbeValue(reply, SPU2::StartProbeMixTrace());
				AppendProbeValue(reply, SPU2::GetConsoleSampleRate());
				return true;
			}
			case ProbeOpcode::ReadMixTrace:
			{
				if (args.size() != 8)
					return false;
				const u32 epoch = ReadProbeValue<u32>(args);
				const u32 count = ReadProbeValue<u32>(args, 4);
				if (count > 2048)
					return false;
				std::array<SPU2::ProbeMixFrame, 2048> frames;
				SPU2::ProbePCMRead result;
				if (!SPU2::ReadProbeMixTrace(epoch, std::span(frames).first(count), result))
					return false;
				reply.reserve(reply.size() + 16 + static_cast<size_t>(result.frames) * 48);
				AppendProbeValue(reply, epoch);
				AppendProbeValue(reply, result.first_tick);
				AppendProbeValue(reply, result.frames);
				AppendProbeValue(reply, result.dropped);
				for (const auto& frame : std::span(frames).first(result.frames))
					for (s32 sample : frame)
						AppendProbeValue(reply, sample);
				return true;
			}
			case ProbeOpcode::ReadSPU2RAM:
			{
				if (args.size() != 8)
					return false;
				const u32 address = ReadProbeValue<u32>(args);
				const u32 words = ReadProbeValue<u32>(args, 4);
				if (address >= 0x100000 || !words || words > 32768 || words > 0x100000 - address)
					return false;
				const size_t pos = reply.size();
				const size_t bytes = words * sizeof(s16);
				reply.resize(pos + bytes);
				std::memcpy(reply.data() + pos, GetMemPtr(address), bytes);
				return true;
			}
			case ProbeOpcode::SetPadOverride:
			{
				if (args.size() != 20)
				{
					out_msg = "SetPadOverride requires 20 argument bytes.";
					return false;
				}
				const u8 port = args[0];
				const u8 mode = args[1];
				const u16 buttons_active_low = ReadProbeValue<u16>(args, 2);
				const u8 rx = args[4];
				const u8 ry = args[5];
				const u8 lx = args[6];
				const u8 ly = args[7];
				const u32 start_offset = ReadProbeValue<u32>(args, 8);
				const u32 duration_polls = ReadProbeValue<u32>(args, 12);
				const u32 run_id = ReadProbeValue<u32>(args, 16);
				Pad::ProbePadScheduleResult result = {};
				if (!Pad::SetProbePadOverride(port, mode, buttons_active_low, rx, ry, lx, ly,
						start_offset, duration_polls, run_id, result, &out_msg))
					return false;
				AppendProbeValue(reply, result.anchor_poll);
				AppendProbeValue(reply, result.start_poll);
				AppendProbeValue(reply, result.end_poll);
				AppendProbeValue(reply, result.vsync_count);
				return true;
			}
			case ProbeOpcode::ReadPadEvents:
			{
				if (args.size() != 1)
					return false;
				Pad::ProbePadEventsResult result = {};
				if (!Pad::ReadProbePadEvents(args[0], result))
					return false;
				AppendProbeValue(reply, result.current_completed_polls);
				AppendProbeValue(reply, result.current_vsync_count);
				AppendProbeValue<u32>(reply, static_cast<u32>(result.events.size()));
				AppendProbeValue(reply, result.dropped);
				for (const Pad::ProbePadEvent& ev : result.events)
				{
					AppendProbeValue(reply, ev.poll_index);
					AppendProbeValue(reply, ev.vsync_count);
					AppendProbeValue(reply, ev.run_id);
					AppendProbeValue(reply, ev.buttons_active_low);
					AppendProbeValue(reply, ev.rx);
					AppendProbeValue(reply, ev.ry);
					AppendProbeValue(reply, ev.lx);
					AppendProbeValue(reply, ev.ly);
					AppendProbeValue(reply, ev.state);
					AppendProbeValue(reply, ev.pad_mode);
					AppendProbeValue(reply, ev.l1_pressure);
					AppendProbeValue(reply, ev.l1_pressure_sent);
				}
				return true;
			}
			case ProbeOpcode::WriteEECode32:
			{
				if (args.size() != 8)
				{
					out_msg = "WriteEECode32 requires 8 argument bytes.";
					return false;
				}
				const u32 address = ReadProbeValue<u32>(args);
				if ((address & 3) != 0)
				{
					out_msg = "WriteEECode32 address must be 4-byte aligned.";
					return false;
				}
				const u32 value = ReadProbeValue<u32>(args, 4);
				if (!vtlb_ramWrite<mem32_t>(address, value))
				{
					out_msg = "WriteEECode32 address is not writable EE RAM.";
					return false;
				}
				if (Cpu)
				{
					u32 clear_start = 0;
					u32 clear_dwords = 0;
					ComputeWriteEECodeClearRange(address, clear_start, clear_dwords);
					Cpu->Clear(clear_start, clear_dwords);
				}
				return true;
			}
			case ProbeOpcode::SetPadSchedule:
			{
				if (args.size() < 12)
				{
					out_msg = "SetPadSchedule requires at least 12 argument bytes.";
					return false;
				}
				const u8 port = args[0];
				const u8 mode = args[1];
				const u32 tick_ee_addr = ReadProbeValue<u32>(args, 2);
				const u32 run_id = ReadProbeValue<u32>(args, 6);
				const u16 seg_count = ReadProbeValue<u16>(args, 10);
				if (seg_count > 64 || args.size() != 12 + static_cast<size_t>(seg_count) * 10)
				{
					out_msg = "Invalid SetPadSchedule segment count or payload length.";
					return false;
				}
				std::vector<Pad::ProbePadScheduleSegment> segments;
				segments.reserve(seg_count);
				for (u16 i = 0; i < seg_count; ++i)
				{
					const size_t off = 12 + static_cast<size_t>(i) * 10;
					segments.push_back(Pad::ProbePadScheduleSegment{
						ReadProbeValue<u32>(args, off),
						ReadProbeValue<u16>(args, off + 4),
						args[off + 6],
						args[off + 7],
						args[off + 8],
						args[off + 9],
					});
				}
				Pad::ProbePadTickScheduleResult result = {};
				if (!Pad::SetProbePadSchedule(port, mode, tick_ee_addr, run_id, segments, result, &out_msg))
					return false;
				AppendProbeValue(reply, result.active);
				AppendProbeValue(reply, result.anchor_tick);
				AppendProbeValue(reply, result.tick_index);
				AppendProbeValue(reply, result.total_ticks);
				AppendProbeValue(reply, result.run_id);
				AppendProbeValue(reply, result.vsync_count);
				return true;
			}
			case ProbeOpcode::ReadPadScheduleStatus:
			{
				if (args.size() != 1)
				{
					out_msg = "ReadPadScheduleStatus requires 1 argument byte.";
					return false;
				}
				Pad::ProbePadTickScheduleResult result = {};
				if (!Pad::ReadProbePadScheduleStatus(args[0], result, &out_msg))
					return false;
				AppendProbeValue(reply, result.active);
				AppendProbeValue(reply, result.anchor_tick);
				AppendProbeValue(reply, result.tick_index);
				AppendProbeValue(reply, result.total_ticks);
				AppendProbeValue(reply, result.run_id);
				AppendProbeValue(reply, result.vsync_count);
				return true;
			}
			case ProbeOpcode::SetGSPrimTap:
			{
				if (args.size() != 5)
				{
					out_msg = "SetGSPrimTap requires 5 argument bytes.";
					return false;
				}
				const bool enable = (args[0] != 0);
				const u8 prim_mask = args[1];
				const u8 flags = args[2];
				const u16 max_prims = ReadProbeValue<u16>(args, 3);
				const u32 frame_seq = GSProbeTap::SetConfig(enable, prim_mask, flags, max_prims);
				if (!enable)
					ClearRingRamConfig();
				AppendProbeValue<u8>(reply, enable ? 1 : 0);
				AppendProbeValue(reply, frame_seq);
				return true;
			}
			case ProbeOpcode::ReadGSPrimFrame:
			{
				if (!args.empty())
				{
					out_msg = "ReadGSPrimFrame takes no arguments.";
					return false;
				}
				return BuildGSPrimFrameReply(reply, out_err, out_msg);
			}
			case ProbeOpcode::CaptureGSFrame:
			{
				out_err = ProbeErrorCode::InternalError;
				out_msg = "CaptureGSFrame must be dispatched via ParseProbeCommand.";
				return false;
			}
			case ProbeOpcode::SetPaused:
			{
				if (args.size() != 1)
				{
					out_msg = "SetPaused requires 1 argument byte.";
					return false;
				}
				if (!VMManager::HasValidVM())
				{
					out_err = ProbeErrorCode::VmNotRunning;
					out_msg = "Virtual machine is not running.";
					return false;
				}
				const bool want_paused = (args[0] != 0);
				const VMState before = VMManager::GetState();
				if (before != VMState::Running && before != VMState::Paused)
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "VM is not in a pauseable state.";
					return false;
				}
				BumpVmControlGen();
				const bool was_paused = (before == VMState::Paused);
				if (was_paused != want_paused)
					VMManager::SetPaused(want_paused);
				const VMState after = VMManager::GetState();
				const u8 paused_now = (after == VMState::Paused) ? 1 : 0;
				const u8 changed = (was_paused != (paused_now != 0)) ? 1 : 0;
				AppendProbeValue<u8>(reply, paused_now);
				AppendProbeValue<u8>(reply, changed);
				return true;
			}
			case ProbeOpcode::ReadEmulationClock:
			{
				if (!args.empty())
					return false;
				u8 vm_state = static_cast<u8>(EmuStatus::Shutdown);
				switch (VMManager::GetState())
				{
					case VMState::Running:
						vm_state = static_cast<u8>(EmuStatus::Running);
						break;
					case VMState::Paused:
						vm_state = static_cast<u8>(EmuStatus::Paused);
						break;
					default:
						vm_state = static_cast<u8>(EmuStatus::Shutdown);
						break;
				}
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				AppendProbeValue<u8>(reply, vm_state);
				AppendProbeValue<u8>(reply, 0); // flags (reserved)
				AppendProbeValue<u16>(reply, 0); // reserved
				AppendProbeValue<u64>(reply, cpuRegs.cycle);
				AppendProbeValue<u32>(reply, Cycles);
				AppendProbeValue<u32>(reply, static_cast<u32>(g_FrameCount));
				AppendProbeValue<u32>(reply, static_cast<u32>(Pad::GetProbePadCompletedPolls(0)));
				AppendProbeValue<u32>(reply, SPU2::GetConsoleSampleRate());
				return true;
			}
			case ProbeOpcode::SetMemoryWatch:
			{
				if (args.size() != 24)
				{
					out_msg = "SetMemoryWatch requires 24 argument bytes.";
					return false;
				}
				const u8 slot_id = args[0];
				const u8 action = args[1];
				if (slot_id >= kMaxWatchSlots || action > 1)
				{
					out_msg = "Invalid SetMemoryWatch slot_id or action.";
					return false;
				}

				const std::lock_guard lock(s_watch_mutex);
				ProbeWatchSlot& slot = s_watch_state.slots[slot_id];
				if (action == 0)
				{
					if (slot.active)
					{
						slot.active = false;
						if (s_watch_state.active_count > 0)
							--s_watch_state.active_count;
					}
					s_watch_active.store(s_watch_state.active_count > 0, std::memory_order_release);
					AppendProbeValue<u8>(reply, slot_id);
					AppendProbeValue<u8>(reply, s_watch_state.active_count);
					AppendProbeValue<u16>(reply, 0);
					AppendProbeValue<u32>(reply, 0);
					AppendProbeValue<u32>(reply, kWatchRingCapacity);
					return true;
				}

				const u8 domain = args[2];
				const u8 width = args[3];
				const u32 address = ReadProbeValue<u32>(args, 4);
				const u32 condition = ReadProbeValue<u32>(args, 8);
				const u32 compare_value = ReadProbeValue<u32>(args, 12);
				const u32 compare_mask = ReadProbeValue<u32>(args, 16);
				const u16 post_trigger_events = ReadProbeValue<u16>(args, 20);
				u8 sample_mask = args[22];
				const u8 flags = args[23];

				u32 offset = 0;
				if (!ValidateWatchAddress(domain, address, width, offset))
				{
					out_msg = "Invalid SetMemoryWatch domain, address, or width.";
					return false;
				}
				if (condition > 4 || post_trigger_events >= kWatchRingCapacity)
				{
					out_msg = "Invalid SetMemoryWatch condition or post_trigger_events.";
					return false;
				}
				if ((sample_mask & ~0x03u) != 0 || (flags & ~kWatchFlagTrigger) != 0)
				{
					out_msg = "Invalid SetMemoryWatch sample_mask or flags.";
					return false;
				}
				if (sample_mask == 0)
					sample_mask = 0x01;

				const u32 width_mask = (width == 1) ? 0xFFu : (width == 2) ? 0xFFFFu : 0xFFFFFFFFu;
				const u32 eff_mask = (compare_mask == 0) ? width_mask : (compare_mask & width_mask);
				if (compare_mask != 0 && eff_mask == 0)
				{
					out_msg = "SetMemoryWatch compare_mask is zero after width masking.";
					return false;
				}
				const u32 masked_cmp = compare_value & eff_mask;
				if ((condition == 3 || condition == 4) && masked_cmp == 0)
				{
					out_msg = "SetMemoryWatch bit condition requires nonzero masked compare_value.";
					return false;
				}

				u32 initial_val = 0;
				if (!ReadWatchMemory(domain, offset, width, initial_val))
				{
					out_msg = "Failed to read initial value for SetMemoryWatch.";
					return false;
				}

				const bool was_active = slot.active;
				slot.active = true;
				slot.domain = domain;
				slot.width = width;
				slot.sample_mask = sample_mask;
				slot.flags = flags;
				slot.offset = offset;
				slot.condition = condition;
				slot.eff_mask = eff_mask;
				slot.masked_cmp = masked_cmp;
				slot.post_trigger_events = post_trigger_events;
				slot.last_val = initial_val;
				slot.last_matched = (condition == 0)
					? false
					: EvalWatchCondition(condition, initial_val, eff_mask, masked_cmp);
				slot.last_ee_cycles = cpuRegs.cycle;
				slot.last_spu2_ticks = Cycles;
				slot.last_vsync_frame = static_cast<u32>(g_FrameCount);

				if (!was_active)
					++s_watch_state.active_count;
				s_watch_active.store(true, std::memory_order_release);

				AppendProbeValue<u8>(reply, slot_id);
				AppendProbeValue<u8>(reply, s_watch_state.active_count);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<u32>(reply, initial_val);
				AppendProbeValue<u32>(reply, kWatchRingCapacity);
				return true;
			}
			case ProbeOpcode::ReadWatchEvents:
			{
				if (args.size() != 4)
					return false;
				const u16 max_events = ReadProbeValue<u16>(args, 0);
				const u8 flags = args[2];
				const u8 reserved = args[3];
				if (max_events > kMaxReadWatchEvents || (flags & ~0x03u) != 0 || flags == 0x03u || reserved != 0)
					return false;

				const bool peek = (flags & kWatchReadPeek) != 0;
				const bool unfreeze = (flags & kWatchReadUnfreeze) != 0;

				const std::lock_guard lock(s_watch_mutex);
				const u32 to_return = std::min<u32>(s_watch_state.count, max_events);
				const u32 remaining = peek ? s_watch_state.count : (s_watch_state.count - to_return);

				std::vector<ProbeWatchEvent> out_events;
				out_events.reserve(to_return);
				for (u32 i = 0; i < to_return; ++i)
				{
					const u32 idx = (s_watch_state.head + i) % kWatchRingCapacity;
					out_events.push_back(s_watch_state.ring[idx]);
				}
				if (!peek && to_return > 0)
				{
					s_watch_state.head = (s_watch_state.head + to_return) % kWatchRingCapacity;
					s_watch_state.count -= to_return;
				}
				if (unfreeze && s_watch_state.ring_state == 2 && s_watch_state.count == 0)
				{
					s_watch_state.ring_state = 0;
					s_watch_state.post_remaining = 0;
				}

				reply.reserve(reply.size() + 36 + out_events.size() * 56);
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				AppendProbeValue<u32>(reply, to_return);
				AppendProbeValue<u32>(reply, remaining);
				AppendProbeValue<u32>(reply, s_watch_state.total_hits);
				AppendProbeValue<u32>(reply, s_watch_state.overwritten_events);
				AppendProbeValue<u32>(reply, s_watch_state.dropped_events);
				AppendProbeValue<u32>(reply, s_watch_state.discontinuities);
				AppendProbeValue<u8>(reply, s_watch_state.active_count);
				AppendProbeValue<u8>(reply, s_watch_state.ring_state);
				AppendProbeValue<u16>(reply, 0);

				for (const ProbeWatchEvent& ev : out_events)
				{
					AppendProbeValue<u64>(reply, ev.session_epoch);
					AppendProbeValue<u64>(reply, ev.prev_ee_cycles);
					AppendProbeValue<u64>(reply, ev.ee_cycles);
					AppendProbeValue<u32>(reply, ev.prev_spu2_ticks);
					AppendProbeValue<u32>(reply, ev.spu2_ticks);
					AppendProbeValue<u32>(reply, ev.prev_vsync_frame);
					AppendProbeValue<u32>(reply, ev.vsync_frame);
					AppendProbeValue<u32>(reply, ev.pad_poll_seq);
					AppendProbeValue<u8>(reply, ev.watch_id);
					AppendProbeValue<u8>(reply, ev.sample_point);
					AppendProbeValue<u16>(reply, ev.event_flags);
					AppendProbeValue<u32>(reply, ev.old_val);
					AppendProbeValue<u32>(reply, ev.new_val);
				}
				return true;
			}
			case ProbeOpcode::ResetMemoryWatches:
			{
				if (args.size() != 1 || args[0] > 1)
					return false;
				const bool disarm_all = (args[0] == 1);
				ResetProbeWatches(disarm_all);
				const std::lock_guard lock(s_watch_mutex);
				AppendProbeValue<u8>(reply, s_watch_state.active_count);
				AppendProbeValue<u8>(reply, s_watch_state.ring_state);
				AppendProbeValue<u16>(reply, 0);
				return true;
			}
			case ProbeOpcode::ReadVoiceEventsEx:
			{
				if (args.size() != 8)
					return false;
				const u32 start_cursor = ReadProbeValue<u32>(args, 0);
				const u32 max_events = ReadProbeValue<u32>(args, 4);
				if (max_events > 4096)
					return false;
				const auto events = SPU2::GetProbeVoiceEvents();
				const u32 total = static_cast<u32>(events.size());
				const u32 clamped_start = std::min(start_cursor, total);
				const u32 available = total - clamped_start;
				const u32 returned = std::min(available, max_events);
				const u32 next_cursor = clamped_start + returned;
				const u32 remaining = total - next_cursor;
				reply.reserve(reply.size() + 32 + static_cast<size_t>(returned) * 24);
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				AppendProbeValue<u32>(reply, SPU2::GetProbeEpoch());
				AppendProbeValue<u32>(reply, next_cursor);
				AppendProbeValue<u32>(reply, returned);
				AppendProbeValue<u32>(reply, remaining);
				AppendProbeValue<u32>(reply, SPU2::GetProbeLostVoiceEvents());
				AppendProbeValue<u32>(reply, SPU2::GetProbeResetCount());
				for (const SPU2::ProbeVoiceEvent& event : events.subspan(clamped_start, returned))
				{
					AppendProbeValue(reply, event.tick);
					AppendProbeValue(reply, event.ssa);
					AppendProbeValue(reply, event.gain_left);
					AppendProbeValue(reply, event.gain_right);
					AppendProbeValue(reply, event.pitch);
					AppendProbeValue(reply, event.adsr1);
					AppendProbeValue(reply, event.adsr2);
					AppendProbeValue(reply, event.id);
					AppendProbeValue(reply, event.key_on);
				}
				return true;
			}
			case ProbeOpcode::ReadMixTraceEx:
			{
				if (args.size() != 8)
					return false;
				const u32 epoch = ReadProbeValue<u32>(args, 0);
				const u32 count = ReadProbeValue<u32>(args, 4);
				if (count > 2048)
					return false;
				std::array<SPU2::ProbeMixFrame, 2048> frames;
				SPU2::ProbePCMRead result;
				if (!SPU2::ReadProbeMixTrace(epoch, std::span(frames).first(count), result))
					return false;
				reply.reserve(reply.size() + 24 + static_cast<size_t>(result.frames) * 48);
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				AppendProbeValue<u32>(reply, epoch);
				AppendProbeValue<u32>(reply, result.first_tick);
				AppendProbeValue<u32>(reply, result.frames);
				AppendProbeValue<u32>(reply, result.dropped);
				for (const auto& frame : std::span(frames).first(result.frames))
					for (s32 sample : frame)
						AppendProbeValue(reply, sample);
				return true;
			}
			case ProbeOpcode::SetExecTap:
			{
				if (args.size() != 12)
				{
					out_msg = "SetExecTap requires 12 argument bytes.";
					return false;
				}
				const u8 slot_id = args[0];
				const u8 action = args[1];
				const u16 flags = ReadProbeValue<u16>(args, 2);
				const u32 pc_addr = ReadProbeValue<u32>(args, 4);
				const u32 max_hits = ReadProbeValue<u32>(args, 8);
				u8 active_count = 0;
				u32 ring_cap = 0;
				if (!ProbeEETrace::SetExecTap(slot_id, action, flags, pc_addr, max_hits, active_count, ring_cap))
				{
					out_msg = "Invalid SetExecTap parameters.";
					return false;
				}
				AppendProbeValue<u8>(reply, slot_id);
				AppendProbeValue<u8>(reply, active_count);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<u32>(reply, ring_cap);
				return true;
			}
			case ProbeOpcode::ReadExecTrace:
			{
				if (args.size() != 4)
					return false;
				const u16 max_events = ReadProbeValue<u16>(args, 0);
				const u8 flags = args[2];
				const u8 reserved = args[3];
				if (reserved != 0)
					return false;
				ProbeEETrace::RingReadHeader hdr{};
				std::vector<ProbeEETrace::ExecTapEvent> events;
				if (!ProbeEETrace::ReadExecTrace(max_events, flags, hdr, events))
					return false;
				reply.reserve(reply.size() + 32 + events.size() * 76);
				AppendProbeValue<u64>(reply, hdr.session_epoch);
				AppendProbeValue<u32>(reply, hdr.returned);
				AppendProbeValue<u32>(reply, hdr.remaining);
				AppendProbeValue<u32>(reply, hdr.total_hits);
				AppendProbeValue<u32>(reply, hdr.overwritten);
				AppendProbeValue<u32>(reply, hdr.dropped);
				AppendProbeValue<u32>(reply, hdr.discontinuities);
				AppendProbeValue<u8>(reply, hdr.active_count);
				AppendProbeValue<u8>(reply, hdr.ring_state);
				AppendProbeValue<u16>(reply, hdr.reserved);
				for (const ProbeEETrace::ExecTapEvent& ev : events)
				{
					AppendProbeValue<u64>(reply, ev.session_epoch);
					AppendProbeValue<u64>(reply, ev.ee_cycles);
					AppendProbeValue<u32>(reply, ev.vsync_frame);
					AppendProbeValue<u32>(reply, ev.pad_poll_seq);
					AppendProbeValue<u8>(reply, ev.tap_id);
					AppendProbeValue<u8>(reply, ev.event_flags);
					AppendProbeValue<u16>(reply, ev.reserved);
					AppendProbeValue<u32>(reply, ev.pc);
					AppendProbeValue<u32>(reply, ev.ra);
					AppendProbeValue<u32>(reply, ev.sp);
					AppendProbeValue<u32>(reply, ev.v0);
					AppendProbeValue<u32>(reply, ev.v1);
					AppendProbeValue<u32>(reply, ev.a0);
					AppendProbeValue<u32>(reply, ev.a1);
					AppendProbeValue<u32>(reply, ev.a2);
					AppendProbeValue<u32>(reply, ev.a3);
					AppendProbeValue<u32>(reply, ev.s0);
					AppendProbeValue<u32>(reply, ev.s1);
					AppendProbeValue<u32>(reply, ev.f12_bits);
				}
				return true;
			}
			case ProbeOpcode::ResetExecTaps:
			{
				if (args.size() != 1 || args[0] > 1)
					return false;
				u8 active_count = 0;
				u8 ring_state = 0;
				ProbeEETrace::ResetExecTaps(args[0] == 1, active_count, ring_state);
				AppendProbeValue<u8>(reply, active_count);
				AppendProbeValue<u8>(reply, ring_state);
				AppendProbeValue<u16>(reply, 0);
				return true;
			}
			case ProbeOpcode::SetHwWatchpoint:
			{
				if (args.size() != 16)
				{
					out_msg = "SetHwWatchpoint requires 16 argument bytes.";
					return false;
				}
				const u8 slot_id = args[0];
				const u8 action = args[1];
				const u8 cond_mask = args[2];
				const u8 flags = args[3];
				const u32 start_addr = ReadProbeValue<u32>(args, 4);
				const u32 end_addr = ReadProbeValue<u32>(args, 8);
				const u32 max_hits = ReadProbeValue<u32>(args, 12);
				u8 active_count = 0;
				u32 ring_cap = 0;
				if (!ProbeEETrace::SetHwWatchpoint(slot_id, action, cond_mask, flags, start_addr, end_addr, max_hits, active_count, ring_cap))
				{
					out_msg = "Invalid SetHwWatchpoint parameters.";
					return false;
				}
				AppendProbeValue<u8>(reply, slot_id);
				AppendProbeValue<u8>(reply, active_count);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<u32>(reply, ring_cap);
				return true;
			}
			case ProbeOpcode::ReadHwWatchEvents:
			{
				if (args.size() != 4)
					return false;
				const u16 max_events = ReadProbeValue<u16>(args, 0);
				const u8 flags = args[2];
				const u8 reserved = args[3];
				if (reserved != 0)
					return false;
				ProbeEETrace::RingReadHeader hdr{};
				std::vector<ProbeEETrace::HwWatchEvent> events;
				if (!ProbeEETrace::ReadHwWatchEvents(max_events, flags, hdr, events))
					return false;
				reply.reserve(reply.size() + 32 + events.size() * 48);
				AppendProbeValue<u64>(reply, hdr.session_epoch);
				AppendProbeValue<u32>(reply, hdr.returned);
				AppendProbeValue<u32>(reply, hdr.remaining);
				AppendProbeValue<u32>(reply, hdr.total_hits);
				AppendProbeValue<u32>(reply, hdr.overwritten);
				AppendProbeValue<u32>(reply, hdr.dropped);
				AppendProbeValue<u32>(reply, hdr.discontinuities);
				AppendProbeValue<u8>(reply, hdr.active_count);
				AppendProbeValue<u8>(reply, hdr.ring_state);
				AppendProbeValue<u16>(reply, hdr.reserved);
				for (const ProbeEETrace::HwWatchEvent& ev : events)
				{
					AppendProbeValue<u64>(reply, ev.session_epoch);
					AppendProbeValue<u64>(reply, ev.ee_cycles);
					AppendProbeValue<u32>(reply, ev.vsync_frame);
					AppendProbeValue<u32>(reply, ev.pad_poll_seq);
					AppendProbeValue<u8>(reply, ev.watch_id);
					AppendProbeValue<u8>(reply, ev.access_size);
					AppendProbeValue<u8>(reply, ev.access_flags);
					AppendProbeValue<u8>(reply, ev.reserved);
					AppendProbeValue<u32>(reply, ev.pc);
					AppendProbeValue<u32>(reply, ev.ra);
					AppendProbeValue<u32>(reply, ev.access_addr);
					AppendProbeValue<u32>(reply, ev.old_val);
					AppendProbeValue<u32>(reply, ev.new_val);
				}
				return true;
			}
			case ProbeOpcode::ResetHwWatchpoints:
			{
				if (args.size() != 1 || args[0] > 1)
					return false;
				u8 active_count = 0;
				u8 ring_state = 0;
				ProbeEETrace::ResetHwWatchpoints(args[0] == 1, active_count, ring_state);
				AppendProbeValue<u8>(reply, active_count);
				AppendProbeValue<u8>(reply, ring_state);
				AppendProbeValue<u16>(reply, 0);
				return true;
			}
			case ProbeOpcode::SetGSPrimRing:
			{
				if (args.size() < 5)
				{
					out_msg = "SetGSPrimRing requires at least 5 argument bytes.";
					return false;
				}
				const bool enable = (args[0] != 0);
				const u16 capacity = ReadProbeValue<u16>(args, 1);
				const bool skip_empty = (args[3] != 0);
				const u8 range_count = args[4];
				if (range_count > kMaxRingRamRanges)
				{
					out_msg = "SetGSPrimRing range_count exceeds maximum.";
					return false;
				}
				if (args.size() != static_cast<size_t>(5 + range_count * 6))
				{
					out_msg = "SetGSPrimRing payload length does not match range_count.";
					return false;
				}

				std::vector<RingRamRange> ranges;
				u16 total_bytes = 0;
				ranges.reserve(range_count);
				for (u8 i = 0; i < range_count; ++i)
				{
					const size_t off = 5 + static_cast<size_t>(i) * 6;
					const u32 addr = ReadProbeValue<u32>(args, off);
					const u16 sz = ReadProbeValue<u16>(args, off + 4);
					if (static_cast<u32>(total_bytes) + sz > kMaxRingRamTotalBytes)
					{
						out_msg = "SetGSPrimRing total RAM range bytes exceed maximum.";
						return false;
					}
					total_bytes += sz;
					ranges.push_back(RingRamRange{addr, sz});
				}

				if (!enable)
				{
					const u32 frame_seq = GSProbeTap::SetRingConfig(false, 0, false, nullptr);
					ClearRingRamConfig();
					AppendProbeValue<u8>(reply, 0);
					AppendProbeValue(reply, frame_seq);
					AppendProbeValue<u16>(reply, 0);
					AppendProbeValue<u16>(reply, 0);
					return true;
				}

				if (capacity == 0 || capacity > 240)
				{
					out_msg = "SetGSPrimRing capacity must be in 1..240.";
					return false;
				}

				if (!ConfigureRingRam(ranges, true))
				{
					out_msg = "Invalid SetGSPrimRing RAM range address or size.";
					return false;
				}

				const u32 frame_seq = GSProbeTap::SetRingConfig(true, capacity, skip_empty, &SnapshotLatestRingRam);
				AppendProbeValue<u8>(reply, 1);
				AppendProbeValue(reply, frame_seq);
				AppendProbeValue(reply, capacity);
				AppendProbeValue(reply, total_bytes);
				return true;
			}
			case ProbeOpcode::ReadGSPrimRingFrame:
			{
				if (!args.empty())
				{
					out_msg = "ReadGSPrimRingFrame takes no arguments.";
					return false;
				}
				return BuildGSPrimRingFrameReply(reply, out_err, out_msg);
			}
			case ProbeOpcode::SaveRamSnapshot:
			{
				if (args.size() != 1 || args[0] >= kMaxRamSnapshotSlots)
					return false;
				const u8 slot_id = args[0];
				{
					const std::lock_guard lock(s_ram_snapshots_mutex);
					if (!s_ram_snapshots[slot_id])
					{
						size_t active = 0;
						for (const auto& s : s_ram_snapshots)
							if (s) ++active;
						if (active >= kMaxActiveRamSnapshots)
							return false;
					}
				}
				Error err;
				std::shared_ptr<ArchiveEntryList> elist = SaveState_DownloadState(&err);
				if (!elist)
					return false;
				size_t used_size = 0;
				for (size_t i = 0; i < elist->GetLength(); ++i)
				{
					const ArchiveEntry& e = (*elist)[static_cast<uint>(i)];
					used_size = std::max(used_size, static_cast<size_t>(e.GetDataIndex()) + static_cast<size_t>(e.GetDataSize()));
				}
				if (used_size > 0 && used_size < elist->GetBuffer().size())
				{
					elist->GetBuffer().resize(used_size);
					elist->GetBuffer().shrink_to_fit();
				}
				const u32 byte_size = static_cast<u32>(elist->GetBuffer().size());
				{
					const std::lock_guard lock(s_ram_snapshots_mutex);
					s_ram_snapshots[slot_id] = std::move(elist);
				}
				AppendProbeValue<u8>(reply, slot_id);
				AppendProbeValue<u32>(reply, byte_size);
				return true;
			}
			case ProbeOpcode::LoadRamSnapshot:
			{
				if (args.size() != 1 || args[0] >= kMaxRamSnapshotSlots)
					return false;
				const u8 slot_id = args[0];
				std::shared_ptr<ArchiveEntryList> src;
				u32 byte_size = 0;
				{
					const std::lock_guard lock(s_ram_snapshots_mutex);
					if (!s_ram_snapshots[slot_id])
						return false;
					src = s_ram_snapshots[slot_id];
					byte_size = static_cast<u32>(src->GetBuffer().size());
				}
				Error err;
				if (!SaveState_LoadFromBuffer(*src, &err))
					return false;
				BumpSessionEpoch();
				NotifyProbeWatchDiscontinuity();
				AppendProbeValue<u8>(reply, slot_id);
				AppendProbeValue<u32>(reply, byte_size);
				return true;
			}
			case ProbeOpcode::ClearRamSnapshots:
			{
				u8 cleared = 0;
				if (args.empty())
				{
					cleared = ClearAllRamSnapshots();
				}
				else if (args.size() == 1 && args[0] < kMaxRamSnapshotSlots)
				{
					const std::lock_guard lock(s_ram_snapshots_mutex);
					if (s_ram_snapshots[args[0]])
					{
						s_ram_snapshots[args[0]].reset();
						cleared = 1;
					}
				}
				else
				{
					return false;
				}
				AppendProbeValue<u8>(reply, cleared);
				return true;
			}
			case ProbeOpcode::ReadSPU2ProbeStatus:
			{
				if (!args.empty())
					return false;
				BuildSPU2ProbeStatusPayload(reply);
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::SetSpeedMode:
			{
				if (args.size() != 6)
				{
					out_err = ProbeErrorCode::InvalidArg;
					out_msg = "SetSpeedMode requires 6 argument bytes.";
					return false;
				}
				const u8 mode = args[0];
				const u8 flags = args[1];
				const float scalar = ReadProbeValue<float>(args, 2);
				if (!ValidateSpeedModeRequest(mode, flags, scalar, Achievements::IsHardcoreModeActive(),
						EmuConfig.EmulationSpeed.NominalScalar, EmuConfig.EmulationSpeed.TurboScalar,
						EmuConfig.EmulationSpeed.SlomoScalar, out_err))
				{
					out_msg = (out_err == ProbeErrorCode::UnsupportedInMode) ?
								  "Slow motion is not allowed in Hardcore mode." :
								  "Invalid SetSpeedMode parameters.";
					return false;
				}
				SaveSpeedOverrideIfInactive();
				const LimiterModeType prev_mode = VMManager::GetLimiterMode();
				const float prev_target = VMManager::GetTargetSpeed();
				const auto new_mode = static_cast<LimiterModeType>(mode);
				if ((flags & 0x01u) != 0)
				{
					if (new_mode == LimiterModeType::Nominal)
						EmuConfig.EmulationSpeed.NominalScalar = scalar;
					else if (new_mode == LimiterModeType::Turbo)
						EmuConfig.EmulationSpeed.TurboScalar = scalar;
					else if (new_mode == LimiterModeType::Slomo)
						EmuConfig.EmulationSpeed.SlomoScalar = scalar;
				}
				VMManager::SetLimiterMode(new_mode);
				if ((flags & 0x01u) != 0 && prev_mode == new_mode)
					VMManager::UpdateTargetSpeed();
				const u8 active_mode = static_cast<u8>(VMManager::GetLimiterMode());
				const float active_target = VMManager::GetTargetSpeed();
				const u8 changed = (prev_mode != new_mode || prev_target != active_target) ? 1u : 0u;
				AppendProbeValue<u8>(reply, active_mode);
				AppendProbeValue<u8>(reply, changed);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<float>(reply, active_target);
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::SaveStateSync:
			{
				SaveLoadSyncParams params;
				if (!ValidateSaveLoadSyncRequest(args, false, params, out_err))
				{
					out_msg = "Invalid SaveStateSync arguments.";
					return false;
				}
				if (GSDumpReplayer::IsReplayingDump())
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "Cannot save state while replaying a GS dump.";
					return false;
				}
				if (MemcardBusy::IsBusy())
				{
					out_err = ProbeErrorCode::Busy;
					out_msg = "Memory card is busy.";
					return false;
				}
				const std::string resolved_path = (params.target_kind == 0) ?
													  VMManager::GetCurrentSaveStateFileName(params.slot, false) :
													  params.path;
				if (resolved_path.empty())
				{
					out_err = ProbeErrorCode::IoError;
					out_msg = "Unable to resolve savestate path.";
					return false;
				}
				bool save_failed = false;
				std::string save_error;
				VMManager::SaveState(resolved_path.c_str(), false, params.backup,
					[&save_failed, &save_error](const std::string& msg) {
						save_failed = true;
						save_error = msg;
					});
				if (save_failed)
				{
					out_err = ProbeErrorCode::IoError;
					out_msg = save_error.empty() ? "Save state failed." : save_error;
					return false;
				}
				const s64 file_size = FileSystem::GetPathFileSize(resolved_path.c_str());
				if (file_size < 0)
				{
					out_err = ProbeErrorCode::IoError;
					out_msg = "Failed to stat saved state file.";
					return false;
				}
				AppendProbeValue<u8>(reply, params.target_kind);
				AppendProbeValue<u8>(reply, params.backup ? 1u : 0u);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<s32>(reply, params.target_kind == 0 ? params.slot : -1);
				AppendProbeValue<u64>(reply, static_cast<u64>(file_size));
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::LoadStateSync:
			{
				SaveLoadSyncParams params;
				if (!ValidateSaveLoadSyncRequest(args, true, params, out_err))
				{
					out_msg = "Invalid LoadStateSync arguments.";
					return false;
				}
				if (Achievements::IsHardcoreModeActive())
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "Cannot load state while Hardcore mode is active.";
					return false;
				}
				if (GSDumpReplayer::IsReplayingDump())
				{
					out_err = ProbeErrorCode::UnsupportedInMode;
					out_msg = "Cannot load state while replaying a GS dump.";
					return false;
				}
				if (MemcardBusy::IsBusy())
				{
					out_err = ProbeErrorCode::Busy;
					out_msg = "Memory card is busy.";
					return false;
				}
				const std::string resolved_path = (params.target_kind == 0) ?
													  VMManager::GetCurrentSaveStateFileName(params.slot, params.backup) :
													  params.path;
				if (resolved_path.empty() || !FileSystem::FileExists(resolved_path.c_str()))
				{
					out_err = ProbeErrorCode::IoError;
					out_msg = "Savestate file does not exist.";
					return false;
				}
				Error load_err;
				if (!SaveState_ValidateArchive(resolved_path, &load_err))
				{
					out_err = ProbeErrorCode::CorruptOrInvalidState;
					out_msg = load_err.IsValid() ? std::string(load_err.GetDescription()) : "Invalid savestate archive.";
					return false;
				}
				const bool loaded = (params.target_kind == 0) ?
										VMManager::LoadStateFromSlot(params.slot, params.backup, &load_err) :
										VMManager::LoadState(resolved_path.c_str(), &load_err);
				if (!loaded)
				{
					out_err = ProbeErrorCode::CorruptOrInvalidState;
					out_msg = load_err.IsValid() ? std::string(load_err.GetDescription()) : "Failed to load savestate.";
					return false;
				}
				BumpVmControlGen();
				AppendProbeValue<u8>(reply, params.target_kind);
				AppendProbeValue<u8>(reply, params.backup ? 1u : 0u);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<s32>(reply, params.target_kind == 0 ? params.slot : -1);
				AppendProbeValue<u64>(reply, GetSessionEpoch());
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::GetGameInfo:
			{
				if (!args.empty())
				{
					out_msg = "GetGameInfo takes no arguments.";
					return false;
				}
				BuildGameInfoPayload(GetSessionEpoch(), VMManager::GetDiscCRC(), VMManager::GetCurrentCRC(),
					VMManager::GetDiscSerial(), VMManager::GetDiscVersion(), VMManager::GetTitle(true),
					VMManager::GetCurrentELF(), reply);
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::ReadMemoryBulk:
			{
				if (args.size() != 9)
				{
					out_err = ProbeErrorCode::InvalidArg;
					out_msg = "ReadMemoryBulk requires 9 argument bytes.";
					return false;
				}
				const u8 domain = args[0];
				const u32 address = ReadProbeValue<u32>(args, 1);
				const u32 size = ReadProbeValue<u32>(args, 5);
				u32 phys_off = 0;
				if (!ValidateBulkMemoryRequest(domain, address, size, false, 0, phys_off, out_err))
				{
					out_msg = (out_err == ProbeErrorCode::TooLarge) ?
								  "ReadMemoryBulk size exceeds reply cap." :
								  "Invalid ReadMemoryBulk domain, address, or size.";
					return false;
				}
				const size_t header_pos = reply.size();
				reply.reserve(header_pos + 9 + static_cast<size_t>(size));
				AppendProbeValue<u8>(reply, domain);
				AppendProbeValue<u32>(reply, address);
				AppendProbeValue<u32>(reply, size);
				if (domain == 0)
				{
					if (!eeMem)
					{
						reply.resize(header_pos);
						out_err = ProbeErrorCode::InternalError;
						out_msg = "EE memory is unavailable.";
						return false;
					}
					AppendProbeBytes(reply, &eeMem->Main[phys_off], size);
				}
				else if (domain == 1)
				{
					if (!iopMem)
					{
						reply.resize(header_pos);
						out_err = ProbeErrorCode::InternalError;
						out_msg = "IOP memory is unavailable.";
						return false;
					}
					const size_t data_pos = reply.size();
					reply.resize(data_pos + size);
					if (!iopMemSafeReadBytes(phys_off, reply.data() + data_pos, size))
					{
						reply.resize(header_pos);
						out_err = ProbeErrorCode::InvalidArg;
						out_msg = "IOP bulk read rejected.";
						return false;
					}
				}
				else
				{
					const u8* spu2_base = reinterpret_cast<const u8*>(GetMemPtr(0));
					if (!spu2_base)
					{
						reply.resize(header_pos);
						out_err = ProbeErrorCode::InternalError;
						out_msg = "SPU2 memory is unavailable.";
						return false;
					}
					AppendProbeBytes(reply, spu2_base + phys_off, size);
				}
				out_err = ProbeErrorCode::None;
				return true;
			}
			case ProbeOpcode::WriteMemoryBulk:
			{
				if (args.size() < 12)
				{
					out_err = ProbeErrorCode::InvalidArg;
					out_msg = "WriteMemoryBulk requires at least 12 argument bytes.";
					return false;
				}
				const u8 domain = args[0];
				const u8 flags = args[1];
				const u16 reserved = ReadProbeValue<u16>(args, 2);
				const u32 address = ReadProbeValue<u32>(args, 4);
				const u32 size = ReadProbeValue<u32>(args, 8);
				if (reserved != 0)
				{
					out_err = ProbeErrorCode::InvalidArg;
					out_msg = "WriteMemoryBulk reserved field must be zero.";
					return false;
				}
				u32 phys_off = 0;
				if (!ValidateBulkMemoryRequest(domain, address, size, true, flags, phys_off, out_err))
				{
					out_msg = (out_err == ProbeErrorCode::TooLarge) ?
								  "WriteMemoryBulk size exceeds frame cap." :
								  "Invalid WriteMemoryBulk domain, flags, address, or size.";
					return false;
				}
				if (args.size() != 12 + static_cast<size_t>(size))
				{
					out_err = ProbeErrorCode::InvalidArg;
					out_msg = "WriteMemoryBulk payload length mismatch.";
					return false;
				}
				const u8* src = args.data() + 12;
				if (domain == 0)
				{
					if (!eeMem)
					{
						out_err = ProbeErrorCode::InternalError;
						out_msg = "EE memory is unavailable.";
						return false;
					}
					std::memcpy(&eeMem->Main[phys_off], src, size);
					if ((flags & 0x01u) != 0 && Cpu)
					{
						u32 clear_start = 0;
						u32 clear_dwords = 0;
						ComputeWriteMemoryClearRange(phys_off, size, clear_start, clear_dwords);
						Cpu->Clear(clear_start, clear_dwords);
					}
				}
				else if (domain == 1)
				{
					if (!iopMem)
					{
						out_err = ProbeErrorCode::InternalError;
						out_msg = "IOP memory is unavailable.";
						return false;
					}
					if (!iopMemSafeWriteBytes(phys_off, src, size))
					{
						out_err = ProbeErrorCode::InvalidArg;
						out_msg = "IOP bulk write rejected.";
						return false;
					}
					if ((flags & 0x01u) != 0 && psxCpu)
					{
						u32 clear_start = 0;
						u32 clear_dwords = 0;
						ComputeWriteMemoryClearRange(phys_off, size, clear_start, clear_dwords);
						psxCpu->Clear(clear_start, clear_dwords);
					}
				}
				else
				{
					u8* spu2_base = reinterpret_cast<u8*>(GetMemPtr(0));
					if (!spu2_base)
					{
						out_err = ProbeErrorCode::InternalError;
						out_msg = "SPU2 memory is unavailable.";
						return false;
					}
					std::memcpy(spu2_base + phys_off, src, size);
				}
				AppendProbeValue<u8>(reply, domain);
				AppendProbeValue<u8>(reply, flags);
				AppendProbeValue<u16>(reply, 0);
				AppendProbeValue<u32>(reply, address);
				AppendProbeValue<u32>(reply, size);
				out_err = ProbeErrorCode::None;
				return true;
			}
		}
		return false;
	}

	static bool ParseOverlayCommandDirect(std::span<const u8> command, std::vector<u8>& reply)
	{
		const auto op = static_cast<ProbeOpcode>(command.front());
		const auto args = command.subspan(1);
		if (op == ProbeOpcode::SetProbeOverlay)
		{
			if (args.empty() || command.size() > 8192)
				return false;
			if (args.size() == 1 && args[0] == 0)
			{
				ProbeOverlayUI::SetVisible(false);
				return true;
			}
			size_t pos = 0;
			const bool visible = (args[pos++] != 0);
			if (pos >= args.size())
				return false;
			const u8 title_len = args[pos++];
			if (pos + title_len > args.size())
				return false;
			std::string title(reinterpret_cast<const char*>(args.data() + pos), title_len);
			pos += title_len;

			if (pos >= args.size())
				return false;
			const u8 toggle_count = args[pos++];
			if (toggle_count > 16)
				return false;
			std::vector<ProbeOverlayUI::Toggle> toggles;
			toggles.reserve(toggle_count);
			for (u8 i = 0; i < toggle_count; ++i)
			{
				if (pos + 3 > args.size())
					return false;
				ProbeOverlayUI::Toggle t;
				t.id = args[pos++];
				t.state = (args[pos++] != 0);
				const u8 label_len = args[pos++];
				if (pos + label_len > args.size())
					return false;
				t.label.assign(reinterpret_cast<const char*>(args.data() + pos), label_len);
				pos += label_len;
				toggles.push_back(std::move(t));
			}

			if (pos >= args.size())
				return false;
			const u8 line_count = args[pos++];
			if (line_count > 32)
				return false;
			std::vector<std::string> lines;
			lines.reserve(line_count);
			for (u8 i = 0; i < line_count; ++i)
			{
				if (pos >= args.size())
					return false;
				const u8 text_len = args[pos++];
				if (pos + text_len > args.size())
					return false;
				lines.emplace_back(reinterpret_cast<const char*>(args.data() + pos), text_len);
				pos += text_len;
			}
			if (pos != args.size())
				return false;

			ProbeOverlayUI::SetState(visible, std::move(title), std::move(toggles), std::move(lines));
			return true;
		}
		if (op == ProbeOpcode::PollProbeOverlay)
		{
			if (!args.empty())
				return false;
			bool visible = false;
			std::vector<std::pair<u8, u8>> events;
			ProbeOverlayUI::PollEvents(visible, events);
			const u8 count = static_cast<u8>(std::min<size_t>(events.size(), 255));
			AppendProbeValue<u8>(reply, visible ? 1 : 0);
			AppendProbeValue<u8>(reply, count);
			for (u8 i = 0; i < count; ++i)
			{
				AppendProbeValue<u8>(reply, events[i].first);
				AppendProbeValue<u8>(reply, events[i].second);
			}
			return true;
		}
		if (op == ProbeOpcode::SetProbeOverlayControls)
		{
			if (args.size() < 2 || command.size() > 8192)
				return false;
			size_t pos = 0;
			const u8 button_count = args[pos++];
			if (button_count > 16)
				return false;
			std::vector<ProbeOverlayUI::Button> buttons;
			buttons.reserve(button_count);
			for (u8 i = 0; i < button_count; ++i)
			{
				if (pos + 4 > args.size())
					return false;
				ProbeOverlayUI::Button b;
				b.id = args[pos++];
				b.enabled = (args[pos++] != 0);
				b.row = args[pos++];
				if (b.row > 7)
					return false;
				const u8 label_len = args[pos++];
				if (pos + label_len > args.size())
					return false;
				b.label.assign(reinterpret_cast<const char*>(args.data() + pos), label_len);
				pos += label_len;
				buttons.push_back(std::move(b));
			}

			if (pos >= args.size())
				return false;
			const u8 input_count = args[pos++];
			if (input_count > 8)
				return false;
			std::vector<ProbeOverlayUI::TextInput> inputs;
			inputs.reserve(input_count);
			for (u8 i = 0; i < input_count; ++i)
			{
				if (pos + 6 > args.size())
					return false;
				ProbeOverlayUI::TextInput inp;
				inp.id = args[pos++];
				std::memcpy(&inp.revision, args.data() + pos, sizeof(u32));
				pos += 4;
				const u8 label_len = args[pos++];
				if (pos + label_len >= args.size())
					return false;
				inp.label.assign(reinterpret_cast<const char*>(args.data() + pos), label_len);
				pos += label_len;
				const u8 placeholder_len = args[pos++];
				if (pos + placeholder_len >= args.size())
					return false;
				inp.placeholder.assign(reinterpret_cast<const char*>(args.data() + pos), placeholder_len);
				pos += placeholder_len;
				const u8 value_len = args[pos++];
				if (pos + value_len > args.size())
					return false;
				inp.value.assign(reinterpret_cast<const char*>(args.data() + pos), value_len);
				pos += value_len;
				inputs.push_back(std::move(inp));
			}
			if (pos != args.size())
				return false;

			ProbeOverlayUI::SetControls(std::move(buttons), std::move(inputs));
			return true;
		}
		if (op == ProbeOpcode::PollProbeOverlayControls)
		{
			if (!args.empty())
				return false;
			std::vector<u8> clicks;
			std::vector<u8> submits;
			std::vector<ProbeOverlayUI::InputValue> values;
			ProbeOverlayUI::PollControlEvents(clicks, submits, values);
			const u8 click_count = static_cast<u8>(std::min<size_t>(clicks.size(), 255));
			AppendProbeValue<u8>(reply, click_count);
			for (u8 i = 0; i < click_count; ++i)
				AppendProbeValue<u8>(reply, clicks[i]);

			const u8 submit_count = static_cast<u8>(std::min<size_t>(submits.size(), 255));
			AppendProbeValue<u8>(reply, submit_count);
			for (u8 i = 0; i < submit_count; ++i)
				AppendProbeValue<u8>(reply, submits[i]);

			const u8 value_count = static_cast<u8>(std::min<size_t>(values.size(), 255));
			AppendProbeValue<u8>(reply, value_count);
			for (u8 i = 0; i < value_count; ++i)
			{
				const std::string_view clamped = ClampUtf8Bytes(values[i].value, 255);
				AppendProbeValue<u8>(reply, values[i].id);
				AppendProbeValue<u32>(reply, values[i].revision);
				AppendProbeValue<u8>(reply, static_cast<u8>(clamped.size()));
				reply.insert(reply.end(), clamped.begin(), clamped.end());
			}
			return true;
		}
		return false;
	}

	static_assert(MAX_IPC_SIZE == kMaxIpcSize, "MAX_IPC_SIZE must match kMaxIpcSize");
	static_assert(MAX_IPC_RETURN_SIZE == kMaxIpcReturnSize, "MAX_IPC_RETURN_SIZE must match kMaxIpcReturnSize");

	void SetLastProbeError(ProbeErrorCode code, u8 failed_opcode, std::string_view message, u64 session_epoch)
	{
		const std::string_view clamped = ClampUtf8Bytes(message, 255);
		const std::lock_guard lock(s_last_error_mutex);
		s_last_error.code = code;
		s_last_error.failed_opcode = failed_opcode;
		s_last_error.session_epoch = session_epoch;
		s_last_error.message.assign(clamped.data(), clamped.size());
	}

	void ClearLastProbeError()
	{
		const std::lock_guard lock(s_last_error_mutex);
		s_last_error = {};
	}

	void BuildLastProbeErrorPayload(std::vector<u8>& reply, bool clear_after)
	{
		LastProbeErrorState snapshot;
		{
			const std::lock_guard lock(s_last_error_mutex);
			snapshot = s_last_error;
			if (clear_after)
				s_last_error = {};
		}
		const std::string_view clamped = ClampUtf8Bytes(snapshot.message, 255);
		AppendProbeValue<u16>(reply, static_cast<u16>(snapshot.code));
		AppendProbeValue<u8>(reply, snapshot.failed_opcode);
		AppendProbeValue<u8>(reply, 0);
		AppendProbeValue<u64>(reply, snapshot.session_epoch);
		AppendProbeValue<u16>(reply, static_cast<u16>(clamped.size()));
		if (!clamped.empty())
			reply.insert(reply.end(), clamped.begin(), clamped.end());
	}

	bool ValidateFrameLength(u32 frame_length)
	{
		return frame_length >= 4u && frame_length <= static_cast<u32>(MAX_IPC_SIZE);
	}

	bool IsProbeOpcode(u8 opcode)
	{
		return opcode >= static_cast<u8>(ProbeOpcode::ReadIOP32) &&
			opcode <= static_cast<u8>(ProbeOpcode::GetGameInfo);
	}

	bool IsReadOnlyProbeOpcode(ProbeOpcode op)
	{
		switch (op)
		{
			case ProbeOpcode::ReadIOP32:
			case ProbeOpcode::SPU2Snapshot:
			case ProbeOpcode::ReadSPU2RAM:
			case ProbeOpcode::ReadPadScheduleStatus:
			case ProbeOpcode::ReadGSPrimFrame:
			case ProbeOpcode::CaptureGSFrame:
			case ProbeOpcode::GetProbeCapabilities:
			case ProbeOpcode::ReadEmulationClock:
			case ProbeOpcode::ReadVoiceEventsEx:
			case ProbeOpcode::ReadSPU2ProbeStatus:
			case ProbeOpcode::GetLastProbeError:
			case ProbeOpcode::ReadMemoryBulk:
			case ProbeOpcode::GetGameInfo:
				return true;
			default:
				return false;
		}
	}

	bool IsReadOnlyProbeCommand(std::span<const u8> command)
	{
		if (command.empty())
			return false;
		const auto op = static_cast<ProbeOpcode>(command.front());
		if (IsReadOnlyProbeOpcode(op))
			return true;
		if (op == ProbeOpcode::SetInputMask)
			return command.size() == 1;
		if (op == ProbeOpcode::ReadWatchEvents || op == ProbeOpcode::ReadExecTrace || op == ProbeOpcode::ReadHwWatchEvents)
			return command.size() == 5 && command[3] == kWatchReadPeek && command[4] == 0x00;
		return false;
	}

	bool ValidateBulkMemoryRequest(u8 domain, u32 address, u32 size, bool is_write, u8 flags, u32& out_offset, ProbeErrorCode& out_err)
	{
		out_offset = 0;
		out_err = ProbeErrorCode::None;
		if (size == 0)
		{
			out_err = ProbeErrorCode::InvalidArg;
			return false;
		}
		if (is_write)
		{
			if ((flags & ~0x01u) != 0)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			if (size > kMaxBulkWriteBytes)
			{
				out_err = ProbeErrorCode::TooLarge;
				return false;
			}
		}
		else
		{
			if (flags != 0)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			if (size > kMaxBulkReadBytes)
			{
				out_err = ProbeErrorCode::TooLarge;
				return false;
			}
		}

		if (domain == 0)
		{
			if (address >= 0x20000000u && (address < 0x80000000u || address >= 0xC0000000u))
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			const u32 offset = address & 0x1FFFFFFFu;
			const u32 ee_limit = std::min<u32>(0x02000000u, Ps2MemSize::ExposedRam);
			if (offset > ee_limit || size > ee_limit - offset)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			out_offset = offset;
			return true;
		}
		if (domain == 1)
		{
			if (address >= 0x20000000u && (address < 0x80000000u || address >= 0xC0000000u))
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			const u32 offset = address & 0x1FFFFFFFu;
			const u32 iop_limit = Ps2MemSize::ExposedIopRam;
			if (offset > iop_limit || size > iop_limit - offset)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			out_offset = offset;
			return true;
		}
		if (domain == 2)
		{
			if (is_write && (flags & 0x01u) != 0)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			constexpr u32 kSpu2Limit = 0x200000u;
			if (address > kSpu2Limit || size > kSpu2Limit - address)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			out_offset = address;
			return true;
		}

		out_err = ProbeErrorCode::InvalidArg;
		return false;
	}

	void ComputeWriteMemoryClearRange(u32 offset, u32 size, u32& out_start, u32& out_dwords)
	{
		const u32 aligned_start = offset & ~3u;
		const u64 aligned_end = (static_cast<u64>(offset) + static_cast<u64>(size) + 3ull) & ~3ull;
		const u32 clear_start = (aligned_start >= 4u) ? (aligned_start - 4u) : aligned_start;
		out_start = clear_start;
		out_dwords = static_cast<u32>((aligned_end - clear_start) / 4ull);
	}

	void ComputeWriteEECodeClearRange(u32 address, u32& out_start, u32& out_dwords)
	{
		const u32 std_addr = standardizeBreakpointAddress(address);
		out_start = (std_addr >= 4u) ? (std_addr - 4u) : std_addr;
		out_dwords = (std_addr >= 4u) ? 2u : 1u;
	}

	void ComputeWriteIOPCodeClearRange(u32 offset, u32& out_start, u32& out_dwords)
	{
		const u32 phys_offset = offset & 0x1FFFFFFFu;
		out_start = (phys_offset >= 4u) ? (phys_offset - 4u) : phys_offset;
		out_dwords = (phys_offset >= 4u) ? 2u : 1u;
	}

	void BuildProbeCapabilitiesPayload(std::vector<u8>& reply)
	{
		constexpr u32 kProtocolVersion = 1;
		constexpr u8 kMinOpcode = static_cast<u8>(ProbeOpcode::ReadIOP32);
		constexpr u8 kMaxOpcode = static_cast<u8>(ProbeOpcode::GetGameInfo);
		constexpr u64 kOpcodeMask = (1ULL << (kMaxOpcode - kMinOpcode + 1)) - 1ULL;
		constexpr u64 kFeatureFlags =
			CAP_SPU2_TAP | CAP_GS_TAP | CAP_PAD_SCHEDULE |
			CAP_OVERLAY_CONTROLS | CAP_SET_PAUSED | CAP_COMMON_CLOCK | CAP_MEMORY_WATCH |
			CAP_VOICE_EVENTS_CURSOR | CAP_MIX_TRACE_EPOCH | CAP_EXEC_TAP | CAP_HW_WATCHPOINT |
			CAP_GS_PRIM_RING | CAP_RAM_SNAPSHOT | CAP_SPU2_PROBE_STATUS |
			CAP_LAST_ERROR | CAP_SPEED_CONTROL | CAP_SYNC_SAVESTATE | CAP_BULK_MEMORY |
			CAP_FRAME_ADVANCE | CAP_GAME_INFO;
		AppendProbeValue<u32>(reply, kProtocolVersion);
		AppendProbeValue<u8>(reply, kMinOpcode);
		AppendProbeValue<u8>(reply, kMaxOpcode);
		AppendProbeValue<u16>(reply, 0);
		AppendProbeValue<u64>(reply, kOpcodeMask);
		AppendProbeValue<u64>(reply, kFeatureFlags);
		AppendProbeValue<u64>(reply, GetSessionEpoch());
	}

	static void AppendGSPrimSnapshotBody(
		std::vector<u8>& reply, const GSProbeTap::FrameSnapshot* snap, size_t trailer_bytes)
	{
		const size_t header_pos = reply.size();
		AppendProbeValue<u16>(reply, 2);
		AppendProbeValue(reply, snap ? snap->frame_seq : 0u);
		AppendProbeValue(reply, snap ? snap->gs_vsync_count : 0u);
		AppendProbeValue(reply, snap ? snap->disp_w : static_cast<u16>(0));
		AppendProbeValue(reply, snap ? snap->disp_h : static_cast<u16>(0));
		AppendProbeValue(reply, snap ? snap->fb_bp : 0u);
		AppendProbeValue(reply, snap ? snap->total_prims : 0u);
		AppendProbeValue<u32>(reply, 0); // returned_prims (patched below)
		AppendProbeValue(reply, snap ? snap->dropped_prims : 0u);
		AppendProbeValue(reply, snap ? snap->head_evicted_prims : 0u);

		u32 returned_prims = 0;
		u32 dropped_prims = snap ? snap->dropped_prims : 0u;
		u32 head_evicted_prims = snap ? snap->head_evicted_prims : 0u;
		const size_t budget = (MAX_IPC_RETURN_SIZE > 1024 + trailer_bytes) ? (MAX_IPC_RETURN_SIZE - 1024 - trailer_bytes) : 0u;

		if (snap)
		{
			const bool keep_tail = (snap->flags & GSProbeTap::FLAG_KEEP_TAIL) != 0;
			size_t start_idx = 0;
			if (keep_tail)
			{
				const size_t avail = (budget > reply.size()) ? (budget - reply.size()) : 0;
				size_t used = 0;
				start_idx = snap->prims.size();
				for (size_t i = snap->prims.size(); i > 0; --i)
				{
					const GSProbeTap::PrimRecord& rec = snap->prims[i - 1];
					if (rec.vertices.size() > 65535)
					{
						start_idx = i - 1;
						continue;
					}
					const size_t rec_bytes = 80 + rec.vertices.size() * 24;
					if (used + rec_bytes > avail)
						break;
					used += rec_bytes;
					start_idx = i - 1;
				}
				head_evicted_prims += static_cast<u32>(start_idx);
				reply.reserve(reply.size() + used + trailer_bytes);
			}
			else
			{
				const size_t avail = (budget > reply.size()) ? (budget - reply.size()) : 0;
				size_t est = 0;
				for (size_t i = 0; i < snap->prims.size() && est < avail; ++i)
				{
					const size_t vs = snap->prims[i].vertices.size();
					if (vs <= 65535)
						est += 80 + vs * 24;
				}
				reply.reserve(reply.size() + std::min(est, avail) + trailer_bytes);
			}

			for (size_t i = start_idx; i < snap->prims.size(); ++i)
			{
				const GSProbeTap::PrimRecord& rec = snap->prims[i];
				if (rec.vertices.size() > 65535)
				{
					dropped_prims++;
					continue;
				}
				const size_t rec_bytes = 80 + rec.vertices.size() * 24;
				if (reply.size() + rec_bytes > budget)
				{
					dropped_prims += static_cast<u32>(snap->prims.size() - i);
					break;
				}
				AppendProbeValue(reply, rec.draw_order);
				AppendProbeValue(reply, rec.prim_type);
				AppendProbeValue(reply, rec.prim_flags);
				AppendProbeValue<u16>(reply, static_cast<u16>(rec.vertices.size()));
				AppendProbeValue(reply, rec.tex0);
				AppendProbeValue(reply, rec.clamp);
				AppendProbeValue(reply, rec.alpha);
				AppendProbeValue(reply, rec.test);
				AppendProbeValue(reply, rec.frame);
				AppendProbeValue(reply, rec.zbuf);
				AppendProbeValue(reply, rec.scissor);
				AppendProbeValue(reply, rec.tex1);
				AppendProbeValue(reply, rec.xyoffset_x);
				AppendProbeValue(reply, rec.xyoffset_y);
				for (const GSProbeTap::Vertex& v : rec.vertices)
				{
					AppendProbeValue(reply, v.x);
					AppendProbeValue(reply, v.y);
					AppendProbeValue(reply, v.z);
					AppendProbeValue(reply, v.u);
					AppendProbeValue(reply, v.v);
					AppendProbeValue(reply, v.r);
					AppendProbeValue(reply, v.g);
					AppendProbeValue(reply, v.b);
					AppendProbeValue(reply, v.a);
				}
				returned_prims++;
			}
		}
		std::memcpy(reply.data() + header_pos + 22, &returned_prims, sizeof(u32));
		std::memcpy(reply.data() + header_pos + 26, &dropped_prims, sizeof(u32));
		std::memcpy(reply.data() + header_pos + 30, &head_evicted_prims, sizeof(u32));
	}

	bool BuildGSPrimFrameReply(std::vector<u8>& reply, ProbeErrorCode& out_err, std::string& out_msg)
	{
		if (!GSProbeTap::IsEnabled())
		{
			out_err = ProbeErrorCode::UnsupportedInMode;
			out_msg = "GS primitive tap (0x93) is disabled.";
			return false;
		}
		const std::shared_ptr<const GSProbeTap::FrameSnapshot> snap = GSProbeTap::ReadLatestFrame();
		AppendGSPrimSnapshotBody(reply, snap.get(), 0u);
		return true;
	}

	bool BuildGSPrimRingFrameReply(std::vector<u8>& reply, ProbeErrorCode& out_err, std::string& out_msg)
	{
		if (!GSProbeTap::IsRingEnabled())
		{
			out_err = ProbeErrorCode::UnsupportedInMode;
			out_msg = "GS primitive ring (0xA6) is disabled.";
			return false;
		}
		GSProbeTap::RingPopResult popped = GSProbeTap::PopRingFrame();
		const GSProbeTap::FrameSnapshot* snap = (popped.has_frame && popped.frame) ? popped.frame.get() : nullptr;
		const size_t ram_len = (snap && snap->ram_blob.size() <= 65535) ? snap->ram_blob.size() : 0u;
		const size_t trailer_bytes = 4 + 4 + 8 + 2 + ram_len;
		AppendGSPrimSnapshotBody(reply, snap, trailer_bytes);
		AppendProbeValue(reply, popped.buffered_remaining);
		AppendProbeValue(reply, popped.ring_dropped_frames);
		AppendProbeValue<u64>(reply, snap ? snap->ee_cycle : 0ULL);
		AppendProbeValue<u16>(reply, static_cast<u16>(ram_len));
		if (snap && ram_len > 0)
			reply.insert(reply.end(), snap->ram_blob.begin(), snap->ram_blob.begin() + static_cast<ptrdiff_t>(ram_len));
		return true;
	}

	bool EncodeCaptureGSFrameReply(bool snap_ok, bool no_frame, u32 out_w, u32 out_h, std::vector<u32> pixels,
		size_t max_reply_bytes, std::vector<u8>& reply, ProbeErrorCode& out_err, std::string& out_msg)
	{
		out_err = ProbeErrorCode::None;
		out_msg.clear();
		if (no_frame)
		{
			out_err = ProbeErrorCode::CorruptOrInvalidState;
			out_msg = "No GS frame rendered yet.";
			return false;
		}
		if (!snap_ok || out_w == 0 || out_h == 0 || pixels.empty())
		{
			out_err = ProbeErrorCode::InternalError;
			out_msg = "Failed to capture GS frame snapshot.";
			return false;
		}
		if (out_w > 65535u || out_h > 65535u)
		{
			out_err = ProbeErrorCode::TooLarge;
			out_msg = "Captured GS frame dimensions exceed u16 wire limit.";
			return false;
		}
		RGBA8Image img(out_w, out_h, std::move(pixels));
		std::optional<std::vector<u8>> png = img.SaveToBuffer("frame.png");
		if (!png.has_value() || png->empty())
		{
			out_err = ProbeErrorCode::InternalError;
			out_msg = "Failed to encode captured GS frame as PNG.";
			return false;
		}
		if (reply.size() + 8 + png->size() > max_reply_bytes)
		{
			out_err = ProbeErrorCode::TooLarge;
			out_msg = "Encoded GS frame PNG exceeds maximum IPC reply size.";
			return false;
		}
		AppendProbeValue<u16>(reply, static_cast<u16>(out_w));
		AppendProbeValue<u16>(reply, static_cast<u16>(out_h));
		AppendProbeValue<u32>(reply, static_cast<u32>(png->size()));
		const size_t pos = reply.size();
		reply.resize(pos + png->size());
		std::memcpy(reply.data() + pos, png->data(), png->size());
		return true;
	}

	void BuildGameInfoPayload(u64 session_epoch, u32 disc_crc, u32 current_crc, std::string_view serial,
		std::string_view version, std::string_view title, std::string_view elf_path, std::vector<u8>& reply)
	{
		const std::string_view s_serial = ClampUtf8Bytes(serial, 64);
		const std::string_view s_version = ClampUtf8Bytes(version, 64);
		const std::string_view s_title = ClampUtf8Bytes(title, 255);
		const std::string_view s_elf = ClampUtf8Bytes(elf_path, 1024);
		AppendProbeValue<u64>(reply, session_epoch);
		AppendProbeValue<u32>(reply, disc_crc);
		AppendProbeValue<u32>(reply, current_crc);
		AppendProbeValue<u16>(reply, static_cast<u16>(s_serial.size()));
		AppendProbeValue<u16>(reply, static_cast<u16>(s_version.size()));
		AppendProbeValue<u16>(reply, static_cast<u16>(s_title.size()));
		AppendProbeValue<u16>(reply, static_cast<u16>(s_elf.size()));
		AppendProbeBytes(reply, s_serial.data(), s_serial.size());
		AppendProbeBytes(reply, s_version.data(), s_version.size());
		AppendProbeBytes(reply, s_title.data(), s_title.size());
		AppendProbeBytes(reply, s_elf.data(), s_elf.size());
	}

	bool ValidateFrameAdvanceRequest(std::span<const u8> args, FrameAdvanceParams& out_params,
		ProbeErrorCode& out_err, std::string& out_msg)
	{
		out_params = {};
		out_err = ProbeErrorCode::None;
		out_msg.clear();
		if (args.size() != 4)
		{
			out_err = ProbeErrorCode::InvalidArg;
			out_msg = "FrameAdvance requires 4 argument bytes.";
			return false;
		}
		const u16 num_frames = ReadProbeValue<u16>(args, 0);
		const u8 flags = args[2];
		const u8 reserved = args[3];
		if (num_frames < 1 || num_frames > 600)
		{
			out_err = ProbeErrorCode::InvalidArg;
			out_msg = "FrameAdvance num_frames must be in 1..600.";
			return false;
		}
		if ((flags & ~0x01u) != 0)
		{
			out_err = ProbeErrorCode::InvalidArg;
			out_msg = "FrameAdvance flags has unknown bits set.";
			return false;
		}
		if (reserved != 0)
		{
			out_err = ProbeErrorCode::InvalidArg;
			out_msg = "FrameAdvance reserved byte must be 0.";
			return false;
		}
		out_params.num_frames = num_frames;
		out_params.flags = flags;
		return true;
	}

	FrameAdvanceAction StepFrameAdvanceState(bool post_vsync, u64 current_epoch, u64 start_epoch,
		u32 current_non_empty_seq, u32 start_non_empty_seq, bool stop_on_non_empty_draw,
		u32& remaining_frames, u16& vsyncs_seen)
	{
		if (current_epoch != start_epoch)
			return FrameAdvanceAction::AbortEpochJump;

		if (!post_vsync)
		{
			++vsyncs_seen;
			if (remaining_frames > 0)
				--remaining_frames;
			if (remaining_frames == 0 || stop_on_non_empty_draw)
				return FrameAdvanceAction::DeferToAfterVSync;
			return FrameAdvanceAction::Continue;
		}

		if (stop_on_non_empty_draw && current_non_empty_seq != start_non_empty_seq)
			return FrameAdvanceAction::PauseNonEmptyDraw;
		if (remaining_frames == 0)
			return FrameAdvanceAction::PauseCompleted;
		return FrameAdvanceAction::Continue;
	}

	bool ShouldRunFrameAdvanceCancelCallback(u64 captured_gen, u64 current_gen, bool is_shutting_down)
	{
		return !is_shutting_down && captured_gen == current_gen;
	}

	bool IsClientSocketDisconnected(intptr_t sock)
	{
#ifdef _WIN32
		const SOCKET s = static_cast<SOCKET>(sock);
		if (s == INVALID_SOCKET)
			return true;
		WSAPOLLFD pfd{};
		pfd.fd = s;
		pfd.events = POLLRDNORM;
		const int rc = WSAPoll(&pfd, 1, 0);
		if (rc < 0)
			return WSAGetLastError() != WSAEINTR;
		if (rc == 0)
			return false;
		if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
			return true;
		if ((pfd.revents & POLLRDNORM) != 0)
		{
			u_long avail = 0;
			if (ioctlsocket(s, FIONREAD, &avail) == 0 && avail > 0)
				return false;
			char b = 0;
			const int prc = recv(s, &b, 1, MSG_PEEK);
			if (prc == 0)
				return true;
			if (prc == SOCKET_ERROR)
				return WSAGetLastError() != WSAEINTR;
		}
		return false;
#else
		const int fd = static_cast<int>(sock);
		if (fd < 0)
			return true;
		struct pollfd pfd{};
		pfd.fd = fd;
		pfd.events = POLLIN;
		const int rc = poll(&pfd, 1, 0);
		if (rc < 0)
			return errno != EINTR;
		if (rc == 0)
			return false;
		if ((pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
			return true;
		if ((pfd.revents & POLLIN) != 0)
		{
			char b = 0;
			const ssize_t prc = recv(fd, &b, 1, MSG_PEEK | MSG_DONTWAIT);
			if (prc == 0)
				return true;
			if (prc < 0)
				return errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR;
		}
		return false;
#endif
	}

	bool IsFrameAdvanceWaitActive()
	{
		return s_frame_advance_active.load(std::memory_order_acquire);
	}

	u64 GetVmControlGen()
	{
		return s_vm_control_gen.load(std::memory_order_acquire);
	}

	u64 BumpVmControlGen()
	{
		return s_vm_control_gen.fetch_add(1, std::memory_order_acq_rel) + 1;
	}

	void SetActiveFrameAdvanceWaiter(std::shared_ptr<FrameAdvanceWaiter> waiter)
	{
		const std::lock_guard lock(s_frame_advance_mutex);
		s_active_frame_advance = std::move(waiter);
		s_frame_advance_active.store(s_active_frame_advance != nullptr, std::memory_order_release);
		if (s_active_frame_advance)
			BumpVmControlGen();
	}

	void ClearActiveFrameAdvanceWaiter(const FrameAdvanceWaiter* expected)
	{
		const std::lock_guard lock(s_frame_advance_mutex);
		if (!expected || s_active_frame_advance.get() == expected)
		{
			s_active_frame_advance.reset();
			s_frame_advance_active.store(false, std::memory_order_release);
		}
	}

	void InterruptFrameAdvance(std::string_view reason, ProbeErrorCode code)
	{
		std::shared_ptr<FrameAdvanceWaiter> waiter;
		{
			const std::lock_guard lock(s_frame_advance_mutex);
			waiter = std::move(s_active_frame_advance);
			s_frame_advance_active.store(false, std::memory_order_release);
			BumpVmControlGen();
			if (!waiter)
				return;
			const std::lock_guard wlock(waiter->mutex);
			if (!waiter->done && !waiter->cancelled)
			{
				waiter->cancelled = true;
				waiter->error_code = code;
				waiter->error_msg.assign(reason.data(), reason.size());
				waiter->cv.notify_all();
			}
		}
	}

	FrameAdvanceAction StepFrameAdvanceOnVSync(u64 current_epoch)
	{
		const std::lock_guard lock(s_frame_advance_mutex);
		std::shared_ptr<FrameAdvanceWaiter> waiter = s_active_frame_advance;
		if (!waiter)
			return FrameAdvanceAction::Continue;
		const std::lock_guard wlock(waiter->mutex);
		if (waiter->done || waiter->cancelled)
			return FrameAdvanceAction::Continue;
		const FrameAdvanceAction action = StepFrameAdvanceState(
			false, current_epoch, waiter->start_epoch, 0u, 0u, waiter->stop_on_non_empty_draw,
			waiter->remaining_frames, waiter->vsyncs_seen);
		if (action == FrameAdvanceAction::AbortEpochJump)
		{
			waiter->done = true;
			waiter->error_code = ProbeErrorCode::CorruptOrInvalidState;
			waiter->error_msg = "FrameAdvance interrupted by epoch change.";
			s_active_frame_advance.reset();
			s_frame_advance_active.store(false, std::memory_order_release);
			BumpVmControlGen();
			waiter->cv.notify_all();
		}
		return action;
	}

	FrameAdvanceAction CheckFrameAdvancePostVSync(u64 current_epoch, u32 current_non_empty_seq, bool counter_is_zero)
	{
		const std::lock_guard lock(s_frame_advance_mutex);
		std::shared_ptr<FrameAdvanceWaiter> waiter = s_active_frame_advance;
		if (!waiter)
			return FrameAdvanceAction::Continue;
		const std::lock_guard wlock(waiter->mutex);
		if (waiter->done || waiter->cancelled)
			return FrameAdvanceAction::Continue;
		if (counter_is_zero)
			waiter->remaining_frames = 0;
		const FrameAdvanceAction action = StepFrameAdvanceState(
			true, current_epoch, waiter->start_epoch, current_non_empty_seq, waiter->start_non_empty_seq,
			waiter->stop_on_non_empty_draw, waiter->remaining_frames, waiter->vsyncs_seen);
		if (action == FrameAdvanceAction::AbortEpochJump)
		{
			waiter->done = true;
			waiter->error_code = ProbeErrorCode::CorruptOrInvalidState;
			waiter->error_msg = "FrameAdvance interrupted by epoch change.";
			s_active_frame_advance.reset();
			s_frame_advance_active.store(false, std::memory_order_release);
			BumpVmControlGen();
			waiter->cv.notify_all();
		}
		return action;
	}

	void NotifyFrameAdvanceFinished(u8 stop_reason, u32 pause_vsync_frame, u32 latest_frame_seq)
	{
		const std::lock_guard lock(s_frame_advance_mutex);
		std::shared_ptr<FrameAdvanceWaiter> waiter = std::move(s_active_frame_advance);
		s_frame_advance_active.store(false, std::memory_order_release);
		BumpVmControlGen();
		if (!waiter)
			return;
		const std::lock_guard wlock(waiter->mutex);
		if (!waiter->done && !waiter->cancelled)
		{
			waiter->stop_reason = stop_reason;
			waiter->pause_vsync_frame = pause_vsync_frame;
			waiter->latest_frame_seq = latest_frame_seq;
			waiter->done = true;
			waiter->cv.notify_all();
		}
	}

	void BuildSPU2ProbeStatusPayload(std::vector<u8>& reply)
	{
		const SPU2::ProbeStatus status = SPU2::GetProbeStatus();
		AppendProbeValue<u16>(reply, 1); // Wire layout version.
		AppendProbeValue<u8>(reply, static_cast<u8>(status.active_tap));
		AppendProbeValue<u8>(reply, static_cast<u8>(status.last_tap));
		AppendProbeValue<u8>(reply, static_cast<u8>(status.stop_reason));
		AppendProbeValue<u8>(reply, status.flags);
		AppendProbeValue<u16>(reply, 0); // reserved
		AppendProbeValue<u64>(reply, GetSessionEpoch());
		AppendProbeValue<u64>(reply, status.observed_lost_frames);
		AppendProbeValue<u32>(reply, status.spu2_epoch);
		AppendProbeValue<u32>(reply, status.reset_count);
		AppendProbeValue<u32>(reply, status.fault_count);
		AppendProbeValue<u32>(reply, status.buffered_frames);
		AppendProbeValue<u32>(reply, status.capacity_frames);
		AppendProbeValue<u32>(reply, status.first_tick);
		AppendProbeValue<u32>(reply, status.next_tick);
		AppendProbeValue<u32>(reply, status.fault_tick);
		AppendProbeValue<u32>(reply, status.current_tick);
		AppendProbeValue<u32>(reply, status.voice_event_count);
		AppendProbeValue<u32>(reply, status.lost_voice_events);
	}

	bool ValidateSpeedModeRequest(u8 mode, u8 flags, float scalar, bool hardcore_active,
		float current_nominal, float current_turbo, float current_slomo, ProbeErrorCode& out_err)
	{
		out_err = ProbeErrorCode::None;
		if (mode > static_cast<u8>(LimiterModeType::Unlimited) || (flags & ~0x01u) != 0)
		{
			out_err = ProbeErrorCode::InvalidArg;
			return false;
		}
		const bool apply_scalar = (flags & 0x01u) != 0;
		const auto limiter = static_cast<LimiterModeType>(mode);
		if (apply_scalar)
		{
			if (limiter == LimiterModeType::Unlimited || !std::isfinite(scalar) || scalar < 0.05f || scalar > 10.0f)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
		}
		if (hardcore_active && limiter != LimiterModeType::Unlimited)
		{
			float effective_scalar = 1.0f;
			if (apply_scalar)
				effective_scalar = scalar;
			else if (limiter == LimiterModeType::Nominal)
				effective_scalar = current_nominal;
			else if (limiter == LimiterModeType::Turbo)
				effective_scalar = current_turbo;
			else if (limiter == LimiterModeType::Slomo)
				effective_scalar = current_slomo;
			if (effective_scalar < 1.0f)
			{
				out_err = ProbeErrorCode::UnsupportedInMode;
				return false;
			}
		}
		return true;
	}

	void SaveSpeedOverrideIfInactive()
	{
		const std::lock_guard lock(s_speed_override_mutex);
		if (s_speed_override.active)
			return;
		s_speed_override.active = true;
		s_speed_override.mode = VMManager::GetLimiterMode();
		s_speed_override.nominal = EmuConfig.EmulationSpeed.NominalScalar;
		s_speed_override.turbo = EmuConfig.EmulationSpeed.TurboScalar;
		s_speed_override.slomo = EmuConfig.EmulationSpeed.SlomoScalar;
	}

	void RestoreSpeedOverrideIfActive()
	{
		SpeedOverrideState snap;
		{
			const std::lock_guard lock(s_speed_override_mutex);
			if (!s_speed_override.active)
				return;
			snap = s_speed_override;
			s_speed_override.active = false;
		}
		EmuConfig.EmulationSpeed.NominalScalar = snap.nominal;
		EmuConfig.EmulationSpeed.TurboScalar = snap.turbo;
		EmuConfig.EmulationSpeed.SlomoScalar = snap.slomo;
		if (VMManager::HasValidVM())
		{
			VMManager::SetLimiterMode(snap.mode);
			VMManager::UpdateTargetSpeed();
		}
	}

	bool ValidateSaveLoadSyncRequest(std::span<const u8> args, bool is_load,
		SaveLoadSyncParams& out_params, ProbeErrorCode& out_err)
	{
		out_params = {};
		out_err = ProbeErrorCode::None;
		if (args.size() < 8)
		{
			out_err = ProbeErrorCode::InvalidArg;
			return false;
		}
		const u8 target_kind = args[0];
		const u8 flags = args[1];
		const s32 slot_or_reserved = ReadProbeValue<s32>(args, 2);
		const u16 path_len = ReadProbeValue<u16>(args, 6);
		if ((flags & ~0x01u) != 0 || args.size() != 8 + static_cast<size_t>(path_len))
		{
			out_err = ProbeErrorCode::InvalidArg;
			return false;
		}
		const bool backup = (flags & 0x01u) != 0;
		if (target_kind == 0)
		{
			if (slot_or_reserved < 0 || slot_or_reserved > VMManager::NUM_SAVE_STATE_SLOTS || path_len != 0)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			out_params.target_kind = 0;
			out_params.backup = backup;
			out_params.slot = slot_or_reserved;
			return true;
		}
		if (target_kind == 1)
		{
			if (slot_or_reserved != 0 || path_len == 0 || path_len > 512 || (is_load && backup))
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			const std::string_view path_view(reinterpret_cast<const char*>(args.data() + 8), path_len);
			if (path_view.find('\0') != std::string_view::npos)
			{
				out_err = ProbeErrorCode::InvalidArg;
				return false;
			}
			out_params.target_kind = 1;
			out_params.backup = backup;
			out_params.slot = -1;
			out_params.path.assign(path_view.data(), path_view.size());
			return true;
		}
		out_err = ProbeErrorCode::InvalidArg;
		return false;
	}

	void CancelPendingDisconnectCleanup()
	{
		std::shared_ptr<DisconnectCleanupRequest> req;
		{
			const std::lock_guard lock(s_cleanup_mutex);
			req = s_pending_cleanup;
		}
		if (!req)
			return;
		const std::lock_guard lock(req->mutex);
		req->cancelled = true;
		req->cv.notify_all();
	}

	bool RunCancellableDisconnectCleanup(
		const std::function<void(std::shared_ptr<DisconnectCleanupRequest>)>& schedule,
		std::chrono::milliseconds timeout,
		const std::atomic_bool* stop_flag)
	{
		auto req = std::make_shared<DisconnectCleanupRequest>();
		{
			const std::lock_guard lock(s_cleanup_mutex);
			if (stop_flag && stop_flag->load(std::memory_order_acquire))
				return false;
			s_pending_cleanup = req;
		}
		schedule(req);
		bool ok = false;
		{
			std::unique_lock lock(req->mutex);
			req->cv.wait_for(lock, timeout, [&req, stop_flag] {
				return req->done || req->cancelled || (stop_flag && stop_flag->load(std::memory_order_acquire));
			});
			if (!req->done)
				req->cancelled = true;
			ok = req->done && !req->cancelled;
		}
		{
			const std::lock_guard lock(s_cleanup_mutex);
			if (s_pending_cleanup == req)
				s_pending_cleanup.reset();
		}
		return ok;
	}

	static IPCBuffer ParseProbeCommand(std::span<const u8> command)
	{
		if (command.empty())
			return {5, MakeFailIPC(s_ret_buffer)};

		const auto op = static_cast<ProbeOpcode>(command.front());
		const u8 op_byte = static_cast<u8>(op);
		if (op == ProbeOpcode::GetProbeCapabilities)
		{
			if (command.size() != 1)
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte, "GetProbeCapabilities takes no arguments.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			std::vector<u8> reply(5);
			BuildProbeCapabilitiesPayload(reply);
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}
		if (op == ProbeOpcode::GetLastProbeError)
		{
			if (command.size() > 2 || (command.size() == 2 && command[1] > 1u))
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte, "Invalid GetLastProbeError arguments.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const bool clear_after = (command.size() == 2 && command[1] == 1u);
			std::vector<u8> reply(5);
			BuildLastProbeErrorPayload(reply, clear_after);
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}
		if (op == ProbeOpcode::SetProbeOverlay || op == ProbeOpcode::PollProbeOverlay ||
			op == ProbeOpcode::SetProbeOverlayControls || op == ProbeOpcode::PollProbeOverlayControls)
		{
			std::vector<u8> reply(5);
			if (!ParseOverlayCommandDirect(command, reply))
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte, "Invalid overlay command.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}
		if (op == ProbeOpcode::ReadGSPrimFrame || op == ProbeOpcode::ReadGSPrimRingFrame)
		{
			if (command.size() != 1)
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte,
					op == ProbeOpcode::ReadGSPrimFrame ? "ReadGSPrimFrame takes no arguments." : "ReadGSPrimRingFrame takes no arguments.",
					GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			if (!VMManager::HasValidVM())
			{
				SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "Virtual machine is not running.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			std::vector<u8> reply(5);
			ProbeErrorCode err = ProbeErrorCode::None;
			std::string msg;
			const bool ok = (op == ProbeOpcode::ReadGSPrimFrame) ?
								BuildGSPrimFrameReply(reply, err, msg) :
								BuildGSPrimRingFrameReply(reply, err, msg);
			if (!ok)
			{
				SetLastProbeError(err, op_byte, msg.empty() ? "GS prim read failed." : msg, GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}
		if (op == ProbeOpcode::CaptureGSFrame)
		{
			if (command.size() != 6)
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte, "CaptureGSFrame requires 5 argument bytes.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const u8 flags = command[5];
			if ((flags & ~0x03u) != 0)
			{
				SetLastProbeError(ProbeErrorCode::InvalidArg, op_byte, "CaptureGSFrame flags bits outside 0x03 are unsupported.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			if (!VMManager::HasValidVM())
			{
				SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "Virtual machine is not running.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const auto args = command.subspan(1);
			const u16 req_w = ReadProbeValue<u16>(args, 0);
			const u16 req_h = ReadProbeValue<u16>(args, 2);
			const bool apply_aspect = (flags & 0x01u) != 0;
			const bool crop_borders = (flags & 0x02u) != 0;

			struct CaptureSnapshotRequest
			{
				std::mutex mutex;
				std::condition_variable completed;
				bool done = false;
				bool cancelled = false;
				bool snap_ok = false;
				bool no_frame = false;
				u32 out_w = 0;
				u32 out_h = 0;
				std::vector<u32> pixels;
			};
			auto request = std::make_shared<CaptureSnapshotRequest>();
			{
				const std::lock_guard cleanup_lock(s_cleanup_mutex);
				if (s_end.load(std::memory_order_acquire))
				{
					SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "PINE server is shutting down.", GetSessionEpoch());
					return {5, MakeFailIPC(s_ret_buffer)};
				}
				s_cancel_inflight_command = [request] {
					const std::lock_guard lock(request->mutex);
					request->cancelled = true;
					request->completed.notify_all();
				};
			}
			Host::RunOnCPUThread([request, req_w, req_h, apply_aspect, crop_borders] {
				{
					const std::lock_guard lock(request->mutex);
					if (request->cancelled || s_end.load(std::memory_order_acquire))
						return;
				}
				u32 out_w = 0;
				u32 out_h = 0;
				std::vector<u32> pixels;
				bool no_frame = false;
				const bool snap_ok = MTGS::SaveMemorySnapshot(
					req_w, req_h, apply_aspect, crop_borders,
					&out_w, &out_h, &pixels,
					0xFF000000u, &no_frame);
				{
					const std::lock_guard lock(request->mutex);
					if (request->cancelled || s_end.load(std::memory_order_acquire))
						return;
					request->snap_ok = snap_ok;
					request->no_frame = no_frame;
					request->out_w = out_w;
					request->out_h = out_h;
					request->pixels = std::move(pixels);
					request->done = true;
					request->completed.notify_one();
				}
			});

			std::unique_lock lock(request->mutex);
			const bool finished = request->completed.wait_for(lock, std::chrono::milliseconds(8000), [&request] {
				return request->done || request->cancelled || s_end.load(std::memory_order_acquire);
			});
			const bool done = request->done;
			const bool shutdown_now = s_end.load(std::memory_order_acquire) || request->cancelled;
			if (!done)
				request->cancelled = true;
			lock.unlock();
			{
				const std::lock_guard cleanup_lock(s_cleanup_mutex);
				s_cancel_inflight_command = nullptr;
			}
			if (!finished || !done)
			{
				SetLastProbeError(
					shutdown_now ? ProbeErrorCode::VmNotRunning : ProbeErrorCode::Timeout,
					op_byte,
					shutdown_now ? "PINE server is shutting down." : "Timed out waiting for GS snapshot on CPU thread.",
					GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}

			std::vector<u8> reply(5);
			ProbeErrorCode err = ProbeErrorCode::None;
			std::string msg;
			if (!EncodeCaptureGSFrameReply(request->snap_ok, request->no_frame, request->out_w, request->out_h,
					std::move(request->pixels), MAX_IPC_RETURN_SIZE - 64, reply, err, msg))
			{
				SetLastProbeError(err, op_byte, msg.empty() ? "CaptureGSFrame failed." : msg, GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}
		if (op == ProbeOpcode::FrameAdvance)
		{
			FrameAdvanceParams params{};
			ProbeErrorCode val_err = ProbeErrorCode::None;
			std::string val_msg;
			if (!ValidateFrameAdvanceRequest(command.subspan(1), params, val_err, val_msg))
			{
				SetLastProbeError(val_err, op_byte, val_msg, GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			if (!VMManager::HasValidVM())
			{
				SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "Virtual machine is not running.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}

			auto waiter = std::make_shared<FrameAdvanceWaiter>();
			const u64 run_id = s_next_frame_advance_id.fetch_add(1, std::memory_order_relaxed);
			{
				const std::lock_guard cleanup_lock(s_cleanup_mutex);
				if (s_end.load(std::memory_order_acquire))
				{
					SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "PINE server is shutting down.", GetSessionEpoch());
					return {5, MakeFailIPC(s_ret_buffer)};
				}
				// Lock order invariant: s_cleanup_mutex -> waiter->mutex (never touch s_frame_advance_mutex here).
				s_cancel_inflight_command = [waiter] {
					const std::lock_guard wlock(waiter->mutex);
					waiter->cancelled = true;
					waiter->cv.notify_all();
				};
			}

			Host::RunOnCPUThread([waiter, params, run_id] {
				const bool has_vm = VMManager::HasValidVM();
				const VMState vm_state = has_vm ? VMManager::GetState() : VMState::Shutdown;
				const bool hardcore = has_vm && Achievements::IsHardcoreModeActive();
				const bool need_gs_tap = (params.flags & 0x01u) != 0;
				const bool gs_tap_on = GSProbeTap::IsEnabled();

				bool started = false;
				{
					// Lock order invariant: s_frame_advance_mutex -> waiter->mutex.
					const std::lock_guard flock(s_frame_advance_mutex);
					const std::lock_guard wlock(waiter->mutex);
					if (waiter->cancelled || s_end.load(std::memory_order_acquire))
						return;
					if (!has_vm)
					{
						waiter->error_code = ProbeErrorCode::VmNotRunning;
						waiter->error_msg = "Virtual machine is not running.";
						waiter->done = true;
						waiter->cv.notify_all();
						return;
					}
					if (vm_state != VMState::Paused)
					{
						waiter->error_code = ProbeErrorCode::UnsupportedInMode;
						waiter->error_msg = "VM must be paused before calling FrameAdvance.";
						waiter->done = true;
						waiter->cv.notify_all();
						return;
					}
					if (hardcore)
					{
						waiter->error_code = ProbeErrorCode::UnsupportedInMode;
						waiter->error_msg = "FrameAdvance is disabled in Hardcore Mode.";
						waiter->done = true;
						waiter->cv.notify_all();
						return;
					}
					if (need_gs_tap && !gs_tap_on)
					{
						waiter->error_code = ProbeErrorCode::UnsupportedInMode;
						waiter->error_msg = "stop_on_non_empty_draw requires GS prim tap (0x93) to be enabled.";
						waiter->done = true;
						waiter->cv.notify_all();
						return;
					}
					if (s_active_frame_advance)
					{
						waiter->error_code = ProbeErrorCode::Busy;
						waiter->error_msg = "Another FrameAdvance request is already active.";
						waiter->done = true;
						waiter->cv.notify_all();
						return;
					}
					waiter->run_id = run_id;
					waiter->start_epoch = GetSessionEpoch();
					waiter->start_non_empty_seq = GSProbeTap::GetLatestNonEmptyFrameSeq();
					waiter->remaining_frames = params.num_frames;
					waiter->vsyncs_seen = 0;
					waiter->stop_on_non_empty_draw = need_gs_tap;
					// Bump generation inside s_frame_advance_mutex before publishing so any server-side
					// timeout/disconnect observing was_active==true captures the new gen and cannot be fenced out.
					BumpVmControlGen();
					s_active_frame_advance = waiter;
					s_frame_advance_active.store(true, std::memory_order_release);
					started = true;
				}
				if (started)
				{
					bool still_valid = false;
					{
						const std::lock_guard wlock(waiter->mutex);
						still_valid = !waiter->cancelled && !s_end.load(std::memory_order_acquire);
					}
					if (still_valid)
						VMManager::StartProbeFrameAdvance(params.num_frames, run_id);
				}
			});

			const auto server_timeout = std::chrono::milliseconds(
				std::clamp<int>(static_cast<int>(params.num_frames) * 50, 5000, 30000));
			const auto deadline = std::chrono::steady_clock::now() + server_timeout;
			bool disconnected = false;
			while (!s_end.load(std::memory_order_acquire))
			{
				const auto now = std::chrono::steady_clock::now();
				if (now >= deadline)
					break;
				const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now);
				const auto slice = std::min(std::chrono::milliseconds(50), std::max(std::chrono::milliseconds(1), remaining));
				std::unique_lock wlock(waiter->mutex);
				const bool signaled = waiter->cv.wait_for(wlock, slice, [&waiter] {
					return waiter->done || waiter->cancelled || s_end.load(std::memory_order_acquire);
				});
				if (signaled)
					break;
				wlock.unlock();
				if (s_end.load(std::memory_order_acquire))
					break;
				if (IsClientSocketDisconnected(static_cast<intptr_t>(s_msgsock)))
				{
					if (!s_end.load(std::memory_order_acquire))
						disconnected = true;
					break;
				}
			}
			{
				const std::lock_guard cleanup_lock(s_cleanup_mutex);
				s_cancel_inflight_command = nullptr;
			}

			bool ok = false;
			u8 stop_reason = 0;
			u16 frames_elapsed = 0;
			u32 vsync_frame = 0;
			u32 latest_frame_seq = 0;
			u64 session_epoch = 0;
			ProbeErrorCode out_err = ProbeErrorCode::None;
			std::string out_msg;
			bool need_cancel_cb = false;
			u64 captured_gen = 0;
			{
				const std::lock_guard flock(s_frame_advance_mutex);
				const std::lock_guard wlock(waiter->mutex);
				const bool was_active = (s_active_frame_advance.get() == waiter.get());
				if (waiter->done && waiter->error_code == ProbeErrorCode::None && !waiter->cancelled)
				{
					ok = true;
					stop_reason = waiter->stop_reason;
					frames_elapsed = waiter->vsyncs_seen;
					vsync_frame = waiter->pause_vsync_frame;
					latest_frame_seq = waiter->latest_frame_seq;
					session_epoch = waiter->start_epoch;
				}
				else if (waiter->done || (waiter->cancelled && waiter->error_code != ProbeErrorCode::None))
				{
					out_err = waiter->error_code;
					out_msg = waiter->error_msg;
				}
				else
				{
					const bool shutdown_now = s_end.load(std::memory_order_acquire) || waiter->cancelled;
					waiter->cancelled = true;
					captured_gen = GetVmControlGen();
					if (was_active)
					{
						s_active_frame_advance.reset();
						s_frame_advance_active.store(false, std::memory_order_release);
						need_cancel_cb = !shutdown_now;
					}
					if (shutdown_now)
					{
						out_err = ProbeErrorCode::VmNotRunning;
						out_msg = "PINE server is shutting down.";
					}
					else if (disconnected)
					{
						out_err = ProbeErrorCode::IoError;
						out_msg = "Client disconnected during FrameAdvance.";
					}
					else
					{
						out_err = ProbeErrorCode::Timeout;
						out_msg = "Timed out waiting for FrameAdvance to complete.";
					}
				}
			}
			if (need_cancel_cb)
			{
				Host::RunOnCPUThread([captured_gen, run_id] {
					if (!ShouldRunFrameAdvanceCancelCallback(captured_gen, GetVmControlGen(), s_end.load(std::memory_order_acquire)))
						return;
					VMManager::CancelFrameAdvance(run_id);
					if (VMManager::GetState() == VMState::Running)
						VMManager::PauseForProbeFrameAdvanceCancel();
				});
			}
			if (!ok)
			{
				SetLastProbeError(out_err, op_byte, out_msg.empty() ? "FrameAdvance failed." : out_msg, GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}

			std::vector<u8> reply(5);
			AppendProbeValue<u8>(reply, stop_reason);
			AppendProbeValue<u8>(reply, 0);
			AppendProbeValue<u16>(reply, frames_elapsed);
			AppendProbeValue<u32>(reply, vsync_frame);
			AppendProbeValue<u32>(reply, latest_frame_seq);
			AppendProbeValue<u64>(reply, session_epoch);
			const u32 size = static_cast<u32>(reply.size());
			MakeOkIPC(reply, size);
			return {static_cast<int>(size), std::move(reply)};
		}

		const size_t max_cmd_size =
			(op == ProbeOpcode::WriteMemoryBulk) ? (MAX_IPC_SIZE - 4) :
			((op == ProbeOpcode::SetPadSchedule || op == ProbeOpcode::SaveStateSync || op == ProbeOpcode::LoadStateSync) ? 1024 :
			((op == ProbeOpcode::SetGSPrimRing) ? 128 : 32));
		if (command.size() > max_cmd_size)
		{
			SetLastProbeError(ProbeErrorCode::TooLarge, op_byte, "Probe command exceeds maximum size.", GetSessionEpoch());
			return {5, MakeFailIPC(s_ret_buffer)};
		}
		if (!VMManager::HasValidVM())
		{
			SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "Virtual machine is not running.", GetSessionEpoch());
			return {5, MakeFailIPC(s_ret_buffer)};
		}

		struct Request
		{
			std::mutex mutex;
			std::condition_variable completed;
			bool done = false;
			bool cancelled = false;
			bool ok = false;
			ProbeErrorCode error_code = ProbeErrorCode::None;
			std::string error_msg;
			std::vector<u8> reply = std::vector<u8>(5);
		};
		auto request = std::make_shared<Request>();
		{
			const std::lock_guard cleanup_lock(s_cleanup_mutex);
			if (s_end.load(std::memory_order_acquire))
			{
				SetLastProbeError(ProbeErrorCode::VmNotRunning, op_byte, "PINE server is shutting down.", GetSessionEpoch());
				return {5, MakeFailIPC(s_ret_buffer)};
			}
			s_cancel_inflight_command = [request] {
				const std::lock_guard lock(request->mutex);
				request->cancelled = true;
				request->completed.notify_all();
			};
		}
		Host::RunOnCPUThread([request, bytes = std::vector<u8>(command.begin(), command.end())] {
			const std::lock_guard lock(request->mutex);
			if (request->cancelled || s_end.load(std::memory_order_acquire))
				return;
			request->ok = ExecuteProbeCommand(bytes, request->reply, request->error_code, request->error_msg);
			request->done = true;
			request->completed.notify_one();
		});

		// The emulation thread may be stopping PINE and waiting to join this thread.
		std::unique_lock lock(request->mutex);
		const auto wait_ms =
			(op == ProbeOpcode::SaveStateSync || op == ProbeOpcode::LoadStateSync) ? std::chrono::milliseconds(15000) :
			((op == ProbeOpcode::SaveRamSnapshot || op == ProbeOpcode::LoadRamSnapshot) ? std::chrono::milliseconds(5000) :
			std::chrono::milliseconds(2500));
		const bool finished = request->completed.wait_for(lock, wait_ms, [&request] {
			return request->done || request->cancelled || s_end.load(std::memory_order_acquire);
		});
		const bool done = request->done;
		const bool shutdown_now = s_end.load(std::memory_order_acquire) || request->cancelled;
		if (!done)
			request->cancelled = true;
		lock.unlock();
		{
			const std::lock_guard cleanup_lock(s_cleanup_mutex);
			s_cancel_inflight_command = nullptr;
		}
		if (!finished || !done)
		{
			SetLastProbeError(
				shutdown_now ? ProbeErrorCode::VmNotRunning : ProbeErrorCode::Timeout,
				op_byte,
				shutdown_now ? "PINE server is shutting down." : "Timed out waiting for CPU thread.",
				GetSessionEpoch());
			return {5, MakeFailIPC(s_ret_buffer)};
		}
		if (!request->ok)
		{
			SetLastProbeError(request->error_code, op_byte, request->error_msg.empty() ? "Probe command rejected." : request->error_msg, GetSessionEpoch());
			return {5, MakeFailIPC(s_ret_buffer)};
		}

		const u32 size = static_cast<u32>(request->reply.size());
		MakeOkIPC(request->reply, size);
		return {static_cast<int>(size), std::move(request->reply)};
	}
} // namespace PINEServer

void PINEServer::MainLoop()
{
	Threading::SetNameOfCurrentThread("PINE Server");

	while (!s_end.load(std::memory_order_acquire))
	{
		if (!AcceptClient())
			continue;

		bool used_probe = false;
		ClientLoop(used_probe);
		ClearLastProbeError();
		if (used_probe)
		{
			ProbeOverlayUI::Clear();
			GSProbeTap::SetConfig(false, 0x7F, 0, 1024);
			GSProbeTap::SetRingConfig(false, 0, false, nullptr);
			ClearRingRamConfig();
			ClearAllRamSnapshots();
			ResetProbeWatches(true);
			if (!s_end.load(std::memory_order_acquire))
			{
				RunCancellableDisconnectCleanup(
					[](const std::shared_ptr<DisconnectCleanupRequest>& req) {
						Host::RunOnCPUThread([req] {
							const std::lock_guard lock(req->mutex);
							if (req->cancelled || s_end.load(std::memory_order_acquire))
								return;
							RestoreSpeedOverrideIfActive();
							SPU2::ResetProbe();
							Pad::ResetAllProbePadStateOnDiscontinuity();
							u8 active_tmp = 0;
							u8 state_tmp = 0;
							ProbeEETrace::ResetExecTaps(true, active_tmp, state_tmp);
							ProbeEETrace::ResetHwWatchpoints(true, active_tmp, state_tmp);
							req->done = true;
							req->cv.notify_one();
						});
					},
					std::chrono::milliseconds(2500),
					&s_end);
			}
		}

		Console.WriteLn("PINE: Client disconnected.");
		safe_close_portable(s_msgsock);
	}
}

void PINEServer::ClientLoop(bool& used_probe)
{
	while (!s_end.load(std::memory_order_acquire))
	{
		u32 receive_length = 0;
		u32 end_length = 4;
		const std::span<u8> ipc_buffer_span(s_ipc_buffer);

		// while we haven't received the entire packet, maybe due to
		// socket datagram splittage, we continue to read
		while (receive_length < end_length)
		{
			const auto tmp_length = read_portable(s_msgsock, &ipc_buffer_span[receive_length], end_length - receive_length);

			// we recreate the socket if an error happens
			if (tmp_length <= 0)
				return;

			receive_length += static_cast<u32>(tmp_length);

			// if we got at least the final size then update
			if (end_length == 4 && receive_length >= 4)
			{
				const u32 frame_length = FromSpan<u32>(ipc_buffer_span, 0);
				// Reject out-of-bounds/malformed frames and close the desynchronized socket.
				if (!ValidateFrameLength(frame_length))
					return;
				end_length = frame_length;
			}
		}
		PINEServer::IPCBuffer res;

		// we remove 4 bytes to get the message size out of the IPC command
		// size in ParseCommand.
		if (receive_length != 0)
		{
			const auto command = ipc_buffer_span.subspan(4, end_length - 4);
			if (!command.empty() && IsProbeOpcode(command.front()))
			{
				if (!IsReadOnlyProbeCommand(command))
					used_probe = true;
				res = ParseProbeCommand(command);
			}
			else
				res = ParseCommand(command, s_ret_buffer, static_cast<u32>(command.size()));

			for (int sent = 0; sent < res.size;)
			{
				const auto count = write_portable(s_msgsock, res.buffer.data() + sent, res.size - sent);
				if (count <= 0)
					return;
				sent += static_cast<int>(count);
			}
		}
	}
}

void PINEServer::Deinitialize()
{
	std::function<void()> cancel_inflight;
	{
		const std::lock_guard lock(s_cleanup_mutex);
		s_end.store(true, std::memory_order_release);
		cancel_inflight = std::move(s_cancel_inflight_command);
	}
	if (cancel_inflight)
		cancel_inflight();
	CancelPendingDisconnectCleanup();

#ifndef _WIN32
	if (!s_socket_name.empty())
	{
		unlink(s_socket_name.c_str());
		s_socket_name = {};
	}
#endif

	// shutdown() is needed, otherwise accept() will still block.
#ifdef _WIN32
	if (s_sock != INVALID_SOCKET)
		shutdown(s_sock, SD_BOTH);
#else
	if (s_sock >= 0)
		shutdown(s_sock, SHUT_RDWR);
#endif

	safe_close_portable(s_sock);
	safe_close_portable(s_msgsock);

	if (s_thread.joinable())
		s_thread.join();

	RestoreSpeedOverrideIfActive();
	ClearLastProbeError();
	ClearRingRamConfig();
	ClearAllRamSnapshots();
}

PINEServer::IPCBuffer PINEServer::ParseCommand(std::span<u8> buf, std::vector<u8>& ret_buffer, u32 buf_size)
{
	u32 ret_cnt = 5;
	u32 buf_cnt = 0;

	while (buf_cnt < buf_size)
	{
		if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
			return IPCBuffer{5, MakeFailIPC(ret_buffer)};
		buf_cnt++;
		// example IPC messages: MsgRead/Write
		// refer to the client doc for more info on the format
		//         IPC Message event (1 byte)
		//         |  Memory address (4 byte)
		//         |  |           argument (VLE)
		//         |  |           |
		// format: XX YY YY YY YY ZZ ZZ ZZ ZZ
		//        reply code: 00 = OK, FF = NOT OK
		//        |  return value (VLE)
		//        |  |
		// reply: XX ZZ ZZ ZZ ZZ
		switch ((IPCCommand)buf[buf_cnt - 1])
		{
			case MsgRead8:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 1, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u8 res = vtlb_ramRead<mem8_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 1;
				buf_cnt += 4;
				break;
			}
			case MsgRead16:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 2, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u16 res = vtlb_ramRead<mem16_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 2;
				buf_cnt += 4;
				break;
			}
			case MsgRead32:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u32 res = vtlb_ramRead<mem32_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 4;
				buf_cnt += 4;
				break;
			}
			case MsgRead64:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4, ret_cnt, 8, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				const u64 res = vtlb_ramRead<mem64_t>(a);
				ToResultVector(ret_buffer, res, ret_cnt);
				ret_cnt += 8;
				buf_cnt += 4;
				break;
			}
			case MsgWrite8:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem8_t>(a, FromSpan<u8>(buf, buf_cnt + 4));
				buf_cnt += 5;
				break;
			}
			case MsgWrite16:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 2 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem16_t>(a, FromSpan<u16>(buf, buf_cnt + 4));
				buf_cnt += 6;
				break;
			}
			case MsgWrite32:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 4 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem32_t>(a, FromSpan<u32>(buf, buf_cnt + 4));
				buf_cnt += 8;
				break;
			}
			case MsgWrite64:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 8 + 4, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				const u32 a = FromSpan<u32>(buf, buf_cnt);
				vtlb_ramWrite<mem64_t>(a, FromSpan<u64>(buf, buf_cnt + 4));
				buf_cnt += 12;
				break;
			}
			case MsgVersion:
			{
				u32 size = strlen(BuildVersion::GitRev) + 7;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				snprintf(reinterpret_cast<char*>(&ret_buffer[ret_cnt]), size, "PCSX2 %s", BuildVersion::GitRev);
				ret_cnt += size;
				break;
			}
			case MsgSaveState:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				Host::RunOnCPUThread([slot = FromSpan<u8>(buf, buf_cnt)] {
					VMManager::SaveStateToSlot(slot, true, [slot](const std::string& error) {
						SaveState_ReportSaveErrorOSD(error, slot);
					});
				});
				buf_cnt += 1;
				break;
			}
			case MsgLoadState:
			{
				if (!VMManager::HasValidVM())
					goto error;
				if (!SafetyChecks(buf_cnt, 1, ret_cnt, 0, buf_size)) [[unlikely]]
					goto error;
				Host::RunOnCPUThread([slot = FromSpan<u8>(buf, buf_cnt)] {
					Error state_error;
					if (!VMManager::LoadStateFromSlot(slot, false, &state_error))
						SaveState_ReportLoadErrorOSD(state_error.GetDescription(), slot, false);
				});
				buf_cnt += 1;
				break;
			}
			case MsgTitle:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string gameName = VMManager::GetTitle(false);
				const u32 size = gameName.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], gameName.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgID:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string gameSerial = VMManager::GetDiscSerial();
				const u32 size = gameSerial.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], gameSerial.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgUUID:
			{
				if (!VMManager::HasValidVM())
					goto error;
				const std::string crc = fmt::format("{:08x}", VMManager::GetDiscCRC());
				const u32 size = crc.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], crc.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgGameVersion:
			{
				if (!VMManager::HasValidVM())
					goto error;

				const std::string ElfVersion = VMManager::GetDiscVersion();
				const u32 size = ElfVersion.size() + 1;
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, size + 4, buf_size)) [[unlikely]]
					goto error;
				ToResultVector(ret_buffer, size, ret_cnt);
				ret_cnt += 4;
				memcpy(&ret_buffer[ret_cnt], ElfVersion.c_str(), size);
				ret_cnt += size;
				break;
			}
			case MsgStatus:
			{
				if (!SafetyChecks(buf_cnt, 0, ret_cnt, 4, buf_size)) [[unlikely]]
					goto error;
				EmuStatus status;

				switch (VMManager::GetState())
				{
					case VMState::Running:
						status = EmuStatus::Running;
						break;
					case VMState::Paused:
						status = EmuStatus::Paused;
						break;
					default:
						status = EmuStatus::Shutdown;
						break;
				}

				ToResultVector(ret_buffer, status, ret_cnt);
				ret_cnt += 4;
				break;
			}
			default:
			{
			error:
				return IPCBuffer{5, MakeFailIPC(ret_buffer)};
			}
		}
	}
	return IPCBuffer{(int)ret_cnt, MakeOkIPC(ret_buffer, ret_cnt)};
}
