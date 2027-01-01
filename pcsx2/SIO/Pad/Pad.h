// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "Config.h"
#include "Input/InputManager.h"
#include "SIO/Pad/PadTypes.h"

#include <memory>
#include <span>
#include <string>

class PadBase;

enum class GenericInputBinding : u8;
class SettingsInterface;
class StateWrapper;

namespace Pad
{
	constexpr size_t DEFAULT_EJECT_TICKS = 50;

	bool Initialize();
	void Shutdown();

	// Returns the default type for the specified port.
	Pad::ControllerType GetDefaultPadType(u32 pad);

	// Reloads configuration.
	void LoadConfig(const SettingsInterface& si);

	// Restores default configuration.
	void SetDefaultControllerConfig(SettingsInterface& si);
	void SetDefaultHotkeyConfig(SettingsInterface& si);

	// Clears all bindings for a given port.
	void ClearPortBindings(SettingsInterface& si, u32 port);

	// Copies pad configuration from one interface (ini) to another.
	void CopyConfiguration(SettingsInterface* dest_si, const SettingsInterface& src_si, bool copy_pad_config = true,
		bool copy_pad_bindings = true, bool copy_hotkey_bindings = true);

	// Returns a list of controller type names. Pair of [name, display name].
	const std::vector<std::pair<const char*, const char*>> GetControllerTypeNames();

	// Returns general information for the specified controller type.
	const ControllerInfo* GetControllerInfo(Pad::ControllerType type);
	const ControllerInfo* GetControllerInfoByName(const std::string_view name);

	// Returns controller info based on the type in the config.
	// Needed because we can't just read EmuConfig when altering input profiles.
	const ControllerInfo* GetConfigControllerType(const SettingsInterface& si, const char* section, u32 port);

	// Performs automatic controller mapping with the provided list of generic mappings.
	bool MapController(
		SettingsInterface& si, u32 controller, const std::vector<std::pair<GenericInputBinding, std::string>>& mapping);

	// Returns a list of input profiles available.
	std::vector<std::string> GetInputProfileNames();
	std::string GetConfigSection(u32 pad_index);

	bool HasConnectedPad(u8 unifiedSlot);

	PadBase* GetPad(u8 port, u8 slot);
	PadBase* GetPad(const u8 unifiedSlot);

	// Sets the specified bind on a controller to the specified pressure (normalized to 0..1).
	void SetControllerState(u32 controller, u32 bind, float value);

	// Resets all input binds on a controller to their default state.
	void ResetControllerInputs(u32 controller);
	void ResetAllControllerInputs();

	bool Freeze(StateWrapper& sw);

	// Sets the state of the specified macro button.
	void SetMacroButtonState(InputBindingKey& key, u32 pad, u32 index, bool state);
	void UpdateMacroButtons();

	struct ProbePadEvent
	{
		u64 poll_index;
		u32 vsync_count;
		u32 run_id;
		u16 buttons_active_low;
		u8 rx;
		u8 ry;
		u8 lx;
		u8 ly;
		u8 state; // 0 = neutral/host, 1 = override active, 2 = scheduled release edge
		u8 pad_mode;
		u8 l1_pressure; // actual byte returned at commandBytesReceived == 17 (0 if not requested)
		u8 l1_pressure_sent; // 1 if commandBytesReceived == 17 was requested in this poll, else 0
	};

	struct ProbePadScheduleResult
	{
		u64 anchor_poll;
		u64 start_poll;
		u64 end_poll;
		u32 vsync_count;
	};

	struct ProbePadEventsResult
	{
		u64 current_completed_polls;
		u32 current_vsync_count;
		u32 dropped;
		std::vector<ProbePadEvent> events;
	};

	struct ProbePadScheduleSegment
	{
		u32 ticks;
		u16 buttons_active_low;
		u8 rx;
		u8 ry;
		u8 lx;
		u8 ly;
	};

	struct ProbePadTickScheduleResult
	{
		u8 active;
		u32 anchor_tick;
		u32 tick_index;
		u32 total_ticks;
		u32 run_id;
		u32 vsync_count;
	};

	bool SetProbePadOverride(u8 unifiedSlot, u8 mode, u16 buttons_active_low, u8 rx, u8 ry, u8 lx, u8 ly,
		u32 start_offset, u32 duration_polls, u32 run_id, ProbePadScheduleResult& out_result, std::string* out_err = nullptr);
	bool SetProbePadSchedule(u8 unifiedSlot, u8 mode, u32 tick_ee_addr, u32 run_id,
		std::span<const ProbePadScheduleSegment> segments, ProbePadTickScheduleResult& out_result, std::string* out_err = nullptr);
	bool ReadProbePadScheduleStatus(u8 unifiedSlot, ProbePadTickScheduleResult& out_result, std::string* out_err = nullptr);
	bool ReadProbePadEvents(u8 unifiedSlot, ProbePadEventsResult& out_result);
	u64 GetProbePadCompletedPolls(u8 unifiedSlot);
	void ResetProbePadOverride(u8 unifiedSlot);
	void ClearProbePadHistory(u8 unifiedSlot);
	void ResetAllProbePadOverrides();
	void ResetAllProbePadStateOnDiscontinuity();
}; // namespace Pad
