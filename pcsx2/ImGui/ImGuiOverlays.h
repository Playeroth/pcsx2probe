// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "ImGuiManager.h"
#include "Config.h"
#include "common/SmallString.h"

#include <functional>
#include <string>
#include <utility>
#include <vector>

struct ImVec2;

namespace ImGuiManager
{
	void RenderOverlays();
}

ImVec2 CalculateOSDPosition(OsdOverlayPos position, float margin, const ImVec2& text_size, float window_width, float window_height);
ImVec2 CalculatePerformanceOverlayTextPosition(OsdOverlayPos position, float margin, const ImVec2& text_size, float window_width, float position_y);
bool ShouldUseLeftAlignment(OsdOverlayPos position);

namespace SaveStateSelectorUI
{
	static constexpr float DEFAULT_OPEN_TIME = 5.0f;

	void Open(float open_time = DEFAULT_OPEN_TIME);
	void RefreshList(const std::string& serial, u32 crc);
	void DestroyTextures();
	void Clear();
	void Close();
	bool IsOpen();

	void SelectNextSlot(bool open_selector);
	void SelectPreviousSlot(bool open_selector);

	s32 GetCurrentSlot();
	void LoadCurrentSlot();
	void LoadCurrentBackupSlot();
	void SaveCurrentSlot();
} // namespace SaveStateSelectorUI

namespace InputRecordingUI
{
	struct InputRecordingData
	{
		bool is_recording = false;
		TinyString recording_active_message = "";
		TinyString frame_data_message = "";
		TinyString undo_count_message = "";
	};
}

extern InputRecordingUI::InputRecordingData g_InputRecordingData;

namespace ProbeOverlayUI
{
	struct Toggle
	{
		u8 id = 0;
		bool state = false;
		std::string label;
	};

	struct Button
	{
		u8 id = 0;
		bool enabled = true;
		u8 row = 0;
		std::string label;
	};

	struct TextInput
	{
		u8 id = 0;
		u32 revision = 0;
		std::string label;
		std::string placeholder;
		std::string value;
	};

	struct InputValue
	{
		u8 id = 0;
		u32 revision = 0;
		std::string value;
	};

	struct Snapshot
	{
		u64 generation = 0;
		bool visible = false;
		std::string title;
		std::vector<Toggle> toggles;
		std::vector<Button> buttons;
		std::vector<TextInput> inputs;
		std::vector<std::string> lines;
	};

	void SetVisible(bool visible);
	void SetState(bool visible, std::string title, std::vector<Toggle> toggles, std::vector<std::string> lines);
	void SetControls(std::vector<Button> buttons, std::vector<TextInput> inputs);
	void PollEvents(bool& out_visible, std::vector<std::pair<u8, u8>>& out_events);
	void PollControlEvents(std::vector<u8>& out_clicks, std::vector<u8>& out_submits, std::vector<InputValue>& out_values);
	void GetSnapshot(Snapshot& out_snapshot);
	void RecordToggleEvent(u8 id, bool state);
	void RecordButtonEvent(u8 id);
	void RecordInputChange(u8 id, u32 revision, std::string value);
	void RecordInputSubmit(u8 id, u32 revision);
	void SetStateChangedCallback(std::function<void()> callback);
	void Clear();
	void Draw();
} // namespace ProbeOverlayUI
