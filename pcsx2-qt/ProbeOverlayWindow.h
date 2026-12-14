// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "ImGui/ImGuiOverlays.h"

#include <QtWidgets/QCheckBox>
#include <QtWidgets/QFrame>
#include <QtWidgets/QHBoxLayout>
#include <QtWidgets/QLabel>
#include <QtWidgets/QLineEdit>
#include <QtWidgets/QPlainTextEdit>
#include <QtWidgets/QPushButton>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QWidget>

#include <memory>
#include <vector>

class MainWindow;

class ProbeOverlayWindow final : public QWidget
{
	Q_OBJECT

public:
	ProbeOverlayWindow();
	~ProbeOverlayWindow() override;

	static void initialize(MainWindow* owner);
	static void destroy(MainWindow* owner);

protected:
	void closeEvent(QCloseEvent* event) override;

private:
	static void scheduleUpdate();
	static void syncFromCore();

	void applySnapshot(const ProbeOverlayUI::Snapshot& snapshot);
	void positionBesideMainWindow();

	QVBoxLayout* m_toggles_layout = nullptr;
	QVBoxLayout* m_inputs_layout = nullptr;
	QVBoxLayout* m_buttons_layout = nullptr;
	QFrame* m_separator = nullptr;
	QPlainTextEdit* m_lines_edit = nullptr;

	struct ToggleWidget
	{
		u8 id = 0;
		QCheckBox* checkbox = nullptr;
	};
	struct InputWidget
	{
		u8 id = 0;
		std::shared_ptr<u32> applied_revision;
		QWidget* row_widget = nullptr;
		QLabel* label = nullptr;
		QLineEdit* edit = nullptr;
	};
	struct ButtonWidget
	{
		u8 id = 0;
		u8 row = 0;
		QPushButton* button = nullptr;
	};
	std::vector<ToggleWidget> m_toggle_widgets;
	std::vector<InputWidget> m_input_widgets;
	std::vector<ButtonWidget> m_button_widgets;
	std::vector<QWidget*> m_button_row_widgets;
	u64 m_applied_generation = 0;
	QString m_last_text;
	bool m_has_been_shown = false;
	bool m_destroying = false;
};
