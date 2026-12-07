// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#pragma once

#include "ImGui/ImGuiOverlays.h"

#include <QtWidgets/QCheckBox>
#include <QtWidgets/QFrame>
#include <QtWidgets/QPlainTextEdit>
#include <QtWidgets/QVBoxLayout>
#include <QtWidgets/QWidget>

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
	QFrame* m_separator = nullptr;
	QPlainTextEdit* m_lines_edit = nullptr;

	struct ToggleWidget
	{
		u8 id = 0;
		QCheckBox* checkbox = nullptr;
	};
	std::vector<ToggleWidget> m_toggle_widgets;
	QString m_last_text;
	bool m_has_been_shown = false;
	bool m_destroying = false;
};
