// SPDX-FileCopyrightText: 2002-2026 PCSX2 Dev Team
// SPDX-License-Identifier: GPL-3.0+

#include "ProbeOverlayWindow.h"

#include "MainWindow.h"

#include "Host.h"

#include <QtCore/QCoreApplication>
#include <QtCore/QMetaObject>
#include <QtCore/QSignalBlocker>
#include <QtGui/QCloseEvent>
#include <QtGui/QFontDatabase>
#include <QtWidgets/QScrollBar>

#include <mutex>

namespace
{
	ProbeOverlayWindow* s_probe_window = nullptr;
	std::mutex s_dispatch_mutex;
	MainWindow* s_owner = nullptr;
	bool s_initialized = false;
	bool s_update_queued = false;
} // namespace

ProbeOverlayWindow::ProbeOverlayWindow()
	: QWidget(nullptr, Qt::Window)
{
	setWindowTitle(QStringLiteral("Probe Overlay"));
	setAttribute(Qt::WA_ShowWithoutActivating, true);
	setMinimumWidth(420);

	QVBoxLayout* root = new QVBoxLayout(this);
	root->setContentsMargins(10, 10, 10, 10);
	root->setSpacing(6);

	m_toggles_layout = new QVBoxLayout();
	m_toggles_layout->setContentsMargins(0, 0, 0, 0);
	m_toggles_layout->setSpacing(4);
	root->addLayout(m_toggles_layout);

	m_inputs_layout = new QVBoxLayout();
	m_inputs_layout->setContentsMargins(0, 0, 0, 0);
	m_inputs_layout->setSpacing(4);
	root->addLayout(m_inputs_layout);

	m_buttons_layout = new QVBoxLayout();
	m_buttons_layout->setContentsMargins(0, 0, 0, 0);
	m_buttons_layout->setSpacing(4);
	root->addLayout(m_buttons_layout);

	m_separator = new QFrame(this);
	m_separator->setFrameShape(QFrame::HLine);
	m_separator->setFrameShadow(QFrame::Sunken);
	m_separator->setVisible(false);
	root->addWidget(m_separator);

	m_lines_edit = new QPlainTextEdit(this);
	m_lines_edit->setReadOnly(true);
	m_lines_edit->setLineWrapMode(QPlainTextEdit::NoWrap);
	m_lines_edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
	m_lines_edit->setMinimumHeight(180);
	m_lines_edit->setVisible(false);
	root->addWidget(m_lines_edit, 1);

	resize(540, 320);
}

ProbeOverlayWindow::~ProbeOverlayWindow() = default;

void ProbeOverlayWindow::initialize(MainWindow* owner)
{
	if (Host::InNoGUIMode())
		return;

	{
		const std::lock_guard lock(s_dispatch_mutex);
		s_owner = owner;
		s_initialized = true;
		s_update_queued = false;
	}

	ProbeOverlayUI::SetStateChangedCallback(&ProbeOverlayWindow::scheduleUpdate);
}

void ProbeOverlayWindow::destroy(MainWindow* owner)
{
	{
		const std::lock_guard lock(s_dispatch_mutex);
		if (s_owner != owner)
			return;
		s_initialized = false;
		s_owner = nullptr;
		s_update_queued = false;
	}

	ProbeOverlayUI::SetStateChangedCallback({});

	if (s_probe_window)
	{
		s_probe_window->m_destroying = true;
		s_probe_window->close();
		s_probe_window->deleteLater();
		s_probe_window = nullptr;
	}
}

void ProbeOverlayWindow::scheduleUpdate()
{
	const std::lock_guard lock(s_dispatch_mutex);
	if (!s_initialized || s_update_queued)
		return;

	QCoreApplication* const app = QCoreApplication::instance();
	if (!app)
		return;

	s_update_queued = true;
	if (!QMetaObject::invokeMethod(app, &ProbeOverlayWindow::syncFromCore, Qt::QueuedConnection))
		s_update_queued = false;
}

void ProbeOverlayWindow::syncFromCore()
{
	{
		const std::lock_guard lock(s_dispatch_mutex);
		s_update_queued = false;
		if (!s_initialized)
			return;
	}

	ProbeOverlayUI::Snapshot snapshot;
	ProbeOverlayUI::GetSnapshot(snapshot);

	if (!snapshot.visible)
	{
		if (s_probe_window && s_probe_window->isVisible())
			s_probe_window->hide();
		return;
	}

	if (!s_probe_window)
		s_probe_window = new ProbeOverlayWindow();

	s_probe_window->applySnapshot(snapshot);
	if (!s_probe_window->isVisible())
	{
		if (!s_probe_window->m_has_been_shown)
		{
			s_probe_window->positionBesideMainWindow();
			s_probe_window->m_has_been_shown = true;
		}
		s_probe_window->show();
	}
}

void ProbeOverlayWindow::applySnapshot(const ProbeOverlayUI::Snapshot& snapshot)
{
	const QString title = QString::fromUtf8(snapshot.title.data(), static_cast<qsizetype>(snapshot.title.size()));
	if (windowTitle() != title)
		setWindowTitle(title);

	bool structure_changed = (m_toggle_widgets.size() != snapshot.toggles.size());
	if (!structure_changed)
	{
		for (size_t i = 0; i < snapshot.toggles.size(); ++i)
		{
			if (m_toggle_widgets[i].id != snapshot.toggles[i].id)
			{
				structure_changed = true;
				break;
			}
		}
	}

	if (structure_changed)
	{
		for (ToggleWidget& tw : m_toggle_widgets)
		{
			m_toggles_layout->removeWidget(tw.checkbox);
			tw.checkbox->hide();
			tw.checkbox->deleteLater();
		}
		m_toggle_widgets.clear();
		m_toggle_widgets.reserve(snapshot.toggles.size());

		for (const ProbeOverlayUI::Toggle& t : snapshot.toggles)
		{
			QCheckBox* cb = new QCheckBox(
				QString::fromUtf8(t.label.data(), static_cast<qsizetype>(t.label.size())), this);
			cb->setChecked(t.state);
			const u8 toggle_id = t.id;
			connect(cb, &QCheckBox::clicked, this, [toggle_id](bool checked) {
				ProbeOverlayUI::RecordToggleEvent(toggle_id, checked);
			});
			m_toggles_layout->addWidget(cb);
			m_toggle_widgets.push_back(ToggleWidget{toggle_id, cb});
		}
	}
	else
	{
		for (size_t i = 0; i < snapshot.toggles.size(); ++i)
		{
			const ProbeOverlayUI::Toggle& t = snapshot.toggles[i];
			QCheckBox* cb = m_toggle_widgets[i].checkbox;
			const QString label = QString::fromUtf8(t.label.data(), static_cast<qsizetype>(t.label.size()));
			if (cb->text() != label)
				cb->setText(label);
			if (cb->isChecked() != t.state)
			{
				const QSignalBlocker blocker(cb);
				cb->setChecked(t.state);
			}
		}
	}

	const bool generation_changed = (m_applied_generation != snapshot.generation);
	m_applied_generation = snapshot.generation;

	bool inputs_changed = (m_input_widgets.size() != snapshot.inputs.size());
	if (!inputs_changed)
	{
		for (size_t i = 0; i < snapshot.inputs.size(); ++i)
		{
			if (m_input_widgets[i].id != snapshot.inputs[i].id)
			{
				inputs_changed = true;
				break;
			}
		}
	}

	if (inputs_changed)
	{
		for (InputWidget& iw : m_input_widgets)
		{
			m_inputs_layout->removeWidget(iw.row_widget);
			iw.row_widget->hide();
			iw.row_widget->deleteLater();
		}
		m_input_widgets.clear();
		m_input_widgets.reserve(snapshot.inputs.size());

		for (const ProbeOverlayUI::TextInput& inp : snapshot.inputs)
		{
			QWidget* row = new QWidget(this);
			QHBoxLayout* row_layout = new QHBoxLayout(row);
			row_layout->setContentsMargins(0, 0, 0, 0);
			row_layout->setSpacing(6);

			QLabel* lbl = new QLabel(
				QString::fromUtf8(inp.label.data(), static_cast<qsizetype>(inp.label.size())), row);
			QLineEdit* edit = new QLineEdit(row);
			edit->setMaxLength(255);
			edit->setPlaceholderText(
				QString::fromUtf8(inp.placeholder.data(), static_cast<qsizetype>(inp.placeholder.size())));
			edit->setText(QString::fromUtf8(inp.value.data(), static_cast<qsizetype>(inp.value.size())));

			auto rev_ptr = std::make_shared<u32>(inp.revision);
			const u8 input_id = inp.id;
			connect(edit, &QLineEdit::textEdited, this, [input_id, rev_ptr](const QString& text) {
				const QByteArray utf8 = text.toUtf8();
				ProbeOverlayUI::RecordInputChange(
					input_id, *rev_ptr, std::string(utf8.constData(), static_cast<size_t>(utf8.size())));
			});
			connect(edit, &QLineEdit::returnPressed, this, [input_id, rev_ptr]() {
				ProbeOverlayUI::RecordInputSubmit(input_id, *rev_ptr);
			});

			row_layout->addWidget(lbl);
			row_layout->addWidget(edit, 1);
			m_inputs_layout->addWidget(row);
			m_input_widgets.push_back(InputWidget{input_id, std::move(rev_ptr), row, lbl, edit});
		}
	}
	else
	{
		for (size_t i = 0; i < snapshot.inputs.size(); ++i)
		{
			const ProbeOverlayUI::TextInput& inp = snapshot.inputs[i];
			InputWidget& iw = m_input_widgets[i];
			const QString label = QString::fromUtf8(inp.label.data(), static_cast<qsizetype>(inp.label.size()));
			if (iw.label->text() != label)
				iw.label->setText(label);
			const QString placeholder =
				QString::fromUtf8(inp.placeholder.data(), static_cast<qsizetype>(inp.placeholder.size()));
			if (iw.edit->placeholderText() != placeholder)
				iw.edit->setPlaceholderText(placeholder);
			if (generation_changed || *iw.applied_revision != inp.revision)
			{
				*iw.applied_revision = inp.revision;
				const QString val = QString::fromUtf8(inp.value.data(), static_cast<qsizetype>(inp.value.size()));
				const QSignalBlocker blocker(iw.edit);
				iw.edit->setText(val);
			}
		}
	}

	bool buttons_changed = (m_button_widgets.size() != snapshot.buttons.size());
	if (!buttons_changed)
	{
		for (size_t i = 0; i < snapshot.buttons.size(); ++i)
		{
			if (m_button_widgets[i].id != snapshot.buttons[i].id ||
				m_button_widgets[i].row != snapshot.buttons[i].row)
			{
				buttons_changed = true;
				break;
			}
		}
	}

	if (buttons_changed)
	{
		for (QWidget* row_w : m_button_row_widgets)
		{
			m_buttons_layout->removeWidget(row_w);
			row_w->hide();
			row_w->deleteLater();
		}
		m_button_row_widgets.clear();
		m_button_widgets.clear();
		m_button_widgets.reserve(snapshot.buttons.size());

		std::vector<std::pair<u8, QHBoxLayout*>> row_layouts;
		auto get_row_layout = [&](u8 row_idx) -> QHBoxLayout* {
			for (const auto& [r, layout] : row_layouts)
			{
				if (r == row_idx)
					return layout;
			}
			QWidget* row_w = new QWidget(this);
			QHBoxLayout* hbox = new QHBoxLayout(row_w);
			hbox->setContentsMargins(0, 0, 0, 0);
			hbox->setSpacing(6);
			m_buttons_layout->addWidget(row_w);
			m_button_row_widgets.push_back(row_w);
			row_layouts.emplace_back(row_idx, hbox);
			return hbox;
		};

		for (const ProbeOverlayUI::Button& b : snapshot.buttons)
		{
			QPushButton* btn = new QPushButton(
				QString::fromUtf8(b.label.data(), static_cast<qsizetype>(b.label.size())), this);
			btn->setEnabled(b.enabled);
			const u8 btn_id = b.id;
			connect(btn, &QPushButton::clicked, this, [btn_id]() {
				ProbeOverlayUI::RecordButtonEvent(btn_id);
			});
			get_row_layout(b.row)->addWidget(btn);
			m_button_widgets.push_back(ButtonWidget{btn_id, b.row, btn});
		}
	}
	else
	{
		for (size_t i = 0; i < snapshot.buttons.size(); ++i)
		{
			const ProbeOverlayUI::Button& b = snapshot.buttons[i];
			QPushButton* btn = m_button_widgets[i].button;
			const QString label = QString::fromUtf8(b.label.data(), static_cast<qsizetype>(b.label.size()));
			if (btn->text() != label)
				btn->setText(label);
			if (btn->isEnabled() != b.enabled)
				btn->setEnabled(b.enabled);
		}
	}

	const bool has_controls = !snapshot.toggles.empty() || !snapshot.inputs.empty() || !snapshot.buttons.empty();
	const bool has_lines = !snapshot.lines.empty();
	m_separator->setVisible(has_controls && has_lines);
	m_lines_edit->setVisible(has_lines);

	if (has_lines)
	{
		QString joined;
		for (size_t i = 0; i < snapshot.lines.size(); ++i)
		{
			if (i > 0)
				joined.append(QChar::fromLatin1('\n'));
			joined.append(
				QString::fromUtf8(snapshot.lines[i].data(), static_cast<qsizetype>(snapshot.lines[i].size())));
		}
		if (joined != m_last_text)
		{
			m_last_text = joined;
			m_lines_edit->setPlainText(joined);
			if (QScrollBar* sb = m_lines_edit->verticalScrollBar())
				sb->setValue(sb->maximum());
		}
	}
	else if (!m_last_text.isEmpty())
	{
		m_last_text.clear();
		m_lines_edit->clear();
	}
}

void ProbeOverlayWindow::positionBesideMainWindow()
{
	if (!g_main_window || !g_main_window->isVisible())
		return;
	if (g_main_window->windowState() & (Qt::WindowMaximized | Qt::WindowFullScreen))
		return;

	move(g_main_window->pos() + QPoint(g_main_window->width() + 10, 0));
}

void ProbeOverlayWindow::closeEvent(QCloseEvent* event)
{
	if (m_destroying)
	{
		QWidget::closeEvent(event);
		return;
	}

	event->ignore();
	hide();
	ProbeOverlayUI::SetVisible(false);
}
