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

	const bool has_toggles = !snapshot.toggles.empty();
	const bool has_lines = !snapshot.lines.empty();
	m_separator->setVisible(has_toggles && has_lines);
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
