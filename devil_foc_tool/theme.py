# -*- coding: utf-8 -*-
"""统一视觉主题：现代浅色卡片风格（配色、字体、控件样式）。"""

# ---- 调色板 ----
BG = '#F4F6FA'
CARD = '#FFFFFF'
BORDER = '#E4E9F2'
TEXT = '#111827'
MUTED = '#6B7280'
ACCENT = '#2563EB'
ACCENT_DARK = '#1D4ED8'
SUCCESS = '#059669'
SUCCESS_BG = '#ECFDF5'
WARN = '#B45309'
WARN_BG = '#FFFBEB'
DANGER = '#DC2626'
DANGER_BG = '#FEF2F2'
INFO_BG = '#EFF6FF'

# ---- 曲线颜色（18 通道，按遥测通道顺序） ----
CURVE_COLORS = [
    '#2563EB',  # Iq
    '#7C3AED',  # Id
    '#94A3B8',  # Iq target
    '#059669',  # speed
    '#D97706',  # mech angle
    '#0891B2',  # elec angle
    '#DC2626',  # vbus
    '#DB2777',  # torque
    '#0EA5E9',  # Ia
    '#14B8A6',  # Ib
    '#84CC16',  # Ic
    '#A855F7',  # Vd
    '#F59E0B',  # Vq
    '#64748B',  # duty A
    '#78716C',  # duty B
    '#4B5563',  # duty C
    '#BE123C',  # pos target
    '#9F1239',  # pos error
]

MONO = 'Consolas'


def stylesheet():
    """全局 QSS。"""
    return """
QWidget {
    background: %(bg)s;
    color: %(text)s;
    font-family: "Microsoft YaHei UI", "Microsoft YaHei", "Segoe UI";
    font-size: 9pt;
}
QMainWindow { background: %(bg)s; }
QLabel { background: transparent; }
QCheckBox { background: transparent; }
QFrame#Card > QLabel { background: transparent; }

QFrame#Card {
    background: %(card)s;
    border: 1px solid %(border)s;
    border-radius: 12px;
}
QFrame#Tile {
    background: #F8FAFC;
    border: 1px solid %(border)s;
    border-radius: 9px;
}
QFrame#Header {
    background: %(card)s;
    border-bottom: 1px solid %(border)s;
}

QLabel#AppTitle { font-size: 12pt; font-weight: 700; color: %(text)s; }
QLabel#ScopeTitle { font-size: 14pt; font-weight: 700; color: %(text)s; }
QLabel#ScopeChannelValue { font-family: "%(mono)s"; font-size: 8pt; }
QWidget#ScopeChannels { background: %(card)s; }
QLabel#CardTitle { font-size: 11pt; font-weight: 700; color: %(text)s; }
QLabel#Caption { color: %(muted)s; font-size: 8pt; }
QLabel#Muted { color: %(muted)s; }
QLabel#Value {
    font-family: "%(mono)s";
    font-size: 12pt;
    font-weight: 700;
    color: %(text)s;
}
QLabel#SmallValue {
    font-family: "%(mono)s";
    font-size: 10pt;
    font-weight: 600;
    color: %(text)s;
}
QLabel#Badge {
    border-radius: 10px;
    padding: 2px 12px;
    font-weight: 700;
    font-size: 9pt;
}

QPushButton {
    background: %(card)s;
    border: 1px solid #D8DEE9;
    border-radius: 8px;
    padding: 6px 14px;
    color: #374151;
}
QPushButton:hover { background: #F1F5F9; border-color: #C3CBD9; }
QPushButton:pressed { background: #E7EDF6; }
QPushButton:checked { background: %(info_bg)s; color: %(accent)s; border-color: #93C5FD; }
QPushButton:disabled { color: #A8B0BD; background: #F7F9FC; }
QPushButton#Primary {
    background: %(accent)s;
    color: #FFFFFF;
    border: none;
    font-weight: 700;
}
QPushButton#Primary:hover { background: %(accent_dark)s; }
QPushButton#Danger {
    background: %(danger_bg)s;
    color: %(danger)s;
    border: 1px solid #FECACA;
    font-weight: 700;
}
QPushButton#Danger:hover { background: #FEE2E2; }
QPushButton#Primary:disabled, QPushButton#Danger:disabled {
    color: #A8B0BD; background: #F7F9FC; border: 1px solid #D8DEE9;
}
QPushButton#Ghost { border-color: transparent; background: transparent; color: %(muted)s; }
QPushButton#Ghost:hover { background: #EEF2F7; color: %(text)s; }

QComboBox, QSpinBox, QDoubleSpinBox, QLineEdit {
    background: %(card)s;
    border: 1px solid #D8DEE9;
    border-radius: 8px;
    padding: 5px 9px;
    selection-background-color: %(accent)s;
}
QComboBox:hover, QSpinBox:hover, QDoubleSpinBox:hover, QLineEdit:hover {
    border-color: #B9C3D3;
}
QComboBox:focus, QSpinBox:focus, QDoubleSpinBox:focus, QLineEdit:focus {
    border-color: %(accent)s;
}
QComboBox::drop-down { border: none; width: 18px; }
QComboBox QAbstractItemView {
    background: %(card)s;
    border: 1px solid %(border)s;
    border-radius: 8px;
    selection-background-color: %(info_bg)s;
    selection-color: %(accent)s;
    outline: none;
}

QTabWidget { background: transparent; }
QTabWidget::pane { border: none; background: transparent; top: 4px; }
QTabBar { background: %(bg)s; }
QTabBar::tab {
    background: transparent;
    color: %(muted)s;
    padding: 7px 18px;
    margin-right: 4px;
    border-radius: 8px;
    font-weight: 600;
}
QTabBar::tab:hover { background: #E9EEF6; color: %(text)s; }
QTabBar::tab:selected {
    background: %(card)s;
    color: %(accent)s;
    border: 1px solid %(border)s;
    font-weight: 700;
}

QTableWidget {
    background: %(card)s;
    border: 1px solid %(border)s;
    border-radius: 10px;
    gridline-color: #EFF3F9;
    alternate-background-color: #FAFCFF;
    selection-background-color: %(info_bg)s;
    selection-color: %(text)s;
}
QTableWidget::item { padding: 4px 6px; }
QHeaderView::section {
    background: #F7F9FC;
    color: #4B5563;
    border: none;
    border-bottom: 1px solid %(border)s;
    padding: 7px 6px;
    font-weight: 700;
}
QTableCornerButton::section { background: #F7F9FC; border: none; }

QCheckBox { spacing: 6px; color: #374151; }
QCheckBox::indicator {
    width: 15px; height: 15px;
    border: 1px solid #C3CBD9;
    border-radius: 4px;
    background: %(card)s;
}
QCheckBox::indicator:hover { border-color: %(accent)s; }
QCheckBox::indicator:checked {
    background: %(accent)s;
    border-color: %(accent)s;
    image: none;
}

QGroupBox {
    border: 1px solid %(border)s;
    border-radius: 10px;
    margin-top: 10px;
    background: %(card)s;
    font-weight: 700;
    color: #374151;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 12px;
    padding: 0 6px;
    color: %(muted)s;
}

QSlider::groove:horizontal {
    height: 5px;
    background: #E3E9F2;
    border-radius: 3px;
}
QSlider::sub-page:horizontal { background: %(accent)s; border-radius: 3px; }
QSlider::handle:horizontal {
    width: 14px; height: 14px;
    margin: -5px 0;
    border-radius: 7px;
    background: %(card)s;
    border: 2px solid %(accent)s;
}

QProgressBar {
    border: none; border-radius: 4px; background: #E9EEF6;
    height: 6px; text-align: center;
}
QProgressBar::chunk { background: %(accent)s; border-radius: 4px; }

QStatusBar {
    background: %(card)s;
    border-top: 1px solid %(border)s;
    color: %(muted)s;
}
QStatusBar::item { border: none; }

QTextEdit#Log {
    background: #0F172A;
    color: #E2E8F0;
    border: 1px solid #1E293B;
    border-radius: 10px;
    font-family: "%(mono)s";
    font-size: 9pt;
    selection-background-color: #334155;
}

QScrollBar:vertical { background: transparent; width: 10px; margin: 2px; }
QScrollBar::handle:vertical {
    background: #CDD6E4; border-radius: 5px; min-height: 24px;
}
QScrollBar::handle:vertical:hover { background: #B4C0D3; }
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0; }
QScrollBar:horizontal { background: transparent; height: 10px; margin: 2px; }
QScrollBar::handle:horizontal {
    background: #CDD6E4; border-radius: 5px; min-width: 24px;
}
QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0; }

QSplitter::handle { background: transparent; }
QToolTip {
    background: #1F2937; color: #F9FAFB; border: none;
    border-radius: 6px; padding: 5px 8px;
}
""" % {
        'bg': BG, 'card': CARD, 'border': BORDER, 'text': TEXT, 'muted': MUTED,
        'accent': ACCENT, 'accent_dark': ACCENT_DARK, 'mono': MONO,
        'success': SUCCESS, 'success_bg': SUCCESS_BG, 'warn': WARN,
        'warn_bg': WARN_BG, 'danger': DANGER, 'danger_bg': DANGER_BG,
        'info_bg': INFO_BG,
    }


def apply(app):
    """把主题（字体 + QSS）应用到 QApplication。"""
    from PyQt5.QtGui import QFont
    app.setFont(QFont('Microsoft YaHei UI', 9))
    app.setStyleSheet(stylesheet())


def badge_qss(kind):
    """状态徽标配色：kind in (run, stop, fault, warn, idle)。"""
    colors = {
        'run': (SUCCESS, SUCCESS_BG, '#A7F3D0'),
        'stop': ('#4B5563', '#F3F4F6', '#E5E7EB'),
        'fault': (DANGER, DANGER_BG, '#FECACA'),
        'warn': (WARN, WARN_BG, '#FDE68A'),
        'idle': ('#1D4ED8', INFO_BG, '#BFDBFE'),
    }
    fg, bg, border = colors.get(kind, colors['idle'])
    return 'QLabel#Badge { color: %s; background: %s; border: 1px solid %s; }' % (
        fg, bg, border)
