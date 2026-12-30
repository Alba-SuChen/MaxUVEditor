#pragma once

namespace uvstyle {
inline const char* const kPanelStyle = R"QSS(QMainWindow, QDialog, QWidget {
    background-color: #383838;
    color: #E0E0E0;
    font-family: "Microsoft YaHei", "Segoe UI", sans-serif;
    font-size: 12px;
}
QMenuBar {
    background-color: #3D3D3D;
    border-bottom: 1px solid #262626;
    padding: 2px;
}
QMenuBar::item {
    background: transparent;
    padding: 4px 8px;
}
QMenuBar::item:selected {
    background-color: #5285A6;
    color: #FFFFFF;
}
QMenu {
    background-color: #444444;
    color: #E4E4E4;
    border: 1px solid #262626;
    padding: 3px 0px;
}
QMenu::item {
    background-color: transparent;
    color: #E4E4E4;
    padding: 4px 14px 4px 28px;
    margin: 1px 4px;
    border-radius: 3px;
}
QMenu::item:selected {
    background-color: #5285A6;
    color: #FFFFFF;
}
QMenu::item:disabled {
    background-color: transparent;
    color: #7D7D7D;
}
QMenu::icon {
    position: absolute;
    left: 10px;
}
QMenu::indicator {
    position: absolute;
    left: 10px;
    width: 14px;
    height: 14px;
}
QMenu::separator {
    height: 1px;
    background-color: #555555;
    margin: 3px 8px;
}
QToolBar {
    background-color: #3E3E3E;
    border-bottom: 1px solid #262626;
    spacing: 2px;
    padding: 2px 4px;
}
QToolBar::separator {
    background-color: #2A2A2A;
    width: 1px;
    margin: 3px 4px;
}
QToolButton {
    background-color: #555555;
    border: 1px solid #2E2E2E;
    border-radius: 3px;
    padding: 2px 4px;
    color: #E4E4E4;
}
QToolButton:hover {
    background-color: #666666;
    border-color: #777777;
}
QToolButton:checked, QToolButton:pressed {
    background-color: #5285A6;
    border-color: #79A8C6;
    color: #FFFFFF;
}
QPushButton {
    background-color: #555555;
    border: 1px solid #2C2C2C;
    border-radius: 3px;
    padding: 4px 7px;
    color: #E6E6E6;
}
QPushButton:hover {
    background-color: #666666;
    border-color: #777777;
}
QPushButton:pressed {
    background-color: #5285A6;
    color: #FFFFFF;
}
QPushButton:checked {
    background-color: #5285A6;
    border-color: #79A8C6;
    color: #FFFFFF;
}
QLineEdit, QSpinBox, QDoubleSpinBox, QComboBox {
    background-color: #2B2B2B;
    border: 1px solid #1F1F1F;
    border-radius: 2px;
    padding: 2px 5px;
    color: #E8E8E8;
    selection-background-color: #5285A6;
}
QComboBox QAbstractItemView {
    background-color: #2B2B2B;
    color: #E8E8E8;
    selection-background-color: #5285A6;
    border: 1px solid #262626;
}
QScrollArea {
    border: none;
    background-color: #444444;
}
QScrollBar:vertical {
    background: #383838;
    width: 10px;
    margin: 0px;
}
QScrollBar::handle:vertical {
    background: #5B5B5B;
    min-height: 24px;
    border-radius: 3px;
}
QScrollBar::handle:vertical:hover {
    background: #6E6E6E;
}
QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical {
    height: 0px;
}
QStatusBar {
    background-color: #303030;
    border-top: 1px solid #222222;
    color: #CCCCCC;
}
QSplitter::handle {
    background-color: #2A2A2A;
    width: 3px;
}
QCheckBox {
    spacing: 5px;
    background: transparent;
}
QLabel {
    background: transparent;
}
QGroupBox {
    background-color: #444444;
    border: 1px solid #2C2C2C;
    border-radius: 3px;
    margin-top: 8px;
    padding-top: 6px;
}
QGroupBox::title {
    subcontrol-origin: margin;
    left: 8px;
    padding: 0 4px;
})QSS";
} // namespace uvstyle
