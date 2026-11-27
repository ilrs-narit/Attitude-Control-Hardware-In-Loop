"""Colors, fonts and the Qt style sheet of the UI"""

# Glass-cockpit color code (ARINC 661 style), each color means one thing:
# white measured values, magenta targets and setpoints, green an engaged mode,
# cyan what the operator types in, amber caution, red fault. The navy base is
# the one of the team's mass-balance app
BG, PANEL, FIELD, BORDER = "#0e1a2e", "#15253f", "#0b1626", "#26406a"
TEXT, MUTED = "#e9eef6", "#8da2c2"
ACCENT = "#5cc8e6"  # cyan: operator input and commands
TARGET = "#e35bd6"  # magenta: setpoints
GREEN, RED, ORANGE, GRAY = "#39c48b", "#ef5b5b", "#f4b740", "#6f82a3"
SKY, GROUND = "#2f6fae", "#7a5232"  # attitude indicator
SERIES = ("#ff8f70", "#6fb7ff", "#b79cff", "#4cc3b5")  # x/roll/RW1, y/pitch/RW2, z/yaw/RW3, RW4
STATE_COLORS = {"STOP": GRAY, "HOVER": GREEN, "MOVETO": GREEN, "MANUAL": ORANGE, "BALANCE": GREEN}
FONT, FONT_NARROW = "Barlow", "Barlow Condensed"  # bundled in fonts/, OFL

STYLE = f"""
QWidget {{ font-family: "{FONT}"; font-size: 13px; color: {TEXT}; }}
QMainWindow, QWidget#central {{ background: {BG}; }}
QFrame#topbar {{ background: {PANEL}; border-bottom: 1px solid {BORDER}; }}
QLabel#appTitle {{ font-family: "{FONT_NARROW}"; font-size: 21px; font-weight: 600; }}
QLabel#appSub {{ color: {MUTED}; font-size: 12px; }}
QGroupBox {{ background: {PANEL}; border: 1px solid #1d3255; border-radius: 4px;
            margin-top: 22px; padding: 12px 10px 10px 10px; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 2px; padding: 0 2px; color: {MUTED};
                   font-family: "{FONT_NARROW}"; font-size: 14px; font-weight: 600; }}
QPushButton {{ background: #1c3050; border: 1px solid #2e4a78; border-radius: 4px; padding: 7px 12px;
              font-weight: 500; }}
QPushButton:hover {{ background: #233b62; }}
QPushButton:pressed {{ background: #2a4672; }}
QPushButton:disabled {{ color: #4f6386; background: #132239; border-color: #1d3255; }}
QPushButton#primary {{ background: transparent; border: 1px solid {ACCENT}; color: {ACCENT}; font-weight: 600; }}
QPushButton#primary:hover {{ background: #12364a; }}
QPushButton#primary:disabled {{ color: #3b5a73; border-color: #26405a; }}
QPushButton#mode {{ font-family: "{FONT_NARROW}"; font-size: 16px; font-weight: 600; padding: 8px 0; }}
QPushButton#mode:checked {{ background: #10362a; border: 1px solid {GREEN}; color: {GREEN}; }}
QPushButton#danger {{ background: transparent; border: 1px solid {RED}; color: {RED}; font-weight: 600; }}
QPushButton#danger:hover {{ background: #3a1d26; }}
QPushButton#stopAll {{ background: {RED}; border: none; color: white; font-family: "{FONT_NARROW}";
                      font-size: 18px; font-weight: 700; padding: 9px 28px; border-radius: 4px; }}
QPushButton#stopAll:hover {{ background: #ff7070; }}
QLineEdit, QSpinBox, QDoubleSpinBox {{ background: {FIELD}; color: {ACCENT}; border: 1px solid {BORDER};
                                       border-radius: 3px; padding: 4px 6px; font-weight: 500;
                                       selection-background-color: {ACCENT}; selection-color: {BG}; }}
QAbstractSpinBox::up-button, QAbstractSpinBox::down-button {{ width: 0; border: none; }}
QLineEdit:focus, QSpinBox:focus, QDoubleSpinBox:focus {{ border-color: {ACCENT}; }}
QRadioButton, QCheckBox {{ color: {TEXT}; spacing: 6px; }}
QLabel#muted {{ color: {MUTED}; }}
QLabel#value {{ font-size: 15px; font-weight: 500; }}
QLabel#bigValue {{ font-size: 21px; font-weight: 600; }}
QLabel#readout {{ font-family: "{FONT_NARROW}"; font-size: 40px; font-weight: 600; }}
QLabel#readoutName {{ color: {MUTED}; font-family: "{FONT_NARROW}"; font-size: 15px; font-weight: 600; }}
QLabel#target {{ color: {TARGET}; font-size: 14px; font-weight: 600; }}
QLabel#engaged {{ font-family: "{FONT_NARROW}"; font-size: 19px; font-weight: 600; padding: 3px 0; }}
QLabel#chip {{ background: {FIELD}; border-radius: 3px; padding: 6px; font-family: "{FONT_NARROW}";
              font-size: 20px; font-weight: 700; }}
QTabWidget::pane {{ border: none; background: {BG}; }}
QTabBar::tab {{ background: transparent; color: {MUTED}; padding: 8px 18px; font-family: "{FONT_NARROW}";
               font-size: 15px; font-weight: 600; }}
QTabBar::tab:selected {{ color: {TEXT}; border-bottom: 2px solid {ACCENT}; }}
QStatusBar {{ background: {PANEL}; color: {MUTED}; border-top: 1px solid {BORDER}; }}
QScrollArea {{ border: none; background: transparent; }}
QScrollBar:vertical {{ background: transparent; width: 8px; margin: 0; }}
QScrollBar::handle:vertical {{ background: #2e4a78; border-radius: 4px; min-height: 30px; }}
QScrollBar::add-line, QScrollBar::sub-line {{ height: 0; }}
QToolTip {{ background: {PANEL}; color: {TEXT}; border: 1px solid {BORDER}; }}
"""
