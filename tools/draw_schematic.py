#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
# FallWatch - Copyright (C) 2026 TECHBUDDY-1270
"""Generate docs/schematic.svg - the FallWatch circuit diagram."""
import os

W, H = 1500, 1130
out = []
C = {  # wire colours
    "3V3": "#d62828", "5V": "#f77f00", "GND": "#222222",
    "I2C_SDA": "#1d6fd1", "I2C_SCL": "#00a6a6", "SPI": "#8338ec",
    "UART": "#2a9d3c", "CTRL": "#6c757d",
}


def add(s):
    out.append(s)


def text(x, y, s, size=13, anchor="start", weight="normal", fill="#111", style=""):
    s = s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")
    add(f'<text x="{x}" y="{y}" font-size="{size}" text-anchor="{anchor}" '
        f'font-weight="{weight}" fill="{fill}" {style}>{s}</text>')


def wire(points, color, width=2.6):
    d = "M" + " L".join(f"{x},{y}" for x, y in points)
    add(f'<path d="{d}" fill="none" stroke="{color}" stroke-width="{width}" '
        f'stroke-linejoin="round" stroke-linecap="round"/>')


def dot(x, y, color):
    add(f'<circle cx="{x}" cy="{y}" r="4.5" fill="{color}"/>')


def pin_end(x, y):
    add(f'<circle cx="{x}" cy="{y}" r="3" fill="#fff" stroke="#111" stroke-width="1.5"/>')


def box(x, y, w, h, title, sub="", fill="#f4f6fb", ty=None):
    add(f'<rect x="{x}" y="{y}" width="{w}" height="{h}" rx="10" fill="{fill}" '
        f'stroke="#1b263b" stroke-width="2"/>')
    ty = y + 22 if ty is None else ty
    text(x + w / 2, ty, title, 15, "middle", "bold")
    if sub:
        text(x + w / 2, ty + 17, sub, 11, "middle", fill="#555")


def flag(x, y, net, side):
    """Power net label attached at wire end (x,y). side = where the label sits."""
    color = C[net]
    w, h = 12 + 9 * len(net), 20
    if side == "right":
        bx, by = x, y - h / 2
    elif side == "left":
        bx, by = x - w, y - h / 2
    elif side == "up":
        bx, by = x - w / 2, y - h
    else:
        bx, by = x - w / 2, y
    add(f'<rect x="{bx}" y="{by}" width="{w}" height="{h}" rx="4" fill="{color}"/>')
    text(bx + w / 2, by + 14.5, net, 12, "middle", "bold", "#fff")


def power(x, y, net, side, length=22):
    """Short wire from a pin, then a power label."""
    dx = {"right": length, "left": -length, "up": 0, "down": 0}[side]
    dy = {"up": -length, "down": length, "right": 0, "left": 0}[side]
    wire([(x, y), (x + dx, y + dy)], C[net])
    flag(x + dx, y + dy, net, side)


# ---------------------------------------------------------------------------
add(f'<svg xmlns="http://www.w3.org/2000/svg" width="{W}" height="{H}" '
    f'viewBox="0 0 {W} {H}" font-family="Helvetica, Arial, sans-serif">')
add(f'<rect width="{W}" height="{H}" fill="#ffffff"/>')
text(40, 42, "FallWatch: circuit diagram", 26, weight="bold")
text(40, 66, "Seeed XIAO ESP32-S3 · NEO-6M GPS · MPU-6050 · SSD1306 OLED · micro SD · "
     "vibration motor · LiPo", 14, fill="#444")
text(W - 40, 42, "Labels with the same name (3V3, 5V, GND) are connected together.", 13,
     "end", fill="#333")
text(W - 40, 62, "Crossing wires are NOT connected unless there is a dot.", 13, "end", fill="#333")

# ---------------- XIAO ESP32-S3 ----------------
XL, XR, XT, XB = 620, 860, 330, 690
box(XL, XT, XR - XL, XB - XT, "XIAO ESP32-S3", "top view, USB-C up", "#e8eefc", ty=500)
add(f'<rect x="{(XL+XR)/2-28}" y="{XT-12}" width="56" height="16" rx="4" fill="#adb5bd" '
    f'stroke="#495057"/>')
text((XL + XR) / 2, XT - 0.5, "USB-C", 10, "middle", "bold")
left = [("D0", ""), ("D1", ""), ("D2", ""), ("D3", ""),
        ("D4", ""), ("D5", ""), ("D6", "TX")]
right = [("5V", ""), ("GND", ""), ("3V3", ""), ("D10", ""), ("D9", ""),
         ("D8", ""), ("D7", "RX")]
for i, (n, g) in enumerate(left):
    y = 370 + 50 * i
    wire([(XL, y), (XL - 20, y)], "#111", 2)
    text(XL + 10, y + 5, n, 14, weight="bold")
    if g:
        text(XL + 38, y + 5, g, 11, fill="#2a9d3c", weight="bold")
for i, (n, g) in enumerate(right):
    y = 370 + 50 * i
    wire([(XR, y), (XR + 20, y)], "#111", 2)
    text(XR - 10, y + 5, n, 14, "end", "bold")
    if g:
        text(XR - 38, y + 5, g, 11, "end", fill="#2a9d3c", weight="bold")
# battery pads (underside)
for x, n in ((720, "BAT+"), (800, "BAT−")):
    wire([(x, XB), (x, XB + 20)], "#111", 2)
    text(x, XB - 36, n, 12, "middle", "bold")
text(760, XB - 54, "battery pads on underside", 10, "middle", fill="#666")

# ---------------- Power pins of the XIAO ----------------
wire([(880, 420), (900, 420)], C["GND"]); flag(900, 420, "GND", "right")
wire([(880, 470), (900, 470)], C["3V3"]); flag(900, 470, "3V3", "right")
text(905, 500, "3V3 out, 700 mA max", 10, fill="#d62828")

# ---------------- LiPo battery ----------------
wire([(720, 710), (720, 790), (753, 790)], C["3V3"])
wire([(768, 790), (800, 790), (800, 710)], C["GND"])
add('<line x1="756" y1="770" x2="756" y2="810" stroke="#111" stroke-width="3"/>')
add('<line x1="766" y1="780" x2="766" y2="800" stroke="#111" stroke-width="6"/>')
text(746, 772, "+", 14, "middle", "bold")
text(761, 834, "LiPo 3.7 V 400 mAh", 12, "middle", "bold")
text(761, 850, "(check polarity first!)", 10, "middle", fill="#666")

# ---------------- C1 supply buffer ----------------
power(900, 760, "3V3", "up", 18)
wire([(900, 760), (900, 790)], C["3V3"])
add('<line x1="884" y1="790" x2="916" y2="790" stroke="#111" stroke-width="3"/>')
add('<path d="M884 802 Q900 794 916 802" fill="none" stroke="#111" stroke-width="3"/>')
text(880, 790, "+", 13, "end", "bold")
wire([(900, 799), (900, 828)], C["GND"]); flag(900, 828, "GND", "down")
text(924, 800, "C1 100 µF", 12, weight="bold")
text(924, 815, "near the GPS", 10, fill="#666")

# ---------------- Vibration motor driver (D1) ----------------
wire([(600, 420), (560, 420), (560, 260), (522, 260)], C["CTRL"])
add('<rect x="462" y="251" width="60" height="18" fill="#fff" stroke="#111" stroke-width="2"/>')
text(492, 245, "R1 330 Ω", 12, "middle", "bold")
wire([(462, 260), (382, 260)], C["CTRL"])
# NPN transistor Q1 (base from the right)
add('<line x1="380" y1="238" x2="380" y2="282" stroke="#111" stroke-width="4"/>')
add('<circle cx="370" cy="260" r="30" fill="none" stroke="#111" stroke-width="1.5"/>')
wire([(380, 248), (352, 230), (352, 205)], "#111", 2.2)              # collector
wire([(380, 272), (352, 290), (352, 318)], "#111", 2.2)              # emitter
add('<polygon points="352,290 365,289 359,279" fill="#111"/>')       # emitter arrow
text(300, 250, "Q1 TIP41C (NPN)", 12, "end", "bold")
text(300, 265, "pins B-C-E, printed side facing you", 10, "end", fill="#666")
text(300, 280, "tab = collector", 10, "end", fill="#666")
flag(352, 318, "GND", "down")
# motor M1 between 3V3 and collector, flyback diode D1 across it
power(352, 125, "3V3", "up", 22)
wire([(352, 125), (352, 150)], C["3V3"])
add('<circle cx="352" cy="170" r="20" fill="#fff3e0" stroke="#111" stroke-width="2"/>')
text(352, 176, "M", 16, "middle", "bold")
wire([(352, 190), (352, 205)], "#111", 2.2)
text(380, 160, "M1 vibration motor", 12, weight="bold")
text(380, 175, "red (+) to 3V3, blue (−) to Q1", 10, fill="#666")
wire([(352, 125), (262, 125), (262, 152)], C["3V3"])
add('<line x1="250" y1="152" x2="274" y2="152" stroke="#111" stroke-width="3"/>')   # cathode bar
add('<polygon points="262,153 250,176 274,176" fill="#111"/>')                      # anode triangle
wire([(262, 176), (262, 205), (352, 205)], "#111", 2.2)
dot(352, 125, C["3V3"]); dot(352, 205, "#111")
text(248, 160, "D1 1N4148 / 1N4007", 12, "end", "bold")
text(248, 175, "stripe (bar) to 3V3", 10, "end", fill="#666")

# ---------------- Push button (D2) ----------------
text(592, 474, "NC", 11, "end", "bold", fill="#888")
wire([(600, 520), (528, 520)], C["CTRL"])
pin_end(528, 520); pin_end(478, 520)
add('<line x1="526" y1="508" x2="480" y2="498" stroke="#111" stroke-width="2.5"/>')
add('<line x1="503" y1="503" x2="503" y2="488" stroke="#111" stroke-width="2"/>')
add('<line x1="493" y1="488" x2="513" y2="488" stroke="#111" stroke-width="2.5"/>')
text(503, 544, "SW1 button", 12, "middle", "bold")
wire([(478, 520), (452, 520)], C["GND"]); flag(452, 520, "GND", "left")

# ---------------- MPU-6050 (I2C) ----------------
MX, MY, MW, MH = 200, 448, 180, 217
box(MX, MY, MW, MH, "MPU-6050", "GY-521 · I2C 0x68")
for y, n, net in ((570, "SDA", "D4"), (620, "SCL", "D5")):
    text(MX + MW - 10, y + 5, n, 13, "end", "bold")
wire([(600, 570), (MX + MW, 570)], C["I2C_SDA"])
wire([(600, 620), (MX + MW, 620)], C["I2C_SCL"])
text(560, 564, "SDA", 11, "middle", fill=C["I2C_SDA"])
text(560, 614, "SCL", 11, "middle", fill=C["I2C_SCL"])
for y, n, net in ((530, "VCC", "3V3"), (565, "GND", "GND"), (600, "AD0", "GND")):
    text(MX + 10, y + 5, n, 13, weight="bold")
    power(MX, y, net, "left", 26)
text(MX + 10, 640, "INT, XDA, XCL", 12, weight="bold")
text(MX + 10, 655, "not connected", 10, fill="#666")

# ---------------- OLED (I2C, shares the bus) ----------------
OX, OY, OW, OH = 300, 760, 260, 95
box(OX, OY, OW, OH, "0.96\" OLED SSD1306", "128×64 · I2C 0x3C", "#f1f8f1")
for x, n in ((330, "GND"), (390, "VCC"), (460, "SCL"), (510, "SDA")):
    text(x, OY + 62, n, 12, "middle", "bold")
power(330, OY, "GND", "up", 24)
power(390, OY, "3V3", "up", 24)
wire([(460, 620), (460, OY)], C["I2C_SCL"]); dot(460, 620, C["I2C_SCL"])
add(f'<path d="M510 570 V611 A9 9 0 0 1 510 629 V{OY}" fill="none" '
    f'stroke="{C["I2C_SDA"]}" stroke-width="2.6"/>')                    # hop over SCL
dot(510, 570, C["I2C_SDA"])

# ---------------- micro SD module (SPI) ----------------
SX, SY, SW, SH = 1080, 280, 190, 370
box(SX, SY, SW, SH, "Micro SD module", "SPI · FAT32 card", "#f7f1fb", ty=430)
sd_pins = ((300, "CS"), (370, "VCC"), (520, "MOSI"), (570, "MISO"), (620, "SCK"))
wire([(600, 370), (600, 300), (SX, 300)], C["SPI"])                # D0 -> CS (over the top)
text(1000, 294, "CS", 11, "middle", fill=C["SPI"])
for y, n in sd_pins:
    text(SX + 10, y + 5, n, 13, weight="bold")
wire([(880, 370), (SX, 370)], C["5V"])
text(1000, 364, "5V", 11, "middle", "bold", C["5V"])
wire([(880, 520), (SX, 520)], C["SPI"]); text(1000, 514, "MOSI", 11, "middle", fill=C["SPI"])
wire([(880, 570), (SX, 570)], C["SPI"]); text(1000, 564, "MISO", 11, "middle", fill=C["SPI"])
wire([(880, 620), (SX, 620)], C["SPI"]); text(1000, 614, "SCK", 11, "middle", fill=C["SPI"])
text(SX + SW - 10, 465, "GND", 13, "end", "bold")
power(SX + SW, 460, "GND", "right", 24)

# ---------------- GPS (UART) ----------------
GX, GY, GW, GH = 1080, 735, 190, 155
box(GX, GY, GW, GH, "GPS NEO-6M", "GY-NEO6MV2 · 9600 baud", "#eef8f0")
text(GX + 10, 795, "TX", 13, weight="bold")
text(GX + 10, 825, "RX", 13, weight="bold")
wire([(880, 670), (1000, 670), (1000, 790), (GX, 790)], C["UART"])
wire([(600, 670), (600, 930), (1040, 930), (1040, 820), (GX, 820)], C["UART"])
text(1000, 664, "GPS TX → D7", 11, "middle", fill=C["UART"])
text(800, 924, "D6 (XIAO TX) → GPS RX", 11, "middle", fill=C["UART"])
for y, n, net in ((815, "VCC", "3V3"), (860, "GND", "GND")):
    text(GX + GW - 10, y + 5, n, 13, "end", "bold")
    power(GX + GW, y, net, "right", 24)
text(GX + GW / 2, GY + GH + 18, "patch antenna on U.FL", 10, "middle", fill="#666")

# ---------------- Notes ----------------
NY = 975
add(f'<rect x="40" y="{NY}" width="{W-80}" height="{H-NY-25}" rx="10" fill="#fffbe6" '
    f'stroke="#e0c060"/>')
notes = [
    "SD power: its AMS1117 regulator needs 4.5–5.5 V. On USB, use the XIAO 5V pin as drawn. On battery the 5V pin is dead: "
    "leave SD VCC open and feed 3V3 to the AMS1117 output tab instead.",
    "I2C pull-up resistors are already on the GY-521 and OLED boards, so none are needed. TX and RX cross over: "
    "XIAO D6 (TX) → GPS RX, GPS TX → XIAO D7 (RX).",
    "D2 is a boot strapping pin and stays unconnected. MPU INT is unused (the firmware polls the sensor FIFO). Optional: 0.1 µF across M1 cuts noise.",
    "Peak current on 3V3 is about 250 mA (GPS 40, OLED 20, SD 100, motor 90, IMU 4); the XIAO regulator gives 700 mA.",
]
for i, n in enumerate(notes):
    text(58, NY + 26 + 27 * i, "• " + n, 12.5, fill="#333")

# legend
for i, (name, key) in enumerate((("3V3", "3V3"), ("5V", "5V"), ("GND", "GND"), ("SDA", "I2C_SDA"),
                                 ("SCL", "I2C_SCL"), ("SPI", "SPI"), ("UART", "UART"),
                                 ("Control", "CTRL"))):
    x = 1100 + (i % 4) * 92
    y = 100 + (i // 4) * 22
    wire([(x, y), (x + 26, y)], C[key], 4)
    text(x + 32, y + 4, name, 12)

add("</svg>")
root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
os.makedirs(os.path.join(root, "docs"), exist_ok=True)
with open(os.path.join(root, "docs", "schematic.svg"), "w", encoding="utf-8") as f:
    f.write("\n".join(out))
print("wrote docs/schematic.svg")
