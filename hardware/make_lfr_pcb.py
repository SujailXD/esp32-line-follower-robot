"""
make_lfr_pcb.py  -  generates the KiCad PCB for the ESP32 line follower.

Outputs (same folder):
  LFR.kicad_pcb      board with every footprint placed and every net assigned (unrouted)
  LFR.kicad_pro      project file with a "Power" net class (0.8 mm tracks)
  LFR_netlist.txt    every connection, for checking by hand
  LFR_preview.png    top view with ratsnest

Run:  D:\\Apps\\Python312\\python.exe make_lfr_pcb.py
Edit the MEASURE section if your modules differ, then run again.
"""
import json, math, os, uuid
from itertools import combinations
from PIL import Image, ImageDraw, ImageFont

OUT = os.path.dirname(os.path.abspath(__file__))

# ============ MEASURE THESE ON YOUR PARTS (mm, centre-to-centre) ============
ESP32_ROW_SPACING  = 25.4    # DOIT ESP32 DevKit V1 30-pin: gap between the two pin rows (some are 22.86)
TB6612_ROW_SPACING = 17.78   # TB6612FNG module: gap between its two 8-pin rows (some are 15.24)
BUCK_IN_OUT_GAP    = 18.0    # MP1584: IN pads to OUT pads (module is soldered with wire legs, so +/-2 mm is fine)
# ============================================================================

def uid(): return str(uuid.uuid4())

# ---------------------------------------------------------------- nets
NETS = ["", "GND", "+5V", "+3V3", "VBAT", "BAT_RAW", "VBAT_SENSE", "MUX_Z", "MUX_S0", "MUX_S1", "MUX_S2"]
NETS += [f"SENS{i}" for i in range(8)] + [f"LEDA{i}" for i in range(8)]
NETS += ["PWMA", "AIN1", "AIN2", "PWMB", "BIN1", "BIN2", "STBY", "ML_1", "ML_2", "MR_1", "MR_2",
         "ENC_LA", "ENC_LB", "ENC_RA", "ENC_RB", "SDA", "SCL", "BTN_START", "BTN_CAL", "LED_IO", "LED_A"]
NET_ID = {n: i for i, n in enumerate(NETS)}
POWER_NETS = ["GND", "+5V", "VBAT", "BAT_RAW", "ML_1", "ML_2", "MR_1", "MR_2"]

# ---------------------------------------------------------------- board outline
BAR_W, BAR_D = 110.0, 26.0          # front sensor bar
BODY_X0, BODY_X1, BODY_Y1 = 14.0, 96.0, 126.0
CH = 2.0                            # corner chamfer
OUTLINE = [(CH, 0), (BAR_W - CH, 0), (BAR_W, CH), (BAR_W, BAR_D), (BODY_X1, BAR_D),
           (BODY_X1, BODY_Y1 - CH), (BODY_X1 - CH, BODY_Y1), (BODY_X0 + CH, BODY_Y1),
           (BODY_X0, BODY_Y1 - CH), (BODY_X0, BAR_D), (0, BAR_D), (0, CH)]

# keep-out areas: no tracks/vias/parts, copper pour allowed -> safe to drill for brackets
KEEPOUTS = {
    "CASTER":  (42.0, 28.0, 64.0, 42.0),
    "MOTOR_L": (BODY_X0, 110.0, 44.0, BODY_Y1),
    "MOTOR_R": (66.0, 110.0, BODY_X1, BODY_Y1),
}

# ---------------------------------------------------------------- footprint model
footprints = []   # dicts: ref, value, x, y, side, pads[], lines[], circles[], texts[], body(rect abs)

def add_fp(ref, value, x, y, pads, side="F", lines=(), circles=(), texts=(), body=None, ref_at=(0, -2.5)):
    fp = dict(ref=ref, value=value, x=x, y=y, side=side, pads=list(pads), lines=list(lines),
              circles=list(circles), texts=list(texts), body=body, ref_at=ref_at)
    footprints.append(fp)
    return fp

def pad(num, lx, ly, net, size=1.7, drill=1.0, shape="circle"):
    return dict(num=str(num), lx=lx, ly=ly, net=net, size=size, drill=drill, shape=shape, npth=False)

def npth(lx, ly, d):
    return dict(num="", lx=lx, ly=ly, net="", size=d, drill=d, shape="circle", npth=True)

def rect_lines(x0, y0, x1, y1):
    return [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]

# ---------------- sensors (bottom side) + their resistors
SENSOR_X = [13 + 12 * i for i in range(8)]
SENSOR_Y = 6.0
for i, sx in enumerate(SENSOR_X):
    # Official KiCad Vishay_TCRT5000 geometry. 1=C (collector) 2=E 3=A (LED anode) 4=K (LED cathode)
    # Footprint origin offset so the body is centred on sx; mirrored because it sits on the bottom.
    ox = sx + 2.75
    pads_ = [pad(1, 0, 0, f"SENS{i}", 2.0, 1.0, "rect"), pad(2, 0, 2.54, "GND", 2.0, 1.0),
             pad(3, 5.5, 2.54, f"LEDA{i}", 2.0, 1.0), pad(4, 5.5, 0, "GND", 2.0, 1.0),
             npth(-1.9, 3.72, 1.0), npth(2.75, -0.63, 2.5), npth(2.75, 3.17, 2.5)]
    add_fp(f"Q{i+1}", "TCRT5000", ox, SENSOR_Y, pads_, side="B",
           lines=rect_lines(-2.25, -1.8, 7.75, 4.3),
           texts=[("PT", 0.0, 5.3, 0.8), ("LED", 5.5, 5.3, 0.8)],
           body=(sx - 5.0, SENSOR_Y - 1.8, sx + 5.0, SENSOR_Y + 4.3), ref_at=(2.75, -3.0))

def upright_res(ref, value, x, y, net1, net2, vertical=True):
    dx, dy = (0, 2.54) if vertical else (2.54, 0)
    return add_fp(ref, value, x, y, [pad(1, 0, 0, net1, 1.6, 0.8), pad(2, dx, dy, net2, 1.6, 0.8)],
                  circles=[(0, 0, 1.25)], texts=[(value, 0, -2.1 if vertical else 0, 0.8)] if False else [],
                  body=(x - 1.3, y - 1.3, x + dx + 1.3 if not vertical else x + 1.3, y + dy + 0.8),
                  ref_at=(0, -2.2) if vertical else (1.27, -2.0))

rnum = [1]
def R(value, x, y, n1, n2, vertical=True):
    ref = f"R{rnum[0]}"; rnum[0] += 1
    return upright_res(ref, value, x, y, n1, n2, vertical)

for i, sx in enumerate(SENSOR_X):
    R("220", sx - 2.75, 15.0, "+5V", f"LEDA{i}")      # IR LED current
    R("10k", sx + 2.75, 15.0, "+3V3", f"SENS{i}")     # phototransistor pull-up (3.3 V!)

# ---------------- ESP32 DevKit V1 30-pin (female headers)
ESP_X, ESP_Y = 55.0, 66.0                     # x = centre, y = pin 1 (EN)
ESP_LEFT  = ["EN", "VP36", "VN39", "D34", "D35", "D32", "D33", "D25", "D26", "D27", "D14", "D12", "D13", "GND", "VIN"]
ESP_RIGHT = ["D23", "D22", "TX0", "RX0", "D21", "D19", "D18", "D5", "TX2", "RX2", "D4", "D2", "D15", "GND", "3V3"]
ESP_NET = {"VP36": "MUX_Z", "VN39": "VBAT_SENSE", "D34": "ENC_LA", "D35": "ENC_LB", "D32": "ENC_RA",
           "D33": "ENC_RB", "D25": "PWMA", "D26": "AIN1", "D27": "AIN2", "D14": "BIN1", "D12": "STBY",
           "D13": "PWMB", "GND": "GND", "VIN": "+5V", "D22": "SCL", "D21": "SDA", "D18": "MUX_S2",
           "D5": "BTN_START", "TX2": "MUX_S1", "RX2": "MUX_S0", "D4": "BIN2", "D2": "LED_IO",
           "D15": "BTN_CAL", "3V3": "+3V3"}
h = ESP32_ROW_SPACING / 2
ep, et = [], []
for k, name in enumerate(ESP_LEFT):
    ep.append(pad(k + 1, -h, k * 2.54, ESP_NET.get(name, ""), shape="rect" if k == 0 else "circle"))
    et.append((name, -h + 2.6, k * 2.54, 0.8))
for k, name in enumerate(ESP_RIGHT):
    ep.append(pad(k + 16, h, k * 2.54, ESP_NET.get(name, "")))
    et.append((name, h - 2.6, k * 2.54, 0.8))
et += [("ESP32 DEVKIT V1", 0, 8.0, 1.0), ("ANTENNA", 0, -6.5, 1.0), ("USB", 0, 39.0, 1.0)]
add_fp("U1", "ESP32_DevKit_V1_30pin", ESP_X, ESP_Y, ep,
       lines=rect_lines(-14, -10, 14, 41.5), texts=et,
       body=(ESP_X - 14, ESP_Y - 10, ESP_X + 14, ESP_Y + 41.5), ref_at=(0, -11.5))

# ---------------- 74HC4051 (DIP-16 socket), placed rotated: pins 1-8 bottom row L->R, 9-16 top row R->L
MUX_X, MUX_Y = 70.0, 37.62                     # pin 1
HC4051 = {1: "SENS4", 2: "SENS6", 3: "MUX_Z", 4: "SENS7", 5: "SENS5", 6: "GND", 7: "GND", 8: "GND",
          9: "MUX_S2", 10: "MUX_S1", 11: "MUX_S0", 12: "SENS3", 13: "SENS0", 14: "SENS1", 15: "SENS2", 16: "+3V3"}
mp = []
for p in range(1, 17):
    if p <= 8: lx, ly = (p - 1) * 2.54, 0
    else:      lx, ly = (16 - p) * 2.54, -7.62
    mp.append(pad(p, lx, ly, HC4051[p], 1.6, 0.8, "rect" if p == 1 else "circle"))
add_fp("U2", "74HC4051 (DIP-16)", MUX_X, MUX_Y, mp,
       lines=rect_lines(-1.3, -6.6, 19.1, -1.0) + [(-1.3, -4.6, -0.3, -3.8), (-0.3, -3.8, -1.3, -3.0)],
       texts=[("74HC4051", 8.9, -3.8, 1.0)],
       body=(MUX_X - 1.6, MUX_Y - 9.0, MUX_X + 19.4, MUX_Y + 1.4), ref_at=(8.9, -10.0))
C_ = [1]
def C(value, x, y, n1, n2, pitch=5.08, vertical=True, elec=False):
    ref = f"C{C_[0]}"; C_[0] += 1
    dx, dy = (0, pitch) if vertical else (pitch, 0)
    cx, cy = dx / 2, dy / 2
    if elec:
        return add_fp(ref, value, x, y, [pad(1, 0, 0, n1, 1.6, 0.8, "rect"), pad(2, dx, dy, n2, 1.6, 0.8)],
                      circles=[(cx, cy, 2.6)], texts=[("+", cx - 3.2 if not vertical else -1.8, cy - 1.6 if not vertical else -1.2, 1.0)],
                      body=(x + cx - 2.6, y + cy - 2.6, x + cx + 2.6, y + cy + 2.6), ref_at=(cx, cy - 3.6 if not vertical else -3.6))
    return add_fp(ref, value, x, y, [pad(1, 0, 0, n1, 1.6, 0.8), pad(2, dx, dy, n2, 1.6, 0.8)],
                  lines=rect_lines(-1.0, -1.0, dx + 1.0, dy + 1.0) if False else [],
                  body=(x - 1.2, y - 1.2, x + dx + 1.2, y + dy + 1.2), ref_at=(-2.2, cy) if vertical else (cx, -2.0))

C("100n", 66.5, 30.0, "+3V3", "GND")           # mux decoupling (next to pin 16)

# ---------------- TB6612FNG module
TB_X, TB_Y = 20.0, 82.0                        # power row x, pin 1 y
TB_PWR = [("VM", "VBAT"), ("VCC", "+3V3"), ("GND", "GND"), ("AO1", "ML_1"), ("AO2", "ML_2"),
          ("BO2", "MR_2"), ("BO1", "MR_1"), ("GND", "GND")]
TB_CTL = [("PWMA", "PWMA"), ("AIN2", "AIN2"), ("AIN1", "AIN1"), ("STBY", "STBY"), ("BIN1", "BIN1"),
          ("BIN2", "BIN2"), ("PWMB", "PWMB"), ("GND", "GND")]
tp, tt = [], []
for k, (lab, net) in enumerate(TB_PWR):
    tp.append(pad(k + 1, 0, k * 2.54, net, shape="rect" if k == 0 else "circle")); tt.append((lab, 2.6, k * 2.54, 0.8))
for k, (lab, net) in enumerate(TB_CTL):
    tp.append(pad(k + 9, TB6612_ROW_SPACING, k * 2.54, net)); tt.append((lab, TB6612_ROW_SPACING - 2.9, k * 2.54, 0.8))
tt.append(("TB6612", TB6612_ROW_SPACING / 2, 20.3, 1.0))
w = TB6612_ROW_SPACING
add_fp("U3", "TB6612FNG_module", TB_X, TB_Y, tp,
       lines=rect_lines(-1.4, -1.4, w + 1.4, 18.0 + 3.6), texts=tt,
       body=(TB_X - 1.4, TB_Y - 1.4, TB_X + w + 1.4, TB_Y + 21.6), ref_at=(w / 2, -2.6))
C("100u", 25.5, 77.0, "VBAT", "GND", pitch=2.0, vertical=False, elec=True)   # VM bulk
C("100n", 31.0, 77.0, "VBAT", "GND", vertical=False)                          # VM ceramic

# ---------------- MP1584 buck (wire-leg mounted)
BK_X, BK_Y = 76.0, 76.0
bp = [pad(1, 0, 0, "VBAT", 2.0, 1.0, "rect"), pad(2, 11.0, 0, "GND", 2.0, 1.0),
      pad(3, 0, BUCK_IN_OUT_GAP, "+5V", 2.0, 1.0, "rect"), pad(4, 11.0, BUCK_IN_OUT_GAP, "GND", 2.0, 1.0)]
add_fp("U4", "MP1584_buck_5V", BK_X, BK_Y, bp,
       lines=rect_lines(-2.5, -2.5, 13.5, BUCK_IN_OUT_GAP + 2.5),
       texts=[("IN+", 0, 2.4, 0.8), ("IN-", 11.0, 2.4, 0.8), ("OUT+", 0, BUCK_IN_OUT_GAP - 2.4, 0.8),
              ("OUT-", 11.0, BUCK_IN_OUT_GAP - 2.4, 0.8), ("MP1584", 5.5, BUCK_IN_OUT_GAP / 2 - 1.2, 1.0),
              ("SET 5.0V", 5.5, BUCK_IN_OUT_GAP / 2 + 1.0, 1.0), ("FIRST!", 5.5, BUCK_IN_OUT_GAP / 2 + 2.8, 1.0)],
       body=(BK_X - 2.5, BK_Y - 2.5, BK_X + 13.5, BK_Y + BUCK_IN_OUT_GAP + 2.5), ref_at=(5.5, -3.6))

# ---------------- +5V bulk at ESP32 VIN
C("100u", 34.0, 107.0, "+5V", "GND", pitch=2.0, vertical=False, elec=True)
C("100n", 82.0, 101.0, "+5V", "GND", vertical=False)

# ---------------- battery + switch wire pads
def wire_pads(ref, value, x, y, n1, n2, l1, l2):
    return add_fp(ref, value, x, y, [pad(1, 0, 0, n1, 2.6, 1.3, "rect"), pad(2, 5.08, 0, n2, 2.6, 1.3)],
                  texts=[(l1, 0, 2.6, 0.9), (l2, 5.08, 2.6, 0.9)],
                  body=(x - 1.5, y - 1.5, x + 6.6, y + 1.5), ref_at=(2.54, -2.6))
wire_pads("J1", "Battery 2S", 87.0, 47.0, "BAT_RAW", "GND", "BAT+", "BAT-")
wire_pads("J2", "Power switch", 87.0, 57.0, "BAT_RAW", "VBAT", "SW", "SW")

# ---------------- motor + encoder headers (1x6): M+ M- GND 3V3 A B
def motor_header(ref, value, x, y, side):
    nets = [f"M{side}_1", f"M{side}_2", "GND", "+3V3", f"ENC_{side}A", f"ENC_{side}B"]
    labs = ["M1", "M2", "G", "3V3", "A", "B"]
    return add_fp(ref, value, x, y, [pad(k + 1, k * 2.54, 0, n, shape="rect" if k == 0 else "circle") for k, n in enumerate(nets)],
                  texts=[(l, k * 2.54, 2.3, 0.8) for k, l in enumerate(labs)],
                  lines=rect_lines(-1.3, -1.3, 14.0, 1.3),
                  body=(x - 1.3, y - 1.3, x + 14.0, y + 1.3), ref_at=(6.35, -2.4))
motor_header("J3", "Left motor", 17.0, 106.0, "L")
motor_header("J4", "Right motor", 79.0, 106.0, "R")

# ---------------- pull-ups / pull-down / battery divider (left, above TB6612)
for k, net in enumerate(["ENC_LA", "ENC_LB", "ENC_RA", "ENC_RB"]):
    R("10k", 17.0 + k * 3.0, 67.0, "+3V3", net)
R("10k", 29.0, 67.0, "STBY", "GND")                   # STBY pull-DOWN (motors off during boot)
R("100k", 33.0, 67.0, "VBAT", "VBAT_SENSE")           # battery divider top
R("33k", 36.0, 67.0, "VBAT_SENSE", "GND")             # battery divider bottom
C("100n", 39.0, 62.0, "VBAT_SENSE", "GND", pitch=2.54)

# ---------------- buttons, LED, OLED (front-left)
def tact(ref, value, x, y, net):
    # Diagonal pads are always on opposite contacts, whichever way the switch is turned.
    return add_fp(ref, value, x, y, [pad(1, 0, 0, net, 2.0, 1.1, "rect"), pad("", 6.5, 0, "", 2.0, 1.1),
                                     pad("", 0, 4.5, "", 2.0, 1.1), pad(2, 6.5, 4.5, "GND", 2.0, 1.1)],
                  lines=rect_lines(0.25, -0.75, 6.25, 5.25), circles=[(3.25, 2.25, 1.7)],
                  body=(x - 1, y - 1, x + 7.5, y + 5.5), ref_at=(3.25, -2.2))
tact("SW1", "START", 17.0, 30.0, "BTN_START")
tact("SW2", "CAL", 17.0, 40.0, "BTN_CAL")
add_fp("D1", "LED 3mm", 30.0, 31.0, [pad(1, 0, 0, "LED_A", 1.8, 0.9, "rect"), pad(2, 2.54, 0, "GND", 1.8, 0.9)],
       circles=[(1.27, 0, 1.9)], texts=[("A", -1.6, 2.4, 0.8)], body=(28.6, 29.1, 33.2, 32.9), ref_at=(1.27, -2.8))
R("220", 37.0, 30.0, "LED_IO", "LED_A")
add_fp("J5", "OLED I2C (optional)", 26.0, 50.0,
       [pad(k + 1, k * 2.54, 0, n, shape="rect" if k == 0 else "circle") for k, n in enumerate(["GND", "+3V3", "SCL", "SDA"])],
       texts=[(l, k * 2.54, 2.3, 0.8) for k, l in enumerate(["G", "V", "SCL", "SDA"])],
       lines=rect_lines(-1.3, -1.3, 8.9, 1.3), body=(24.7, 48.7, 34.9, 51.3), ref_at=(3.8, -2.4))

# ---------------------------------------------------------------- geometry helpers
def abs_pads(fp):
    s = -1 if fp["side"] == "B" else 1
    for p in fp["pads"]:
        yield p, fp["x"] + s * p["lx"], fp["y"] + p["ly"]

def point_in_poly(x, y, poly):
    inside = False
    for (x1, y1), (x2, y2) in zip(poly, poly[1:] + poly[:1]):
        if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
            inside = not inside
    return inside

def dist_to_outline(x, y):
    best = 1e9
    for (x1, y1), (x2, y2) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
        dx, dy = x2 - x1, y2 - y1
        t = max(0, min(1, ((x - x1) * dx + (y - y1) * dy) / (dx * dx + dy * dy)))
        best = min(best, math.hypot(x - x1 - t * dx, y - y1 - t * dy))
    return best

# ---------------------------------------------------------------- checks
def run_checks():
    problems = []
    allp = [(fp, p, x, y) for fp in footprints for p, x, y in abs_pads(fp)]
    for (f1, p1, x1, y1), (f2, p2, x2, y2) in combinations(allp, 2):
        if f1 is f2: continue
        gap = math.hypot(x1 - x2, y1 - y2) - p1["size"] / 2 - p2["size"] / 2
        if gap < 0.5:
            problems.append(f"pads too close ({gap:.2f} mm): {f1['ref']}.{p1['num']} / {f2['ref']}.{p2['num']}")
    for fp, p, x, y in allp:
        if not point_in_poly(x, y, OUTLINE) or dist_to_outline(x, y) < p["size"] / 2 + 0.5:
            problems.append(f"pad off/near board edge: {fp['ref']}.{p['num']} at ({x:.1f},{y:.1f})")
        for name, (a, b, c, d) in KEEPOUTS.items():
            if a - 0.5 < x < c + 0.5 and b - 0.5 < y < d + 0.5:
                problems.append(f"pad inside keep-out {name}: {fp['ref']}.{p['num']}")
    # top-side body overlaps (bottom side only has sensors)
    tops = [fp for fp in footprints if fp["side"] == "F" and fp["body"]]
    for a, b in combinations(tops, 2):
        A, B = a["body"], b["body"]
        if A[0] < B[2] and B[0] < A[2] and A[1] < B[3] and B[1] < A[3]:
            # small parts may sit under raised modules (ESP32/TB6612 on headers) -> still report, they must not
            problems.append(f"bodies overlap: {a['ref']} / {b['ref']}")
    bots = [fp for fp in footprints if fp["side"] == "B"]
    for a, b in combinations(bots, 2):
        A, B = a["body"], b["body"]
        if A[0] < B[2] and B[0] < A[2] and A[1] < B[3] and B[1] < A[3]:
            problems.append(f"bottom bodies overlap: {a['ref']} / {b['ref']}")
    # every net with a pad must have >= 2 pads
    cnt = {}
    for fp, p, x, y in allp:
        if p["net"]: cnt[p["net"]] = cnt.get(p["net"], 0) + 1
    for n in NETS[1:]:
        if cnt.get(n, 0) < 2: problems.append(f"net {n} has {cnt.get(n,0)} pad(s)")
    return problems, cnt

# ---------------------------------------------------------------- KiCad writer
def eff(size, mirror=False):
    j = " (justify mirror)" if mirror else ""
    return f'(effects (font (size {size} {size}) (thickness 0.15)){j})'

def fp_sexpr(fp):
    B = fp["side"] == "B"
    s = -1 if B else 1
    cu, silk, fab = ("B.Cu", "B.SilkS", "B.Fab") if B else ("F.Cu", "F.SilkS", "F.Fab")
    o = [f'\t(footprint "LFR:{fp["value"].split(" ")[0]}"', f'\t\t(layer "{cu}")', f'\t\t(uuid "{uid()}")',
         f'\t\t(at {fp["x"]:.3f} {fp["y"]:.3f})']
    rx, ry = fp["ref_at"]
    o.append(f'\t\t(property "Reference" "{fp["ref"]}" (at {s*rx:.3f} {ry:.3f} 0) (layer "{silk}") (uuid "{uid()}") {eff(1.0, B)})')
    o.append(f'\t\t(property "Value" "{fp["value"]}" (at 0 0 0) (layer "{fab}") (hide yes) (uuid "{uid()}") {eff(1.0, B)})')
    o.append('\t\t(attr through_hole)')
    for (x1, y1, x2, y2) in fp["lines"]:
        o.append(f'\t\t(fp_line (start {s*x1:.3f} {y1:.3f}) (end {s*x2:.3f} {y2:.3f}) (stroke (width 0.15) (type solid)) (layer "{silk}") (uuid "{uid()}"))')
    for (cx, cy, r) in fp["circles"]:
        o.append(f'\t\t(fp_circle (center {s*cx:.3f} {cy:.3f}) (end {s*cx + r:.3f} {cy:.3f}) (stroke (width 0.15) (type solid)) (fill none) (layer "{silk}") (uuid "{uid()}"))')
    for (t, tx, ty, size) in fp["texts"]:
        o.append(f'\t\t(fp_text user "{t}" (at {s*tx:.3f} {ty:.3f} 0) (layer "{silk}") (uuid "{uid()}") {eff(size, B)})')
    for p in fp["pads"]:
        if p["npth"]:
            o.append(f'\t\t(pad "" np_thru_hole circle (at {s*p["lx"]:.3f} {p["ly"]:.3f}) (size {p["size"]} {p["size"]}) (drill {p["drill"]}) (layers "*.Cu" "*.Mask") (uuid "{uid()}"))')
            continue
        net = f' (net {NET_ID[p["net"]]} "{p["net"]}")' if p["net"] else ""
        o.append(f'\t\t(pad "{p["num"]}" thru_hole {p["shape"]} (at {s*p["lx"]:.3f} {p["ly"]:.3f}) (size {p["size"]} {p["size"]}) (drill {p["drill"]}) (layers "*.Cu" "*.Mask"){net} (uuid "{uid()}"))')
    o.append('\t)')
    return "\n".join(o)

def poly_pts(pts):
    return "(pts " + " ".join(f"(xy {x:.3f} {y:.3f})" for x, y in pts) + ")"

def write_pcb():
    L = ['(kicad_pcb', '\t(version 20240108)', '\t(generator "lfr_gen")', '\t(generator_version "8.0")',
         '\t(general (thickness 1.6) (legacy_teardrops no))', '\t(paper "A4")',
         '\t(title_block (title "Line Follower Robot - ESP32") (rev "1"))', '\t(layers',
         '\t\t(0 "F.Cu" signal)', '\t\t(31 "B.Cu" signal)', '\t\t(32 "B.Adhes" user "B.Adhesive")',
         '\t\t(33 "F.Adhes" user "F.Adhesive")', '\t\t(34 "B.Paste" user)', '\t\t(35 "F.Paste" user)',
         '\t\t(36 "B.SilkS" user "B.Silkscreen")', '\t\t(37 "F.SilkS" user "F.Silkscreen")',
         '\t\t(38 "B.Mask" user)', '\t\t(39 "F.Mask" user)', '\t\t(40 "Dwgs.User" user "User.Drawings")',
         '\t\t(41 "Cmts.User" user "User.Comments")', '\t\t(42 "Eco1.User" user "User.Eco1")',
         '\t\t(43 "Eco2.User" user "User.Eco2")', '\t\t(44 "Edge.Cuts" user)', '\t\t(45 "Margin" user)',
         '\t\t(46 "B.CrtYd" user "B.Courtyard")', '\t\t(47 "F.CrtYd" user "F.Courtyard")',
         '\t\t(48 "B.Fab" user)', '\t\t(49 "F.Fab" user)', '\t)',
         '\t(setup (pad_to_mask_clearance 0))']
    for i, n in enumerate(NETS):
        L.append(f'\t(net {i} "{n}")')
    for fp in footprints:
        L.append(fp_sexpr(fp))
    for (x1, y1), (x2, y2) in zip(OUTLINE, OUTLINE[1:] + OUTLINE[:1]):
        L.append(f'\t(gr_line (start {x1:.3f} {y1:.3f}) (end {x2:.3f} {y2:.3f}) (stroke (width 0.1) (type default)) (layer "Edge.Cuts") (uuid "{uid()}"))')
    # silkscreen notes
    notes = [("LFR v1  ESP32", 55.0, 22.5, "F.SilkS", 1.5), ("FRONT", 55.0, 2.5, "F.SilkS", 1.2),
             ("CASTER - drill to fit", 53.0, 35.0, "F.SilkS", 1.0),
             ("LEFT MOTOR - drill bracket", 29.0, 118.0, "B.SilkS", 1.0),
             ("RIGHT MOTOR - drill bracket", 81.0, 118.0, "B.SilkS", 1.0),
             ("SENSORS ON THIS SIDE", 55.0, 13.5, "B.SilkS", 1.0)]
    for i in range(8):
        notes.append((f"S{i+1}", SENSOR_X[i], 20.5, "F.SilkS", 1.0))
    for t, x, y, layer, size in notes:
        L.append(f'\t(gr_text "{t}" (at {x:.2f} {y:.2f} 0) (layer "{layer}") (uuid "{uid()}") {eff(size, layer.startswith("B"))})')
    for name, (a, b, c, d) in KEEPOUTS.items():
        L.append(f'\t(gr_rect (start {a} {b}) (end {c} {d}) (stroke (width 0.15) (type default)) (fill none) (layer "{"F.SilkS" if name == "CASTER" else "B.SilkS"}") (uuid "{uid()}"))')
    # GND pours (press B in KiCad to fill)
    for layer in ("F.Cu", "B.Cu"):
        L.append(f'\t(zone (net 1) (net_name "GND") (layer "{layer}") (uuid "{uid()}") (hatch edge 0.5) '
                 f'(connect_pads (clearance 0.3)) (min_thickness 0.25) (filled_areas_thickness no) '
                 f'(fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon {poly_pts(OUTLINE)}))')
    for name, (a, b, c, d) in KEEPOUTS.items():
        L.append(f'\t(zone (net 0) (net_name "") (layers "F.Cu" "B.Cu") (uuid "{uid()}") (name "{name}") (hatch edge 0.5) '
                 f'(connect_pads (clearance 0)) (min_thickness 0.25) (filled_areas_thickness no) '
                 f'(keepout (tracks not_allowed) (vias not_allowed) (pads not_allowed) (copperpour allowed) (footprints not_allowed)) '
                 f'(fill (thermal_gap 0.5) (thermal_bridge_width 0.5)) (polygon {poly_pts([(a,b),(c,b),(c,d),(a,d)])}))')
    L.append(')')
    with open(os.path.join(OUT, "LFR.kicad_pcb"), "w", encoding="utf-8") as f:
        f.write("\n".join(L) + "\n")

def write_pro():
    base = dict(clearance=0.2, diff_pair_gap=0.25, diff_pair_via_gap=0.25, diff_pair_width=0.2,
                line_style=0, microvia_diameter=0.3, microvia_drill=0.1, pcb_color="rgba(0, 0, 0, 0.000)",
                schematic_color="rgba(0, 0, 0, 0.000)", wire_width=6, bus_width=12)
    pro = {
        "board": {"design_settings": {"rules": {"min_clearance": 0.2, "min_track_width": 0.2,
                                                 "min_via_diameter": 0.6, "min_through_hole_diameter": 0.3,
                                                 "min_copper_edge_clearance": 0.5}}},
        "meta": {"filename": "LFR.kicad_pro", "version": 1},
        "net_settings": {
            "classes": [dict(base, name="Default", track_width=0.3, via_diameter=0.7, via_drill=0.35),
                        dict(base, name="Power", clearance=0.3, track_width=0.8, via_diameter=1.0, via_drill=0.5)],
            "meta": {"version": 3},
            "net_colors": None,
            "netclass_assignments": None,
            "netclass_patterns": [{"netclass": "Power", "pattern": n} for n in POWER_NETS],
        },
    }
    with open(os.path.join(OUT, "LFR.kicad_pro"), "w", encoding="utf-8") as f:
        json.dump(pro, f, indent=2)

def write_netlist():
    by = {}
    for fp in footprints:
        for p, x, y in abs_pads(fp):
            if p["net"]: by.setdefault(p["net"], []).append(f'{fp["ref"]}.{p["num"]}')
    with open(os.path.join(OUT, "LFR_netlist.txt"), "w", encoding="utf-8") as f:
        f.write("LFR v1 netlist (ref.pin)\n\n")
        for n in NETS[1:]:
            f.write(f"{n:12s} {', '.join(by.get(n, []))}\n")
        f.write("\nParts:\n")
        for fp in footprints:
            f.write(f'  {fp["ref"]:5s} {fp["value"]}{"  (BOTTOM side)" if fp["side"] == "B" else ""}\n')

# ---------------------------------------------------------------- preview
def write_preview():
    S, M = 8, 20
    W, H = int(BAR_W * S + 2 * M), int(BODY_Y1 * S + 2 * M)
    img = Image.new("RGB", (W, H), (245, 245, 240))
    d = ImageDraw.Draw(img)
    P = lambda x, y: (M + x * S, M + y * S)
    try: font = ImageFont.truetype("arial.ttf", 11); big = ImageFont.truetype("arialbd.ttf", 13)
    except Exception: font = big = ImageFont.load_default()
    d.polygon([P(x, y) for x, y in OUTLINE], fill=(28, 92, 56), outline=(230, 230, 200))
    for name, (a, b, c, e) in KEEPOUTS.items():
        d.rectangle([P(a, b), P(c, e)], outline=(255, 200, 80), width=2)
        d.text(P(a + 1, b + 1), name, fill=(255, 200, 80), font=font)
    # ratsnest (MST per net, GND skipped -> pour)
    pts = {}
    for fp in footprints:
        for p, x, y in abs_pads(fp):
            if p["net"]: pts.setdefault(p["net"], []).append((x, y))
    for net, ps in pts.items():
        if net == "GND" or len(ps) < 2: continue
        inn, out = [ps[0]], ps[1:]
        while out:
            a, b = min(((a, b) for a in inn for b in out), key=lambda t: math.dist(*t))
            d.line([P(*a), P(*b)], fill=(140, 200, 255) if net not in POWER_NETS else (255, 120, 120), width=1)
            inn.append(b); out.remove(b)
    for fp in footprints:
        col = (120, 170, 255) if fp["side"] == "B" else (255, 255, 255)
        if fp["body"]:
            a, b, c, e = fp["body"]
            d.rectangle([P(a, b), P(c, e)], outline=col, width=1)
        for p, x, y in abs_pads(fp):
            r = p["size"] / 2 * S
            if p["npth"]:
                d.ellipse([P(x, y)[0] - r, P(x, y)[1] - r, P(x, y)[0] + r, P(x, y)[1] + r], fill=(20, 20, 20))
            else:
                fill = (90, 90, 90) if p["net"] == "" else (212, 175, 55)
                shape = d.rectangle if p["shape"] == "rect" else d.ellipse
                shape([P(x, y)[0] - r, P(x, y)[1] - r, P(x, y)[0] + r, P(x, y)[1] + r], fill=fill)
        x0 = fp["body"][0] if fp["body"] else fp["x"]
        y0 = fp["body"][1] if fp["body"] else fp["y"]
        d.text((P(x0, y0)[0] + 2, P(x0, y0)[1] - 13), fp["ref"], fill=col, font=big)
    d.text((M, H - M + 3), "white = top side   blue = bottom side (sensors)   gold = pads   red/blue lines = power/signal ratsnest   GND via pour",
           fill=(60, 60, 60), font=font)
    img.save(os.path.join(OUT, "LFR_preview.png"))

if __name__ == "__main__":
    problems, cnt = run_checks()
    write_pcb(); write_pro(); write_netlist(); write_preview()
    print(f"{len(footprints)} footprints, {sum(len(f['pads']) for f in footprints)} pads, {len(NETS)-1} nets")
    print("CHECKS:", "all passed" if not problems else f"{len(problems)} problem(s)")
    for p in problems: print("  -", p)
