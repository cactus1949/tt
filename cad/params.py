DEV_L, DEV_W, DEV_T = 100.0, 58.2, 18.47
# 充电头网侧面实拍：键两端约在长边 17% 与 28%，中心 23 mm，键长约 11 mm。
# https://www.chongdiantou.com/archives/231064.html
BTN_FROM_REAR = 23.0
BTN_LEN, BTN_FACE = 11.4, 4.4
BTN_PROTRUDE = 0.4
CLR = 0.5
SLOT_X, SLOT_Y = DEV_T + 2 * CLR, DEV_L + 2 * CLR
N, MAIN_N = 6, 2
PITCH, CELL_CX, CTRL_W = 42.0, 29.0, 70.0
MAIN_W = CTRL_W + MAIN_N * PITCH
W = MAIN_W + (N - MAIN_N) * PITCH
SIDE_T, SIDE_H = 2.5, 30.0
FRONT_T, FRONT_H = 3.0, 18.0
REAR_T, REAR_H = 3.0, 50.0
FLOOR_T, BASE_H, BASE_WALL = 4.0, 45.0, 3.0
Y_FRONT, Y_BACK, COVER_H = -3.0, 136.0, 88.0
SEAM = 0.2
BTN_Y = CLR + DEV_L - BTN_FROM_REAR
BTN_Z = DEV_W + BTN_PROTRUDE
SHAFT_Y, SHAFT_Z, SHAFT_DX = BTN_Y, 63.0, -18.5
REST_DEG, PRESS_DEG = -90.0, 2.0
PAD_X, PAD_TOP, PAD_T, PAD_R = 18.5, -2.5, 1.5, 2.5
SV_L, SV_W, SV_H = 22.8, 12.2, 22.5
SV_EAR_L, SV_EAR_T, SV_EAR_POS = 32.5, 2.5, 15.5
SV_BOSS_H, SV_SPLINE_H, SV_SHAFT_OFF = 4.0, 2.0, 5.9
SV_HOLE_HALF = 13.9
PLUG_SHELL = (2.56, 8.34, 6.65)
OM_T, OM_W, OM_L = 6.5, 12.0, 18.0
OM_TOP_Z, PLUG_FLOAT = -0.3, 0.6
PLUG_Y = SLOT_Y / 2
SW_Y, SW_BODY = 25.0, (6.4, 20.0, 10.3)
MOD_Y0, MOD_Y1, MOD_HALF_X, MOD_Z0 = 12.0, 64.0, 10.0, -26.0


def slot_cx(i):
    return CTRL_W + CELL_CX + i * PITCH


def module_width(count, controller=False):
    return count * PITCH + (CTRL_W if controller else 0)


def cell_centres(count, controller=False):
    offset = CTRL_W if controller else 0
    return [offset + CELL_CX + i * PITCH for i in range(count)]
