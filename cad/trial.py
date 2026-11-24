"""单槽试装夹具。

这不是整机打印定稿。滑座用来把 v0.5 的短压头对准尚未实测的电源键，
压头长槽用来配尚未到手的舵盘孔。
"""

from build123d import Pos, RegularPolygon, Rot, extrude

import model as M
from params import *

# 相对照片名义键位（距后端 23 mm）的滑移行程，单位 mm。
# 负值把压头移向设备前方，正值移向后端，仍能退回旧的 10 mm 假设。
SHIFT_BACK = 8.0
SHIFT_FORWARD = 15.0
SCREW_Y = (64.0, 104.0)


def _axis_x():
    """返回 0 号槽舵机轴的 X 坐标。

    Returns:
        float: 轴心 X，单位 mm。

    Examples:
        >>> round(_axis_x(), 1)
        80.5
    """
    return slot_cx(0) + SHAFT_DX


def _device():
    """返回放在 0 号槽里的设备实体。

    Returns:
        Part: 设备包络，单位 mm。

    Examples:
        >>> _device().bounding_box().max.Z > 50
        True
    """
    return Pos(slot_cx(0), CLR, 0) * M.device()


def trial_head():
    """生成带舵盘长槽的短压头。

    花键孔仍在转轴上。沿臂长 4–14 mm 的通槽容纳一颗 M2，
    用来对准购买舵盘上尚未测量的孔，而不是假定孔距为 5 mm 和 10 mm。

    Returns:
        Part: 单个压头实体，局部坐标，单位 mm。

    Examples:
        >>> trial_head().is_valid
        True
    """
    head = M.cyl_y(0, -1.5, 0, 3, 3)
    head += M.B(0, PAD_X + 2.5, -1.5, 1.5, -2, 2)
    head += M.B(PAD_X - 2.5, PAD_X + 2.5, -2.5, 2.5, PAD_TOP, 2)
    head -= M.cyl_y(0, -4, 0, 1.1, 8)
    head -= M.B(3.2, 14.8, -4, 4, -1.35, 1.35)
    return head


def trial_moving(progress, shift=0.0):
    """把试装压头放到某一行程和滑移量。

    Args:
        progress (float): 0 为收起，1 为按下。
        shift (float): 沿 Y 的滑移，单位 mm。负值朝设备前方。

    Returns:
        Part: 放到世界坐标后的压头。

    Examples:
        >>> trial_moving(0).bounding_box().max.Z > SHAFT_Z
        True
    """
    angle = REST_DEG + (PRESS_DEG - REST_DEG) * progress
    origin = Pos(_axis_x(), SHAFT_Y + shift, SHAFT_Z) * Rot(0, angle, 0)
    return origin * trial_head()


def _servo_cluster():
    """生成与 v0.5 相同的舵机支架和止挡，但不含槽底板。

    Returns:
        Part: 支架与止挡的并集。

    Examples:
        >>> _servo_cluster().is_valid
        True
    """
    axis_x = _axis_x()
    hub_z = SHAFT_Z + SV_SHAFT_OFF - SV_L / 2
    plate_y0, plate_y1 = SHAFT_Y - 22.5, SHAFT_Y - 16.5
    bracket = M.B(axis_x - 6.6, axis_x + 6.2, plate_y0, plate_y1, 0, 77.3)
    bracket -= M.B(
        axis_x - SV_W / 2 - 0.3,
        axis_x + SV_W / 2 + 0.3,
        plate_y0 - 1,
        plate_y1 + 1,
        hub_z - SV_L / 2 - 0.3,
        hub_z + SV_L / 2 + 0.3,
    )
    for offset in (-SV_HOLE_HALF, SV_HOLE_HALF):
        bracket -= M.cyl_y(axis_x, plate_y0 - 1, hub_z + offset, 1.1, 8)
    bracket -= M.B(axis_x - 3, axis_x + 3, plate_y0 - 1, plate_y1 + 1, 10, 36)
    stop_x = axis_x + 5
    # 下段避开设备侧壁；螺母在侧壁高度之上，可以更宽。
    stop = M.B(axis_x, axis_x + 5.6, SHAFT_Y - 4, SHAFT_Y + 4, 0, 32)
    stop += M.B(axis_x, axis_x + 8.4, SHAFT_Y - 4, SHAFT_Y + 4, 32, 55)
    stop -= M.cyl_z(stop_x, SHAFT_Y, 43, 1.7, 20)
    stop -= Pos(stop_x, SHAFT_Y, 50) * extrude(RegularPolygon(3.3, 6), amount=2.6)
    stop -= M.B(stop_x - 3.3, stop_x + 3.3, SHAFT_Y - 5, SHAFT_Y, 50, 52.6)
    return bracket + stop


def trial_sled():
    """生成可沿 Y 滑动的舵机滑座。

    两条长槽相对名义位置各有前后余量，锁紧螺丝固定在底座上。
    滑座侧面停在设备左侧面之外，避免插入时相撞。

    Returns:
        Part: 单个滑座实体，单位 mm。

    Examples:
        >>> trial_sled().is_valid
        True
    """
    axis_x = _axis_x()
    shoe = M.B(axis_x - 14, axis_x + 5.2, 48, 118, 0, 5)
    for center in SCREW_Y:
        shoe -= M.B(axis_x - 1.7, axis_x + 1.7, center - SHIFT_BACK, center + SHIFT_FORWARD, -1, 7)
    return shoe + _servo_cluster()


def trial_base():
    """生成单槽试装底座。

    导槽间隙沿用 v0.5 的单边 0.5 mm，用来观察打印后是否咬死。
    插头窗和在位开关窗与整机相同。滑座螺丝的螺母从底面装入。

    Returns:
        Part: 单个底座实体，单位 mm。

    Examples:
        >>> trial_base().is_valid
        True
    """
    center = slot_cx(0)
    left, right = center - 30, center + 24
    base = M.B(left, right, -3, 122, -4, 0)
    base += M.B(left, right, -3, 0, 0, FRONT_H)
    base += M.B(center - SLOT_X / 2 - SIDE_T, center + SLOT_X / 2 + SIDE_T, SLOT_Y, SLOT_Y + 4, 0, 36)
    for sign in (-1, 1):
        inner = center + sign * SLOT_X / 2
        x0, x1 = sorted((inner, inner + sign * SIDE_T))
        base += M.B(x0, x1, 0, SLOT_Y, 0, SIDE_H)
    base -= M.B(
        center - OM_T / 2 - PLUG_FLOAT,
        center + OM_T / 2 + PLUG_FLOAT,
        PLUG_Y - OM_W / 2 - PLUG_FLOAT,
        PLUG_Y + OM_W / 2 + PLUG_FLOAT,
        -5,
        1,
    )
    base -= M.B(center - 2.5, center + 2.5, SW_Y - 11, SW_Y + 11, -5, 1)
    axis_x = _axis_x()
    for center_y in SCREW_Y:
        base -= Pos(axis_x, center_y, -4.2) * extrude(RegularPolygon(3.5, 6), amount=2.6)
        base -= M.cyl_z(axis_x, center_y, -4.2, 1.7, 6)
    return base


def button_ruler():
    """生成从设备后端量电源键的刻度尺。

    尺的 X=0 一端贴住设备后端。23 mm 是侧面照片的键心，10 mm 是旧假设。

    Returns:
        Part: 一块薄尺，单位 mm。

    Examples:
        >>> button_ruler().bounding_box().max.X > 100
        True
    """
    ruler = M.B(0, 110, 0, 14, 0, 2.4)
    for mark in (8, 10, 15, 23, 30):
        depth = 1.6 if mark in (10, 23) else 0.8
        ruler -= M.B(mark - 0.35, mark + 0.35, 0, 9, 2.4 - depth, 3)
    return ruler


def cable_gauge():
    """生成线材肩部通止规。

    左侧窗口等于当前模型假定的肩部再加 0.2 mm。线材若过不去，
    现有 USB 压盖就不能用。右侧窗口更大，用来判断要放宽多少。

    Returns:
        Part: 一块通止规，单位 mm。

    Examples:
        >>> cable_gauge().is_valid
        True
    """
    gauge = M.B(0, 48, 0, 30, 0, 4)
    gauge -= M.B(5, 5 + OM_T + 0.2, 8, 8 + OM_W + 0.2, -1, 5)
    gauge -= M.B(26, 36, 6, 24, -1, 5)
    return gauge


def plug_shim(thickness):
    """生成放在台肩上的插头高度垫片。

    Args:
        thickness (float): 垫片厚度，单位 mm。

    Returns:
        Part: 一块垫片。

    Examples:
        >>> round(plug_shim(0.6).bounding_box().max.Z, 1)
        0.6
    """
    return M.B(0, 8, 0, 18, 0, thickness)
