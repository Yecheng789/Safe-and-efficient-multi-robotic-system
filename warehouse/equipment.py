"""Conveyor and SCARA pincer geometry, in metres."""
import math
from warehouse.planner import PORT, xy

BASE_Z = 0.02
SHOULDER = (0.0, 0.16)
ARM_Z = 1.64
L1, L2 = 0.64, 0.67
BOX_H = 0.25
BOX_SIZE = (0.34, 0.29, BOX_H)
BELT_TOP = 0.49
BELT_END = xy(PORT)[0] - 0.63
PITCH_BOX = 0.77
INITIAL_ADVANCE = 0.95
DECK = (0.0, -0.22, 0.46)
HOME = (0.16, 0.39, 1.28)
CLEAR = 1.59
GRIP_HEIGHT = 0.39
JAW_PIVOT = 0.115
PAD_OFFSET = 0.069
PAD_HALF = 0.014
PAD_DROP = 0.224
JAW_OPEN = 0.53
OPEN_GAP_MIN = 0.50


def belt_pose(index, advance):
    return (BELT_END - INITIAL_ADVANCE - index * PITCH_BOX + advance, 0.0, BELT_TOP)


def deck_pose(base):
    return base[0] + DECK[0], base[1] + DECK[1], DECK[2]


def tool_angles(base, point):
    dx = point[0] - base[0] - SHOULDER[0]
    dy = point[1] - base[1] - SHOULDER[1]
    cos_elbow = (dx*dx + dy*dy - L1*L1 - L2*L2) / (2*L1*L2)
    if abs(cos_elbow) > 1.00001:
        raise ValueError(f'Tool point outside SCARA workspace: {point} from {base}')
    elbow = math.acos(max(-1, min(1, cos_elbow)))
    shoulder = math.atan2(dy, dx) - math.atan2(L2*math.sin(elbow), L1+L2*math.cos(elbow))
    slide = ARM_Z - point[2]
    if not 0 <= slide <= 0.85:
        raise ValueError('Tool height outside vertical slide limits')
    return (shoulder, elbow, slide)


def home_angles():
    return tool_angles((0,0), HOME)
