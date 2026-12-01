import time
from arm import RobotArm

# pinch targets in µs (index, thumb, thumb add) - starting values from the old pinch proportions; tune these
PINCH = {5: 1530, 1: 1970, 0: 1730}
GAP = 0.7                 # pre-pinch: 0 = release pose, 1 = full pinch
ELBOW_APPROACH = 3150     # elbow counts with the hand over the fabric (find by jogging)
TILT_START = 1950         # tilt with the needle tip just above the fabric
TILT_END = 1700           # deepest tilt allowed; sewing direction lowers the counts
STEP = 10                 # counts per pierce step

arm = RobotArm('linux').connect()
ph = arm.bus.packetHandler
fb = arm.fingers
ph.write1ByteTxRx(2, 40, 1)                       # wrist tilt torque on
K, REF = arm.calib.tenodesis_k, arm.calib.wrist_tilt_ref


def wrist_now():
    pos, _, _ = ph.ReadPos(2)
    return pos


def pinch(channels, frac=1.0):
    """Move to the pinch (frac=1) or part-way from release (frac<1), with tenodesis compensation from arm.py."""
    w = wrist_now()
    for ch in channels:
        rel = fb.servos[ch].release
        target = rel + frac * (PINCH[ch] - rel) + K * (w - REF)
        fb.move_finger(ch, target)


# 1. pre-pinch with a gap for the needle
pinch([5, 1, 0], GAP)
time.sleep(1)
input("Place the needle in the gap between the index and thumb pads, then press Enter")

# 2. close: index first, then the thumb onto it
pinch([5])
time.sleep(0.3)
pinch([1, 0])
time.sleep(1)

# 3. approach
arm.st(3).write(ELBOW_APPROACH, 150, 30)
arm.st(2).write(TILT_START, 150, 30)
time.sleep(2)
pinch([5, 1, 0])

# 4. pierce: tilt in small steps, re-compensating the pinch each step
tilt = TILT_START
while tilt > TILT_END:
    tilt -= STEP
    arm.st(2).write(tilt, 100, 20)
    time.sleep(0.15)
    pinch([5, 1, 0])
    load, _, _ = ph.read2ByteTxRx(2, 60)
    print(tilt, "wrist", wrist_now(), "load", load & 0x3FF)