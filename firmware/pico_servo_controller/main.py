"""ROS 2 Robotic Arm — Raspberry Pi Pico MicroPython Servo Controller.

Transport: USB CDC Serial (115200 baud)
Protocol:  S,<j1_deg>,<j2_deg>,<j3_deg>,<j4_deg>\n

Wiring (Raspberry Pi Pico):
    GP2 -> Servo 1 signal wire (joint1: Base rotation)        [Required]
    GP3 -> Servo 2 signal wire (joint2: Shoulder / L2 pitch)  [Required]
    GP4 -> Servo 3 signal wire (joint3: Elbow / L3 pitch)     [Optional]
    GP5 -> Servo 4 signal wire (joint4: Wrist / Gripper)      [Optional]
    GND -> Shared ground with external 5V servo power supply
"""

import sys
from machine import PWM, Pin

SERVO_PINS = (2, 3, 4, 5)
MIN_NS = 500_000    # 0.5 ms -> 0 deg
MAX_NS = 2_500_000  # 2.5 ms -> 180 deg

servos = []
for pin_num in SERVO_PINS:
    pwm = PWM(Pin(pin_num))
    pwm.freq(50)
    servos.append(pwm)

current_angles = [90, 90, 90, 90]


def clamp_angle(val: int) -> int:
    return max(0, min(180, val))


def write_servo(index: int, angle_deg: int) -> None:
    duty_ns = MIN_NS + int((angle_deg / 180.0) * (MAX_NS - MIN_NS))
    servos[index].duty_ns(duty_ns)


for idx, ang in enumerate(current_angles):
    write_servo(idx, ang)

print("READY,90,90,90,90")

while True:
    line = sys.stdin.readline()
    if not line:
        continue
    stripped = line.strip()
    parts = stripped.split(",")
    if len(parts) < 3 or parts[0] != "S":
        continue

    try:
        parsed = [clamp_angle(int(tok)) for tok in parts[1 : 1 + len(servos)]]
    except ValueError:
        continue

    for idx, ang in enumerate(parsed):
        current_angles[idx] = ang
        write_servo(idx, ang)

    print("OK," + ",".join(str(a) for a in current_angles))
