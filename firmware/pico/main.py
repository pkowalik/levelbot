# LevelBot motor board. Copy this file to a Raspberry Pi Pico running
# MicroPython and name it main.py.
#
# Commands, one per line over USB:
#   V                       version
#   E 0|1                   motors off or on
#   P <microseconds>        pen servo pulse width
#   M <left> <right> <steps/s> <steps/s^2>   move both wheels together
#   S                       stop now (also works during a move)
#
# Replies: OK, ERR <why>, or STOP when the stop button is pressed.

import select
import sys
import time
from machine import PWM, Pin

L_STEP, L_DIR = Pin(2, Pin.OUT, value=0), Pin(3, Pin.OUT, value=0)
R_STEP, R_DIR = Pin(4, Pin.OUT, value=0), Pin(5, Pin.OUT, value=0)
ENABLE = Pin(6, Pin.OUT, value=1)          # low turns both drivers on
STOP = Pin(14, Pin.IN, Pin.PULL_DOWN)      # sees motor power through a divider
LED = Pin(25, Pin.OUT, value=0)

servo = PWM(Pin(15))
servo.freq(50)

poll = select.poll()
poll.register(sys.stdin, select.POLLIN)


def pressed():
    # The button cuts power to the motor drivers. No motor power, or a broken
    # wire, reads as pressed.
    return STOP.value() == 0


def motors(on):
    ENABLE.value(0 if on else 1)
    LED.value(1 if on else 0)


def pen(us):
    servo.duty_u16(int(us * 65535 // 20000))


def isqrt(n):
    x = int(n ** 0.5)
    return x if x > 0 else 1


@micropython.native
def move(left, right, vmax, accel):
    """Step both motors in proportion, speeding up and slowing down evenly.
    Returns True if it finished."""
    L_DIR.value(1 if left >= 0 else 0)
    R_DIR.value(1 if right >= 0 else 0)
    nl, nr = abs(left), abs(right)
    n = nl if nl > nr else nr
    ramp = vmax * vmax // (2 * accel)
    if ramp > n // 2:
        ramp = n // 2
    el = er = n // 2
    due = time.ticks_us()
    wait = 0
    for i in range(n):
        if i & 7 == 0:
            if STOP.value() == 0:
                motors(False)
                return False
            if i & 63 == 0 and poll.poll(0):
                if sys.stdin.read(1) in "Ss":
                    return False
            k = i if i < n - 1 - i else n - 1 - i
            if k < ramp or i == 0:
                v = isqrt(2 * accel * (k + 4))
                if v > vmax:
                    v = vmax
            else:
                v = vmax
            wait = 1000000 // v
        due = time.ticks_add(due, wait)
        el -= nl
        if el < 0:
            el += n
            L_STEP.value(1)
        er -= nr
        if er < 0:
            er += n
            R_STEP.value(1)
        time.sleep_us(2)
        L_STEP.value(0)
        R_STEP.value(0)
        while time.ticks_diff(due, time.ticks_us()) > 0:
            pass
    return True


def handle(line):
    part = line.split()
    if not part:
        return None
    cmd = part[0].upper()
    if cmd == "V":
        return "LEVELBOT 1"
    if cmd == "S":
        motors(False)
        return "OK"
    if cmd == "E":
        if part[1] == "1" and pressed():
            return "STOP"
        motors(part[1] == "1")
        time.sleep_ms(50)
        return "OK"
    if cmd == "P":
        us = int(part[1])
        if not 600 <= us <= 2400:
            return "ERR pulse out of range"
        pen(us)
        return "OK"
    if cmd == "M":
        l, r, v, a = (int(p) for p in part[1:5])
        if pressed():
            motors(False)
            return "STOP"
        if ENABLE.value():
            return "ERR motors are off"
        if not (0 < v <= 6000 and a > 0):
            return "ERR speed out of range"
        return "OK" if move(l, r, v, a) else "STOP"
    return "ERR unknown command"


pen(1100)
while True:
    # Turn the motors off if the button is pressed while waiting.
    if poll.poll(100):
        text = sys.stdin.readline().strip()
        try:
            reply = handle(text)
        except (ValueError, IndexError):
            reply = "ERR bad command"
        if reply:
            print(reply)
    elif pressed():
        motors(False)
