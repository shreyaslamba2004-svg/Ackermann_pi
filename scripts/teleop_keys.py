#!/usr/bin/env python3
"""Drive the robot from the keyboard, through drive_controller.

    HOLD a key to drive; let go to stop.
    w  forward          x  backward
    a  forward left     z  backward, wheels left
    d  forward right    c  backward, wheels right
    space or s  stop    + / -  faster / slower
    e  EMERGENCY STOP (latched)      r  release the e-stop
    q  quit (stops the robot)

Where it sits
    teleop_keys --/cmd_vel_manual--> drive_controller --> /controller/cmd_vel
                --/estop----------->
    It never talks to the motors itself, so drive_controller's watchdog,
    collision guard and PID apply to keyboard driving too.

How it behaves: hold to drive (a dead-man key)
    Hold a key to move; let go and the robot stops within HOLD_TIMEOUT. The
    terminal cannot report a key being released, so "held" means the
    keyboard's auto-repeat keeps sending the key; when the repeats stop for
    HOLD_TIMEOUT, so does the robot. The command is re-sent 10 times a second.
    Why: on 2026-12-15 closing the VNC terminal window did NOT end this
    program. A process started with `docker exec -it` keeps running in the
    container after its window closes, so the old version (a key latched the
    movement) kept sending "forward" and the watchdog never fired. With hold
    to drive, a program that loses its keyboard stops the robot anyway. It
    also quits if its input closes (end of file) or it gets a hang-up signal. Steering is a fixed 30 degree wheel angle, turned into a
    turn rate with the bicycle model: w = v * tan(30 deg) / wheelbase.

Inputs   the keyboard (this terminal must have focus)
Outputs  /cmd_vel_manual (geometry_msgs/Twist), /estop (std_msgs/Bool)

Run (inside the container, with drive_controller running):
    ros2 run ackermann_pi teleop_keys.py
"""
import math
import select
import signal
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

WHEELBASE = 0.145                 # m, front to rear axle
STEER = math.radians(30.0)        # wheel angle for a/d/z/c
RATE = 10.0                       # commands per second
HOLD_TIMEOUT = 0.8                # s without a repeat of the key -> stop. Must be
                                  # longer than the auto-repeat delay (often 0.5-0.66 s)
SPEEDS = [0.05, 0.08, 0.10, 0.15, 0.20, 0.25, 0.30]   # m/s, chosen with + and -

# key: (direction +1 forward / -1 back, steering -1 right / 0 / +1 left)
KEYS = {'w': (1, 0), 'a': (1, 1), 'd': (1, -1),
        'x': (-1, 0), 'z': (-1, 1), 'c': (-1, -1)}


def read_key(timeout):
    """Return one key pressed within `timeout` seconds, '' if none.

    Raises EOFError when the input has closed (select says "readable" but
    there is nothing to read), so the program can stop instead of carrying on
    blind.
    """
    if select.select([sys.stdin], [], [], timeout)[0]:
        key = sys.stdin.read(1)
        if key == '':
            raise EOFError
        return key
    return ''


def on_hangup(signum, frame):
    """The terminal went away (SIGHUP): leave through the normal stop path."""
    raise KeyboardInterrupt


def make_twist(direction, steer, speed):
    """Twist for a direction and steering side at `speed` m/s.

    The yaw rate for a wheel angle delta is w = v tan(delta) / L. With v
    negative (reversing) w changes sign, which is right: wheels turned left
    while reversing swing the nose to the right.
    """
    t = Twist()
    t.linear.x = direction * speed
    t.angular.z = t.linear.x * math.tan(steer * STEER) / WHEELBASE
    return t


def main():
    rclpy.init()
    node = rclpy.create_node('teleop_keys')
    cmd_pub = node.create_publisher(Twist, 'cmd_vel_manual', 1)
    estop_pub = node.create_publisher(Bool, 'estop', 1)

    old = termios.tcgetattr(sys.stdin)
    tty.setcbreak(sys.stdin.fileno())        # each key arrives at once, no Enter
    print(__doc__.split('Where it sits')[0])
    moving = None                            # None or a value from KEYS
    last_key_time = 0.0                      # when the moving key last arrived
    zeros_sent = 0                           # stop commands sent since stopping
    speed_i = 2                              # start at 0.10 m/s
    signal.signal(signal.SIGHUP, on_hangup)

    def show(text):
        print(f'\r{text:<60}', end='', flush=True)

    try:
        while rclpy.ok():
            key = read_key(1.0 / RATE).lower()
            if key in ('q', '\x03'):
                break
            if key == 'e':
                moving = None
                estop_pub.publish(Bool(data=True))
                show('E-STOP ON (r to release)')
            elif key == 'r':
                estop_pub.publish(Bool(data=False))
                show('e-stop released')
            elif key in ('+', '='):
                speed_i = min(speed_i + 1, len(SPEEDS) - 1)
                show(f'speed {SPEEDS[speed_i]:.2f} m/s')
            elif key in ('-', '_'):
                speed_i = max(speed_i - 1, 0)
                show(f'speed {SPEEDS[speed_i]:.2f} m/s')
            elif key in KEYS:
                last_key_time = time.monotonic()
                if moving != KEYS[key]:          # a new movement, not an auto-repeat
                    moving = KEYS[key]
                    show(f'{key}: {"forward" if moving[0] > 0 else "backward"}'
                         f'{" left" if moving[1] > 0 else " right" if moving[1] < 0 else ""}'
                         f' at {SPEEDS[speed_i]:.2f} m/s')
            elif key:
                moving = None
                show('stopped')

            if moving is not None and time.monotonic() - last_key_time > HOLD_TIMEOUT:
                moving = None                    # key let go (or keyboard lost)
                show('released: stopped')
            if moving is None:
                # Send "stop" a few times after stopping (stop now, not after
                # the watchdog), then go quiet. A teleop left running in a
                # closed window then sends nothing, so it cannot fight a new
                # teleop's commands (seen 2026-12-15: the two alternated).
                if zeros_sent < 5:
                    cmd_pub.publish(Twist())
                    zeros_sent += 1
            else:
                zeros_sent = 0
                cmd_pub.publish(make_twist(moving[0], moving[1], SPEEDS[speed_i]))
            rclpy.spin_once(node, timeout_sec=0)
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
        for _ in range(5):
            cmd_pub.publish(Twist())
            time.sleep(0.05)
        print('\nStopped')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
