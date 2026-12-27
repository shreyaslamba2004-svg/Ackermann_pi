#!/usr/bin/env python3
"""Simple spoken drive commands, recognised on the robot (no internet).

Say
    "robot, drive one meter forward"      also: go / move, back / backward,
    "robot, go back half a meter"         either order, half to two metres
    "stop"                                any time, no "robot" needed

The steps
    microphone (arecord, 16 kHz)  or  typed lines (text:=true)
      -> Ears: Vosk turns sound into text, limited to our own words
      -> understand(): text to ('drive', metres) or ('stop',), or nothing
      -> VoiceDrive: sends speed until /odom says the distance is covered
           --/cmd_vel_manual--> drive_controller (e-stop, watchdog, collision
                                guard, heading hold) --> motors

When it drives and when it does not
    - The words after "robot" must match a whole command. Unknown words,
      unclear words (below min_confidence) or a distance outside 0.5 to 2 m
      (max_distance) mean no movement.
    - "stop" acts on Vosk's partial result, i.e. before the sentence ends. It
      ends the drive and cancels any Nav2 goal. A sentence with "stop" in it
      can never start a drive.
    - A drive also ends if the e-stop is pressed, the collision guard blocks,
      anyone else sends a manual command (GUI, keyboard), odometry stops or
      jumps, it takes too long, or the microphone is lost. It is not resumed.
    - "stop" by voice is a convenience: motor noise can hide it. The real stop
      is the GUI's E-STOP (Esc).
    - Starting a drive cancels any Nav2 goal, so the two never take turns.

Inputs   the microphone or this terminal, /odom, /drive/status,
         /cmd_vel_manual (to notice someone else driving)
Outputs  /cmd_vel_manual (Twist), /voice/heard (String: what was recognised
         and what was done about it), cancels navigate_to_pose goals
Sound is used as it arrives and never saved.

Run, inside the container:
    ros2 run ackermann_pi voice_command.py --ros-args -p text:=true    (typing)
    ros2 run ackermann_pi voice_command.py                             (speaking)
The default microphone is the robot's voice module, a USB sound card that
"arecord -l" lists as "card 2: Device". For another one add, for example,
    --ros-args -p device:=plughw:3,0        (card 3, device 0)
Needs: pip3 install --user vosk, and the model vosk-model-small-en-us-0.15
(alphacephei.com/vosk/models) unpacked in ~/vosk.
"""
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

SAMPLE_RATE = 16000        # Hz, what the Vosk model was trained on
MODEL = '~/vosk/vosk-model-small-en-us-0.15'

# ---- understanding: plain text in, command out -------------------------------
# The distances past two metres are listed so that they are heard for what they
# are and refused, instead of being mistaken for a shorter one.
NUMBERS = {'half a': 0.5, 'a half': 0.5, 'half': 0.5, 'one and a half': 1.5,
           'two and a half': 2.5, 'a': 1.0, 'one': 1.0, 'two': 2.0, 'three': 3.0,
           'four': 4.0, 'five': 5.0, 'six': 6.0, 'seven': 7.0, 'eight': 8.0,
           'nine': 9.0, 'ten': 10.0}
VERBS = ['drive', 'go', 'move']
DIRECTIONS = {'forward': 1, 'forwards': 1, 'back': -1, 'backward': -1, 'backwards': -1}

_words = '|'.join(sorted(NUMBERS, key=len, reverse=True))      # longest first
_dist = rf'(?P<n>{_words}|\d+(?:\.\d+)?) ?(?:meters?|metres?|m)'
_dir = '(?P<d>' + '|'.join(sorted(DIRECTIONS, key=len, reverse=True)) + ')'
_verb = '(?:' + '|'.join(VERBS) + ')'
PATTERNS = [re.compile(f'{_verb} {_dist} {_dir}'), re.compile(f'{_verb} {_dir} {_dist}')]


def understand(text):
    """('stop',), ('drive', signed metres) or None if it is not a command."""
    text = re.sub(r'[^a-z0-9.\[\] ]', ' ', text.lower())
    text = ' '.join(w.strip('.') if not w[:1].isdigit() else w.rstrip('.') for w in text.split())
    if 'stop' in text.split():
        return ('stop',)
    before, robot, order = text.rpartition('robot ')
    if not robot or (before and not before.endswith(' ')):
        return None
    for pattern in PATTERNS:
        m = pattern.fullmatch(order)          # the WHOLE rest must be the command
        if m:
            n = NUMBERS[m['n']] if m['n'] in NUMBERS else float(m['n'])
            return ('drive', DIRECTIONS[m['d']] * n)
    return None


def phrases():
    """Everything Vosk should listen for. '[unk]' stands for any other word."""
    out = ['stop', 'robot stop', 'robot', '[unk]']
    for verb in VERBS:
        for number, metres in NUMBERS.items():
            unit = 'meter' if metres <= 1.0 else 'meters'
            for d in DIRECTIONS:
                out.append(f'robot {verb} {number} {unit} {d}')
                out.append(f'robot {verb} {d} {number} {unit}')
    return out


class Ears:
    """Vosk: feed it sound, get back 'stop' at once and whole sentences."""

    def __init__(self, model_dir):
        import vosk                            # only needed for sound
        vosk.SetLogLevel(-1)
        self.rec = vosk.KaldiRecognizer(vosk.Model(os.path.expanduser(model_dir)),
                                        SAMPLE_RATE, json.dumps(phrases()))
        self.rec.SetWords(True)                # gives a confidence for each word
        self.stop_said = False                 # already reported in this sentence

    def feed(self, sound):
        """Returns None, or (text, confidence of the least certain word)."""
        if self.rec.AcceptWaveform(sound):     # True: the speaker has paused
            return self.sentence(json.loads(self.rec.Result()))
        if not self.stop_said and 'stop' in json.loads(self.rec.PartialResult())['partial'].split():
            self.stop_said = True
            return 'stop', 1.0                 # a needless stop costs little: no check
        return None

    def sentence(self, result):
        already, self.stop_said = self.stop_said, False
        text = result.get('text', '')
        if not text or (already and 'stop' in text.split()):
            return None
        # only the words from the last "robot" on matter: talk before it may be unclear
        words = result.get('result', [])
        starts = [i for i, w in enumerate(words) if w['word'] == 'robot']
        words = words[starts[-1]:] if starts else words
        return text, min((w['conf'] for w in words), default=0.0)


# ---- driving -------------------------------------------------------------------
class VoiceDrive(Node):
    def __init__(self):
        super().__init__('voice_command')
        p = self.declare_parameter
        self.text = p('text', False).value                      # type instead of speak
        self.device = p('device', 'plughw:CARD=Device,DEV=0').value    # arecord device
        self.model = p('model', MODEL).value
        self.min_confidence = p('min_confidence', 0.7).value    # 0..1, every word
        self.speed = p('speed', 0.15).value                     # m/s
        self.min_distance = p('min_distance', 0.5).value        # m
        self.max_distance = p('max_distance', 2.0).value        # m
        self.lock = threading.Lock()          # words arrive in a different thread
        self.goal = None                      # signed metres while driving, else None
        self.zeros = 0                        # stop commands still to send
        self.sent = []                        # our last few commands
        self.pose = None                      # (x, y, yaw)
        self.pose_time = 0.0
        self.status = {}
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel_manual', 1)
        self.heard_pub = self.create_publisher(String, 'voice/heard', 10)
        self.create_subscription(Odometry, 'odom', self.on_odom, 10)
        self.create_subscription(String, 'drive/status', self.on_status, 10)
        self.create_subscription(Twist, 'cmd_vel_manual', self.on_manual, 10)
        self.nav_cancel = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self.create_timer(0.05, self.tick)

    def say(self, text):
        self.get_logger().info(text)
        self.heard_pub.publish(String(data=text))

    # ---- what was heard ----
    def on_words(self, text, confidence=1.0):
        command = understand(text)
        if command is None:
            if 'robot' in text.split():
                self.say(f'heard "{text}": not a command I know')
            return
        with self.lock:
            if command[0] == 'stop':
                self.say(f'heard "{text}": stopping')
                self.cancel_nav()
                self.end('stopped by voice')
                return
            metres = command[1]
            problem = self.why_not(metres, confidence)
            if problem:
                self.say(f'heard "{text}": not driving, {problem}')
                return
            self.say(f'heard "{text}": driving {metres:+.2f} m')
            self.cancel_nav()
            self.start_pose = self.pose
            self.sent = []
            self.deadline = time.monotonic() + 2.0 * abs(metres) / self.speed + 4.0
            self.goal = metres

    def why_not(self, metres, confidence):
        """The reason a drive may not start, or ''."""
        if confidence < self.min_confidence:
            return f'not sure I heard right ({confidence:.2f})'
        if not self.min_distance <= abs(metres) <= self.max_distance:
            return f'only {self.min_distance:g} to {self.max_distance:g} m allowed'
        if self.goal is not None:
            return 'already driving'
        if self.pose is None or time.monotonic() - self.pose_time > 0.5:
            return 'no odometry'
        if not self.status:
            return 'drive_controller is not running'
        if self.status.get('estop'):
            return 'the e-stop is on'
        return ''

    def cancel_nav(self):
        """Cancel every Nav2 goal (an empty request means all); no-op without Nav2."""
        if self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())

    # ---- what the robot reports ----
    def on_odom(self, msg):
        q, pos = msg.pose.pose.orientation, msg.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            if self.goal is not None and math.dist((pos.x, pos.y), self.pose[:2]) > 0.3:
                self.end('odometry jumped')
            self.pose, self.pose_time = (pos.x, pos.y, yaw), time.monotonic()

    def on_status(self, msg):
        with self.lock:
            self.status = json.loads(msg.data)
            if self.goal is None:
                return
            state = self.status['state']
            if self.status['estop']:
                self.end('e-stop')
            elif state.startswith('blocked') or state == 'no lidar':
                self.end(state)

    def on_manual(self, msg):
        """Our own commands come back here too; anything else is a person."""
        with self.lock:
            if self.goal is not None and (msg.linear.x, msg.angular.z) not in self.sent:
                self.end('someone else is driving', send_stop=False)

    # ---- the drive itself, 20 times a second ----
    def travelled(self):
        """Metres covered along the heading the drive started with."""
        x0, y0, yaw0 = self.start_pose
        return (self.pose[0] - x0) * math.cos(yaw0) + (self.pose[1] - y0) * math.sin(yaw0)

    def tick(self):
        with self.lock:
            now = time.monotonic()
            if self.goal is not None:
                left = abs(self.goal) - math.copysign(1, self.goal) * self.travelled()
                if left < 0.01:
                    self.end('done')
                elif now - self.pose_time > 0.5:
                    self.end('odometry stopped')
                elif now > self.deadline:
                    self.end('took too long')
                else:                          # ease off over the last 15 cm or so
                    v = max(0.06, min(self.speed, left))
                    self.send(math.copysign(v, self.goal))
                    return
            if self.zeros > 0:
                self.zeros -= 1
                self.send(0.0)

    def send(self, v):
        cmd = Twist()
        cmd.linear.x = float(v)               # angular.z 0: heading hold keeps it straight
        self.sent = self.sent[-19:] + [(cmd.linear.x, 0.0)]
        self.cmd_pub.publish(cmd)

    def end(self, why, send_stop=True):
        """Finish a drive (or make sure nothing moves). The caller holds the lock."""
        if self.goal is not None:
            self.say(f'{why}: went {self.travelled():+.2f} m of {self.goal:+.2f} m')
        self.goal = None
        self.zeros = 5 if send_stop else 0


# ---- where the words come from (runs beside ROS, in its own thread) --------------
def listen_typed(node):
    print('Type a command and press Enter, e.g.  robot drive one meter forward\n'
          'stop (or just Enter) stops; Ctrl+C quits.', flush=True)
    for line in sys.stdin:
        node.on_words(line.strip() or 'stop')
    return 'the terminal closed'


def listen_microphone(node):
    ears = Ears(node.model)
    mic = subprocess.Popen(['arecord', '-q', '-D', node.device, '-f', 'S16_LE', '-c', '1',
                            '-r', str(SAMPLE_RATE), '-t', 'raw'], stdout=subprocess.PIPE)
    node.mic = mic
    node.say(f'listening on {node.device}')
    while True:
        sound = mic.stdout.read(SAMPLE_RATE // 5)       # 0.1 s: 2 bytes a sample
        if not sound:
            return f'no sound from {node.device} (try arecord -l)'
        heard = ears.feed(sound)
        if heard:
            node.on_words(*heard)


def main():
    rclpy.init()
    node = VoiceDrive()
    node.mic = None
    ended = []

    def ears_thread():
        try:
            ended.append((listen_typed if node.text else listen_microphone)(node))
        except Exception as e:
            ended.append(f'{type(e).__name__}: {e}')

    threading.Thread(target=ears_thread, daemon=True).start()
    try:
        while rclpy.ok() and not ended:
            rclpy.spin_once(node, timeout_sec=0.1)
        if ended and node.mic is not None or ended and not node.text:
            node.get_logger().error(f'voice stopped: {ended[0]}')
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Never leave it driving. After Ctrl+C ROS may already be down; then
        # drive_controller's watchdog stops the robot within 0.5 s.
        if rclpy.ok() and node.goal is not None:
            for _ in range(5):
                node.cmd_pub.publish(Twist())
                time.sleep(0.05)
        if node.mic is not None:
            node.mic.terminate()
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(1 if ended and not node.text else 0)


if __name__ == '__main__':
    main()
