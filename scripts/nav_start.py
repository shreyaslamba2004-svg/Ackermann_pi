#!/usr/bin/env python3
"""Starts Nav2's lifecycle manager and starts it again if it gets stuck.

Nav2's servers start switched off ("unconfigured"). Nav2's lifecycle_manager
switches them on one at a time, asking each and waiting for its reply before
the next. If a reply is lost it waits for ever: on 2026-12-24, about a minute
after boot, controller_server had done its part but its reply timed out, and
the other three servers were never started. No goal would run.

So this node, started by nav.launch.py in the manager's place:
    1. waits until every server answers,
    2. puts any server that is already part-way on back to "unconfigured"
       (the manager can only start from there),
    3. runs the normal lifecycle_manager and watches the servers' states,
    4. if they are not all active within start_timeout, stops the manager and
       goes back to 1, up to max_attempts times.
Once Nav2 is up the manager keeps running as usual (it watches the servers),
and stops together with this node. Nothing here moves the robot.

Parameters: node_names (servers, in start order), start_timeout (s),
max_attempts, bond_timeout (s, passed to the manager).
"""
import ctypes
import os
import signal
import subprocess
import sys
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState, GetState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

SERVERS = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']
# how to step back from each state towards "unconfigured"
STEP_BACK = {State.PRIMARY_STATE_ACTIVE: Transition.TRANSITION_DEACTIVATE,
             State.PRIMARY_STATE_INACTIVE: Transition.TRANSITION_CLEANUP}


def die_with_parent():
    """In the manager's process: get SIGTERM if this node dies, so no manager is left behind."""
    ctypes.CDLL('libc.so.6').prctl(1, signal.SIGTERM)      # 1 = PR_SET_PDEATHSIG


class NavStart(Node):
    def __init__(self):
        super().__init__('nav_start')
        self.names = self.declare_parameter('node_names', SERVERS).value
        self.start_timeout = self.declare_parameter('start_timeout', 45.0).value
        self.max_attempts = self.declare_parameter('max_attempts', 3).value
        self.bond_timeout = self.declare_parameter('bond_timeout', 10.0).value
        self.state_clients = {n: self.create_client(GetState, f'/{n}/get_state') for n in self.names}
        self.change_clients = {n: self.create_client(ChangeState, f'/{n}/change_state') for n in self.names}
        self.manager = None

    def call(self, client, request, timeout):
        """One service call; None if no reply came in time (it may still have been done)."""
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            client.remove_pending_request(future)
            return None
        return future.result()

    def state(self, name):
        """The server's state id, or None if it did not answer."""
        r = self.call(self.state_clients[name], GetState.Request(), 2.0)
        return None if r is None else r.current_state.id

    def reset(self, name, timeout=20.0):
        """Bring one server back to unconfigured, trusting its state and not the replies."""
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            state = self.state(name)
            if state == State.PRIMARY_STATE_UNCONFIGURED:
                return True
            if state in STEP_BACK:
                request = ChangeState.Request()
                request.transition.id = STEP_BACK[state]
                self.call(self.change_clients[name], request, 5.0)
            else:
                time.sleep(0.5)            # no answer, or busy changing state
        return False

    def start_manager(self):
        exe = os.path.join(get_package_prefix('nav2_lifecycle_manager'),
                           'lib', 'nav2_lifecycle_manager', 'lifecycle_manager')
        self.manager = subprocess.Popen(
            [exe, '--ros-args', '-r', '__node:=lifecycle_manager_navigation',
             '-p', 'autostart:=true', '-p', f'node_names:=[{", ".join(self.names)}]',
             '-p', f'bond_timeout:={float(self.bond_timeout)}'], preexec_fn=die_with_parent)

    def stop_manager(self):
        """Ask it to stop, then insist: a stuck manager does not answer the first request."""
        if self.manager is None:
            return
        for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGKILL, 3.0)):
            if self.manager.poll() is not None:
                break
            self.manager.send_signal(sig)
            try:
                self.manager.wait(wait)
            except subprocess.TimeoutExpired:
                pass
        self.manager = None

    def attempt(self):
        """One try at starting Nav2. Returns '' if it worked, otherwise what went wrong."""
        for name in self.names:
            if not self.reset(name):
                return f'{name} does not answer or will not reset'
        self.start_manager()
        end = time.monotonic() + self.start_timeout
        states = {}
        while time.monotonic() < end:
            if self.manager.poll() is not None:
                return f'lifecycle_manager stopped by itself (code {self.manager.returncode})'
            states = {n: self.state(n) for n in self.names}
            if all(s == State.PRIMARY_STATE_ACTIVE for s in states.values()):
                return ''
            time.sleep(0.5)
        late = [n for n, s in states.items() if s != State.PRIMARY_STATE_ACTIVE]
        return f'not active after {self.start_timeout:.0f} s: {", ".join(late)}'

    def run(self):
        log = self.get_logger()
        for i in range(1, self.max_attempts + 1):
            began = time.monotonic()
            problem = self.attempt()
            if not problem:
                log.info(f'Nav2 is ready (attempt {i}, {time.monotonic() - began:.0f} s)')
                while self.manager.poll() is None:         # now just keep it company
                    rclpy.spin_once(self, timeout_sec=1.0)
                log.error(f'lifecycle_manager stopped (code {self.manager.returncode})')
                return 1
            log.warn(f'Nav2 start-up attempt {i} of {self.max_attempts} failed: {problem}')
            self.stop_manager()
        log.error('Nav2 did NOT start; goals will not run. Restart nav.launch.py')
        return 1


def main():
    rclpy.init()
    node = NavStart()
    code = 0
    try:
        code = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception:
        if rclpy.ok():                     # a real fault, not Ctrl+C part-way through a call
            raise
    finally:
        node.stop_manager()
    sys.exit(code)


if __name__ == '__main__':
    main()
