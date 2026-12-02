#!/usr/bin/env python3
"""Browser control panel for the ROBOTIS MINI imitation project.

Runs on the robot's PC (Ubuntu 20.04 / WSL2, ROS Noetic, Python 3.8) and starts, watches and
stops the same programs the README runs by hand: the three launch files, the Windows camera
streamer, recordings, the robot-side receiver over SSH and the servo tools.

    cd ~/ws_mini && ./control_panel/start.sh        # then open http://localhost:8598

Standard library only. Listens on 127.0.0.1 only: anyone who can reach this port can move
the robot, so do not expose it to a network.

Stop (real robot): stop pose_imitation -> safe_crouch.py lowers the robot into a crouch ->
Ctrl+C to roslaunch (the bridge turns torque off). Emergency stop skips the crouch.
"""
import json
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn
from urllib.parse import parse_qs, urlparse

HERE = os.path.dirname(os.path.abspath(__file__))
WS = os.path.abspath(os.path.join(HERE, '..'))
STATIC = os.path.join(HERE, 'static')
SETTINGS_FILE = os.path.join(HERE, 'settings.json')
RECORDINGS = os.path.join(WS, 'recordings')
TOOLS = os.path.join(WS, 'src', 'final_project', 'tools')
ROS_SETUP = '/opt/ros/noetic/setup.bash'
WS_SETUP = os.path.join(WS, 'devel', 'setup.bash')
PORT = int(os.environ.get('MINI_PANEL_PORT', '8598'))
HOST = os.environ.get('MINI_PANEL_HOST', '127.0.0.1')

ANSI = re.compile(r'\x1b\[[0-9;]*[A-Za-z]')
IS_WSL = 'microsoft' in open('/proc/version').read().lower() if os.path.exists('/proc/version') else False

LAUNCH_FILES = {'sim': 'mujoco_imitation.launch', 'wired': 'real_imitation.launch',
                'wireless': 'remote_imitation.launch'}
TOOL_SCRIPTS = {'dxl_scan': 'dxl_scan.py', 'servo_errors': 'servo_errors.py',
                'dxl_monitor': 'dxl_monitor.py'}

DEFAULT_SETTINGS = {
    'mode': 'sim', 'camera_source': '0', 'rotate': 'auto', 'imitate_legs': True,
    'balance_filter': True, 'leg_stabilize': True, 'log_data': False,
    'robot_ip': '', 'robot_user': 'mini', 'transport': 'windows' if IS_WSL else 'direct',
    'crouch_knee_deg': 80, 'win_camera_index': 0, 'record_fps': 15,
    'ssh_target': '', 'ssh_command': 'ssh.exe' if IS_WSL else 'ssh',
    'robot_dir': '~/robot_wireless', 'receiver_args': '',
}


# ---------------------------------------------------------------- logging
class Log:
    def __init__(self, size=3000):
        self.lines, self.seq, self.lock = deque(maxlen=size), 0, threading.Lock()
        self.alerts = deque(maxlen=20)

    def add(self, source, text, level='info'):
        text = ANSI.sub('', text).rstrip()
        if not text:
            return
        low = text.lower()
        if level == 'info':
            if 'error' in low or 'fault' in low or 'failed' in low or 'refused' in low:
                level = 'error'
            elif 'warn' in low or 'stalled' in low:
                level = 'warn'
        with self.lock:
            self.seq += 1
            self.lines.append({'id': self.seq, 't': time.strftime('%H:%M:%S'),
                               'src': source, 'level': level, 'text': text})
            if 'UNPLUG THE POWER' in text:
                self.alerts.append({'id': self.seq, 'text': 'UNPLUG THE POWER NOW: ' + text})

    def since(self, last):
        with self.lock:
            return [l for l in self.lines if l['id'] > last]


LOG = Log()


# ---------------------------------------------------------------- processes
def ros_shell(cmd):
    """bash command line with ROS and the workspace sourced."""
    parts = []
    if os.path.exists(ROS_SETUP):
        parts.append('source %s' % shlex.quote(ROS_SETUP))
    if os.path.exists(WS_SETUP):
        parts.append('source %s' % shlex.quote(WS_SETUP))
    parts.append(cmd)
    return ['bash', '-c', ' && '.join(parts)]


class Proc:
    """One managed child process in its own process group, output copied to the log."""

    def __init__(self, name, argv, cwd=WS, stdin=False, on_line=None, quiet=False):
        self.name, self.argv, self.on_line, self.quiet = name, argv, on_line, quiet
        self.started = time.time()
        self.p = subprocess.Popen(argv, cwd=cwd, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT,
                                  stdin=subprocess.PIPE if stdin else subprocess.DEVNULL,
                                  start_new_session=True, bufsize=1,
                                  universal_newlines=True, errors='replace',
                                  env=dict(os.environ, PYTHONUNBUFFERED='1'))
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.p.stdout:
            if self.on_line:
                try:
                    if self.on_line(line):
                        continue
                except Exception:  # noqa: BLE001
                    pass
            if not self.quiet:
                LOG.add(self.name, line)
        code = self.p.wait()
        if not self.quiet:
            LOG.add('panel', '%s exited (code %s)' % (self.name, code),
                    'info' if code in (0, -2, 130) else 'warn')

    @property
    def running(self):
        return self.p.poll() is None

    def send_signal(self, sig):
        if self.running:
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                pass

    def stop(self, sig=signal.SIGINT, wait=10.0):
        """sig to the whole group, escalate to SIGTERM / SIGKILL if it hangs."""
        for s, w in ((sig, wait), (signal.SIGTERM, 5.0), (signal.SIGKILL, 2.0)):
            if not self.running:
                return True
            self.send_signal(s)
            try:
                self.p.wait(timeout=w)
            except subprocess.TimeoutExpired:
                LOG.add('panel', '%s did not stop after %s, escalating' % (self.name, s.name), 'warn')
        return not self.running

    def info(self):
        return {'running': self.running, 'pid': self.p.pid, 'started': self.started,
                'exit_code': self.p.poll()}


def wslpath_w(path):
    return subprocess.check_output(['wslpath', '-w', path], universal_newlines=True).strip()


def wsl_ip():
    try:
        return subprocess.check_output(['hostname', '-I'], universal_newlines=True).split()[0]
    except Exception:  # noqa: BLE001
        return ''


# ---------------------------------------------------------------- controller
class Panel:
    def __init__(self):
        self.lock = threading.RLock()
        self.procs = {}
        self.run_mode = None
        self.phase = 'idle'          # idle / starting / following / stopping / crouching
        self.rec_dir = None
        self.screen_stop_file = None
        self.telemetry = {}
        self.robot_status = None
        self.settings = dict(DEFAULT_SETTINGS)
        if os.path.exists(SETTINGS_FILE):
            try:
                self.settings.update(json.load(open(SETTINGS_FILE)))
            except ValueError:
                pass

    # ---- helpers
    def proc(self, name):
        p = self.procs.get(name)
        return p if p and p.running else None

    def new_rec_dir(self):
        self.rec_dir = os.path.join(RECORDINGS, datetime.now().strftime('%Y%m%d_%H%M%S'))
        os.makedirs(self.rec_dir, exist_ok=True)
        return self.rec_dir

    def current_rec_dir(self):
        return self.rec_dir if self.rec_dir and os.path.isdir(self.rec_dir) else self.new_rec_dir()

    def save_settings(self, data):
        with self.lock:
            for k in DEFAULT_SETTINGS:
                if k in data:
                    self.settings[k] = data[k]
            with open(SETTINGS_FILE, 'w') as f:
                json.dump(self.settings, f, indent=2)
        return self.settings

    # ---- run (roslaunch)
    def start_run(self, o):
        with self.lock:
            if self.proc('run'):
                raise ValueError('a run is already active; stop it first')
            if self.proc('tool'):
                raise ValueError('a servo tool is using the serial port; stop it first')
            mode = o.get('mode', 'sim')
            if mode not in LAUNCH_FILES:
                raise ValueError('unknown mode %r' % mode)
            self.save_settings(o)
            o = dict(self.settings, **o)
            cam = str(o.get('camera_source', '0')).strip() or '0'
            args = ['camera_source:=%s' % cam]
            rot = str(o.get('rotate', 'auto'))
            if rot in ('0', '90', '180', '270'):
                args.append('rotate:=%s' % rot)
            for k in ('imitate_legs', 'balance_filter', 'leg_stabilize'):
                if k in o:
                    args.append('%s:=%s' % (k, 'true' if o[k] else 'false'))
            if mode == 'wireless':
                ip = str(o.get('robot_ip', '')).strip()
                if not re.match(r'^[\w.\-:]+$', ip):
                    raise ValueError('enter the robot IP for wireless mode')
                args += ['robot_ip:=%s' % ip,
                         'transport:=%s' % ('direct' if o.get('transport') == 'direct' else 'windows')]
            self.rec_dir = None
            if o.get('log_data'):
                args.append('log_file:=%s' % os.path.join(self.new_rec_dir(), 'frames.npz'))
            os.makedirs(RECORDINGS, exist_ok=True)  # the wireless bridge writes its CSV here
            cmd = 'exec roslaunch final_project %s %s' % (
                LAUNCH_FILES[mode], ' '.join(shlex.quote(a) for a in args))
            LOG.add('panel', '$ ' + cmd.replace('exec ', ''), 'cmd')
            self.procs['run'] = Proc('run', ros_shell(cmd), on_line=self._run_line)
            self.run_mode, self.phase, self.robot_status = mode, 'starting', None
            threading.Thread(target=self._start_telemetry, daemon=True).start()
            threading.Thread(target=self._watch_run, daemon=True).start()
            return {'ok': True, 'command': cmd}

    def _run_line(self, line):
        low = line.lower()
        m = re.search(r'remote_bridge: robot (?!log)(.+)', ANSI.sub('', line))
        if m:
            self.robot_status = m.group(1).strip()
        if 'ready, following' in low or 'following' in low and 'remote_bridge' in low:
            self.phase = 'following'
        elif 'pose_imitation: camera' in low and self.run_mode == 'sim':
            self.phase = 'following'
        return False

    def _watch_run(self):
        p = self.procs.get('run')
        if p:
            p.p.wait()
        with self.lock:
            if self.procs.get('run') is p:
                self.phase, self.run_mode = 'idle', None
                tel = self.proc('telemetry')
                if tel:
                    tel.stop(signal.SIGTERM, 2)
                self.telemetry = {}

    def _start_telemetry(self):
        time.sleep(4.0)  # roslaunch brings up the master first
        if not self.proc('run') or self.proc('telemetry'):
            return

        def on_line(line):
            try:
                self.telemetry = json.loads(line)
                return True
            except ValueError:
                return True  # rospy noise; keep it out of the log
        self.procs['telemetry'] = Proc('telemetry', ros_shell(
            'exec python3 -u %s' % shlex.quote(os.path.join(HERE, 'telemetry.py'))),
            on_line=on_line, quiet=True)

    def stop_run(self, crouch=True):
        with self.lock:
            run = self.proc('run')
            if not run:
                return {'ok': True, 'message': 'nothing running'}
            if self.phase in ('stopping', 'crouching'):
                return {'ok': True, 'message': 'already stopping'}
            real = self.run_mode in ('wired', 'wireless')
            self.phase = 'crouching' if crouch and real else 'stopping'
        threading.Thread(target=self._stop_sequence, args=(run, crouch and real), daemon=True).start()
        return {'ok': True}

    def _stop_sequence(self, run, crouch):
        if crouch:
            LOG.add('panel', 'Stop: pausing imitation and lowering the robot into a crouch', 'warn')
            try:
                subprocess.call(ros_shell('rosnode kill /pose_imitation'), cwd=WS,
                                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
            except subprocess.TimeoutExpired:
                LOG.add('panel', 'rosnode kill timed out', 'warn')
            knee = float(self.settings.get('crouch_knee_deg', 80)) / 57.29578
            knee = min(max(knee, 0.8), 2.0)
            c = Proc('crouch', ros_shell('exec python3 -u %s --knee %.3f' % (
                shlex.quote(os.path.join(HERE, 'safe_crouch.py')), knee)))
            self.procs['crouch'] = c
            try:
                c.p.wait(timeout=20)
            except subprocess.TimeoutExpired:
                c.stop()
            if c.p.returncode != 0:
                LOG.add('panel', 'crouch not confirmed; turning torque off anyway: hold the robot', 'warn')
        self.phase = 'stopping'
        LOG.add('panel', 'Stop: sending Ctrl+C to roslaunch (torque off)', 'warn')
        run.stop(signal.SIGINT, wait=15)

    def emergency_stop(self):
        run = self.proc('run')
        crouch = self.proc('crouch')
        if crouch:
            crouch.stop(signal.SIGKILL, 1)
        if run:
            LOG.add('panel', 'EMERGENCY STOP: torque off now, no crouch', 'error')
            self.phase = 'stopping'
            threading.Thread(target=run.stop, args=(signal.SIGINT, 5), daemon=True).start()
        return {'ok': True}

    # ---- Windows camera streamer
    def start_camera(self, o):
        if not IS_WSL:
            raise ValueError('the Windows camera streamer only works under WSL2')
        if self.proc('camera'):
            raise ValueError('the camera streamer is already running')
        idx = int(o.get('index', self.settings.get('win_camera_index', 0)))
        self.save_settings({'win_camera_index': idx})
        ip = wsl_ip()
        script = wslpath_w(os.path.join(WS, 'vision', 'win_camera_sender.py'))
        argv = ['python.exe', '-u', script, str(idx), ip]
        LOG.add('panel', '$ ' + ' '.join(shlex.quote(a) for a in argv), 'cmd')
        self.procs['camera'] = Proc('camera', argv, cwd='/mnt/c')
        return {'ok': True, 'wsl_ip': ip}

    # ---- recordings
    def start_bag(self):
        if self.proc('bag'):
            raise ValueError('already recording')
        if not self.proc('run'):
            raise ValueError('start a run first: rosbag needs the ROS master')
        out = os.path.join(self.current_rec_dir(), 'robot.bag')
        topics = ['/robotis_mini/joint_states', '/robotis_mini/whole_body_controller/command',
                  '/robotis_mini/servo_status', '/gazebo/model_states']
        cmd = 'exec rosbag record -O %s %s' % (shlex.quote(out), ' '.join(topics))
        LOG.add('panel', '$ ' + cmd.replace('exec ', ''), 'cmd')
        self.procs['bag'] = Proc('bag', ros_shell(cmd))
        return {'ok': True, 'file': out}

    def stop_bag(self):
        p = self.proc('bag')
        if p:
            p.stop(signal.SIGINT, 10)  # SIGINT lets rosbag close the file properly
            if self.rec_dir and os.path.exists(os.path.join(self.rec_dir, 'robot.bag')):
                threading.Thread(target=self._extract_bag, args=(self.rec_dir,), daemon=True).start()
        return {'ok': True}

    def _extract_bag(self, d):
        LOG.add('panel', 'extracting robot.bag -> robot_extracted.npz')
        p = Proc('extract', ros_shell('exec python3 -u %s %s' % (
            shlex.quote(os.path.join(TOOLS, 'extract_bag.py')), shlex.quote(d))))
        p.p.wait()

    def start_screen(self, o):
        if not IS_WSL:
            raise ValueError('screen recording uses record_windows.py and needs WSL2 + Windows Python')
        if self.proc('screen'):
            raise ValueError('already recording the screen')
        fps = float(o.get('fps', self.settings.get('record_fps', 15)))
        d = self.current_rec_dir()
        out, stop = os.path.join(d, 'screen.mp4'), os.path.join(d, '.stop_screen')
        if os.path.exists(stop):
            os.remove(stop)
        self.screen_stop_file = stop
        argv = ['python.exe', '-u', wslpath_w(os.path.join(TOOLS, 'record_windows.py')),
                wslpath_w(out), wslpath_w(stop), str(fps)]
        LOG.add('panel', '$ ' + ' '.join(shlex.quote(a) for a in argv), 'cmd')
        self.procs['screen'] = Proc('screen', argv, cwd='/mnt/c')
        threading.Thread(target=self._after_screen, args=(self.procs['screen'], out), daemon=True).start()
        return {'ok': True, 'file': out}

    def stop_screen(self):
        p = self.proc('screen')
        if p and self.screen_stop_file:
            open(self.screen_stop_file, 'w').close()  # record_windows.py finishes the video
            LOG.add('panel', 'screen recording: finishing the video')
        return {'ok': True}

    def _after_screen(self, p, out):
        try:
            p.p.wait(timeout=6 * 3600)
        except subprocess.TimeoutExpired:
            p.stop()
        if self.screen_stop_file and os.path.exists(self.screen_stop_file):
            os.remove(self.screen_stop_file)
        if os.path.exists(out) and subprocess.call(['which', 'ffmpeg'], stdout=subprocess.DEVNULL) == 0:
            h264 = out[:-4] + '_h264.mp4'
            LOG.add('panel', 'converting the screen recording to H.264: ' + h264)
            Proc('ffmpeg', ['ffmpeg', '-y', '-loglevel', 'error', '-i', out, '-c:v', 'libx264',
                            '-pix_fmt', 'yuv420p', '-movflags', '+faststart', h264])

    # ---- wireless receiver over SSH
    def start_receiver(self, o):
        if self.proc('receiver'):
            raise ValueError('the receiver is already running')
        self.save_settings(o)
        target = str(o.get('ssh_target', '')).strip()
        if not re.match(r'^[\w.\-]+@[\w.\-:]+$', target):
            raise ValueError('enter the robot login as user@ip')
        ssh = 'ssh.exe' if o.get('ssh_command') == 'ssh.exe' else 'ssh'
        rdir = str(o.get('robot_dir', '~/robot_wireless')).strip() or '~/robot_wireless'
        extra = str(o.get('receiver_args', '')).strip()
        if extra and not re.match(r'^[\w.\-= ]+$', extra):
            raise ValueError('receiver options may only contain letters, digits, - . = and spaces')
        # A command run over SSH does not read the login scripts, so load ROS first: the
        # robot's dynamixel_sdk is installed in its catkin workspace
        env = ('for f in /opt/ros/*/setup.bash ~/catkin_ws/devel/setup.bash; '
               'do [ -f "$f" ] && . "$f"; done; ')
        remote = env + 'cd %s && exec python3 -u robot_receiver.py %s' % (rdir, extra)
        argv = [ssh, '-tt', '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=8', target, remote]
        LOG.add('panel', '$ ' + ' '.join(shlex.quote(a) for a in argv), 'cmd')
        self.procs['receiver'] = Proc('receiver', argv, stdin=True)
        return {'ok': True}

    def stop_receiver(self):
        p = self.proc('receiver')
        if p:
            try:  # Ctrl+C through the terminal: the receiver turns torque off and exits
                p.p.stdin.write('\x03')
                p.p.stdin.flush()
                p.p.wait(timeout=5)
            except Exception:  # noqa: BLE001
                pass
            p.stop(signal.SIGTERM, 3)
        return {'ok': True}

    # ---- servo tools (wired: U2D2 on the PC)
    def start_tool(self, o):
        name = o.get('name')
        if name not in TOOL_SCRIPTS:
            raise ValueError('unknown tool')
        if self.proc('tool'):
            raise ValueError('another tool is running')
        if self.proc('run') and self.run_mode == 'wired':
            raise ValueError('stop the wired run first: it is using the serial port')
        cmd = 'cd %s && exec python3 -u %s' % (shlex.quote(TOOLS), TOOL_SCRIPTS[name])
        LOG.add('panel', '$ python3 ' + TOOL_SCRIPTS[name], 'cmd')
        self.procs['tool'] = Proc('tool', ros_shell(cmd))
        return {'ok': True}

    def stop_proc(self, name):
        p = self.proc(name)
        if p:
            p.stop(signal.SIGINT, 5)
        return {'ok': True}

    # ---- status
    def status(self):
        procs = {}
        for name in ('run', 'crouch', 'camera', 'bag', 'screen', 'receiver', 'tool'):
            p = self.procs.get(name)
            procs[name] = p.info() if p else {'running': False}
        return {
            'phase': self.phase, 'mode': self.run_mode, 'robot_status': self.robot_status, 'procs': procs,
            'telemetry': self.telemetry if self.proc('run') else {},
            'rec_dir': os.path.relpath(self.rec_dir, WS) if self.rec_dir else None,
            'alerts': list(LOG.alerts),
            'env': {'wsl': IS_WSL, 'ros': os.path.exists(ROS_SETUP),
                    'workspace_built': os.path.exists(WS_SETUP), 'workspace': WS,
                    'serial': os.path.exists('/dev/ttyUSB0'),
                    'cameras': sorted(d for d in os.listdir('/dev') if d.startswith('video'))},
        }

    def shutdown_all(self):
        if self.proc('run'):
            LOG.add('panel', 'panel closing: stopping the run (torque off)', 'warn')
        self.stop_screen()
        for name in ('bag', 'run', 'camera', 'tool', 'telemetry', 'receiver'):
            p = self.proc(name)
            if p:
                p.stop(signal.SIGINT, 8)


PANEL = Panel()


# ---------------------------------------------------------------- HTTP
ROUTES = {
    '/api/run/start': lambda b: PANEL.start_run(b),
    '/api/run/stop': lambda b: PANEL.stop_run(crouch=b.get('crouch', True)),
    '/api/run/estop': lambda b: PANEL.emergency_stop(),
    '/api/camera/start': lambda b: PANEL.start_camera(b),
    '/api/camera/stop': lambda b: PANEL.stop_proc('camera'),
    '/api/record/bag/start': lambda b: PANEL.start_bag(),
    '/api/record/bag/stop': lambda b: PANEL.stop_bag(),
    '/api/record/screen/start': lambda b: PANEL.start_screen(b),
    '/api/record/screen/stop': lambda b: PANEL.stop_screen(),
    '/api/receiver/start': lambda b: PANEL.start_receiver(b),
    '/api/receiver/stop': lambda b: PANEL.stop_receiver(),
    '/api/tool/start': lambda b: PANEL.start_tool(b),
    '/api/tool/stop': lambda b: PANEL.stop_proc('tool'),
    '/api/settings': lambda b: PANEL.save_settings(b),
}
TYPES = {'.html': 'text/html; charset=utf-8', '.css': 'text/css', '.js': 'application/javascript',
         '.svg': 'image/svg+xml', '.png': 'image/png', '.ico': 'image/x-icon'}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        data = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        url = urlparse(self.path)
        if url.path == '/api/status':
            return self._json(PANEL.status())
        if url.path == '/api/settings':
            return self._json(PANEL.settings)
        if url.path == '/api/logs':
            since = int(parse_qs(url.query).get('since', ['0'])[0])
            return self._json({'lines': LOG.since(since)})
        path = 'index.html' if url.path in ('/', '') else url.path.lstrip('/')
        full = os.path.realpath(os.path.join(STATIC, path))
        if not full.startswith(os.path.realpath(STATIC)) or not os.path.isfile(full):
            return self._json({'error': 'not found'}, 404)
        data = open(full, 'rb').read()
        self.send_response(200)
        self.send_header('Content-Type', TYPES.get(os.path.splitext(full)[1], 'application/octet-stream'))
        self.send_header('Content-Length', str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_POST(self):
        # Same-origin only: a web page elsewhere must not be able to move the robot
        origin = self.headers.get('Origin')
        if origin and urlparse(origin).hostname not in ('localhost', '127.0.0.1', HOST):
            return self._json({'error': 'forbidden origin'}, 403)
        route = ROUTES.get(urlparse(self.path).path)
        if not route:
            return self._json({'error': 'not found'}, 404)
        try:
            n = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(n) or b'{}') if n else {}
            return self._json(route(body))
        except (ValueError, OSError, subprocess.SubprocessError) as e:
            return self._json({'error': str(e)}, 400)


class Server(ThreadingMixIn, HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    srv = Server((HOST, PORT), Handler)
    LOG.add('panel', 'control panel on http://%s:%d (workspace %s)' % (
        'localhost' if HOST == '127.0.0.1' else HOST, PORT, WS))
    if not os.path.exists(WS_SETUP):
        LOG.add('panel', 'devel/setup.bash not found: run catkin_make in the workspace first', 'warn')
    print('MINI control panel: open http://localhost:%d  (Ctrl+C here closes it)' % PORT, flush=True)

    def bye(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, bye)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        PANEL.shutdown_all()
        srv.server_close()


if __name__ == '__main__':
    sys.exit(main())
