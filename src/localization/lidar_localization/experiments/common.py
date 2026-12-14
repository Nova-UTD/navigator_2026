"""Shared plumbing for the experiment commands (runs on the host, standard library only).

The commands run on the host because they have to reach three places: CARLA (a host
program), the carla_interface bridge container, and the navigator container. Everything they
start runs in the background with its log in a file; only RViz (and the report at the end)
opens on your desktop. Your terminal shows the progress, and where the logs are if a step fails.
"""

import datetime
import json
import os
import re
import socket
import subprocess
import time

USER = os.environ.get('USER') or os.environ.get('LOGNAME')
HOME = os.path.realpath(os.path.expanduser('~'))
EXPERIMENTS = os.path.dirname(os.path.realpath(__file__))
REPO = os.path.realpath(os.path.join(EXPERIMENTS, '..', '..', '..', '..'))   # navigator_2026
CARLA_INTERFACE = os.path.join(HOME, 'carla_interface')
CARLA_SH = '/home/share/carla/CarlaUE4.sh'
NAV = f'navigator_2026_carla_{USER}'

# Where the results go (host path, and the same folder inside the navigator container).
HOST_DATA, CONTAINER_DATA = '/storage/bags/loc', '/bags/loc'
MAPS = os.path.join(HOST_DATA, 'maps')
RUNS = os.path.join(HOST_DATA, 'runs')
REPORTS = os.path.join(HOST_DATA, 'reports')

# The experiments folder inside the navigator container (the repo is mounted at /navigator).
C_EXPERIMENTS = '/navigator/' + os.path.relpath(EXPERIMENTS, REPO)
PARAMS = '/navigator/install/lidar_localization/share/lidar_localization/config/params.carla.yaml'
LIDAR_TOPIC = '/carla/hero/lidar'
ROS = 'set -o pipefail && source /opt/ros/humble/setup.bash && source /navigator/install/setup.bash'
WINDOW_MARK = 'LOCEXP_WINDOW'  # older versions opened terminal windows marked with this; close_windows() closes them


# ---------------------------------------------------------------- output

def say(msg):
    print(f'\n\033[1;36m==> {msg}\033[0m', flush=True)


def ok(msg):
    print(f'    \033[32m✔\033[0m {msg}', flush=True)


def note(msg):
    print(f'    {msg}', flush=True)


class Failed(Exception):
    pass


def die(msg):
    raise Failed(msg)


def stamp():
    return datetime.datetime.now().strftime('%Y%m%d-%H%M%S')


def to_container(path):
    return path.replace(HOST_DATA, CONTAINER_DATA, 1)


def read(path):
    try:
        with open(path, errors='replace') as f:
            return f.read()
    except (FileNotFoundError, PermissionError):
        return ''


# ---------------------------------------------------------------- running commands

def run(cmd, check=True, capture=False, cwd=None, env=None, quiet=False, timeout=None):
    """Run a command (list). Returns its output text if capture, else its exit code.

    Output streams to this terminal unless capture or quiet. With check, a failure shows
    the output and stops the command.
    """
    hidden = capture or quiet
    try:
        p = subprocess.run(cmd, cwd=cwd, env=env, text=True, timeout=timeout,
                           stdout=subprocess.PIPE if hidden else None,
                           stderr=subprocess.STDOUT if hidden else None)
    except subprocess.TimeoutExpired:
        die(f'Timed out after {timeout} s: {" ".join(cmd)[:200]}')
    if check and p.returncode != 0:
        if hidden and p.stdout:
            print(p.stdout[-3000:])
        die(f'Command failed ({p.returncode}): {" ".join(cmd)[:300]}')
    return p.stdout if capture else p.returncode


def nav(cmd, detach=False, check=True, capture=False, quiet=False, timeout=None):
    """Run a bash command in the navigator container, with ROS and the workspace sourced."""
    args = ['docker', 'exec'] + (['-d'] if detach else []) + [NAV, 'bash', '-c', f'{ROS} && {cmd}']
    return run(args, check=check, capture=capture, quiet=quiet, timeout=timeout)


def port_open(port):
    with socket.socket() as s:
        s.settimeout(1)
        return s.connect_ex(('127.0.0.1', port)) == 0


def wait_for(cond, seconds, what, every=2.0):
    end = time.time() + seconds
    while time.time() < end:
        if cond():
            return
        time.sleep(every)
    die(f'Timed out after {seconds:.0f} s waiting for {what}')


# ---------------------------------------------------------------- windows

def desktop_env():
    """Environment for opening things on your desktop (the report in your browser), or None if
    there's no desktop. RViz gets its display separately, through docker/x11.sh.

    Works from a desktop terminal and from ssh / VS Code: the display comes from docker/x11.sh,
    the session bus (the browser needs it) from your desktop session.
    """
    env = dict(os.environ)
    display = env.get('DISPLAY') or (run(['bash', os.path.join(REPO, 'docker/x11.sh')], check=False,
                                         capture=True) or '').strip()
    if not display:
        return None
    env['DISPLAY'] = display
    env.setdefault('XAUTHORITY', os.path.join(HOME, '.Xauthority'))
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        if read(f'/proc/{pid}/comm').strip() not in ('gnome-session-b', 'gnome-session-binary', 'gnome-shell'):
            continue
        try:
            pe = dict(x.split('=', 1) for x in read(f'/proc/{pid}/environ').split('\0') if '=' in x)
        except ValueError:
            continue
        if pe.get('DISPLAY') == display and pe.get('DBUS_SESSION_BUS_ADDRESS'):
            env['DBUS_SESSION_BUS_ADDRESS'] = pe['DBUS_SESSION_BUS_ADDRESS']
            break
    return env


class Gui:
    """What opens on your desktop: RViz and the report. Nothing else does: everything else runs in
    the background with its log in a file. Off with --no-gui, or when there's no desktop."""

    def __init__(self, enabled=True):
        self.env = desktop_env() if enabled else None
        if enabled and self.env is None:
            note('(no desktop display found: no RViz, the rest runs as usual)')

    @property
    def enabled(self):
        return self.env is not None

    def rviz(self, config, log):
        """Open RViz (it runs in the navigator container; its display comes from docker/x11.sh)."""
        if not self.enabled:
            return
        nav(f'bash /navigator/docker/entrypoint.sh "rviz2 -d {config} --ros-args -p use_sim_time:=true" '
            f'> {to_container(log)} 2>&1', detach=True)

    def show_file(self, path):
        if self.enabled:
            subprocess.Popen(['xdg-open', path], env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def close_windows():
    """Close any terminal window an older version of these tools opened."""
    me = os.getpid()
    for pid in os.listdir('/proc'):
        if not pid.isdigit() or int(pid) == me:
            continue
        try:
            if os.stat(f'/proc/{pid}').st_uid != os.getuid():
                continue
        except FileNotFoundError:
            continue
        if read(f'/proc/{pid}/cmdline').replace('\0', ' ').startswith(f'bash -c : {WINDOW_MARK}'):
            try:
                os.kill(int(pid), 15)
            except ProcessLookupError:
                pass


# ---------------------------------------------------------------- the simulator and containers

class Sim:
    """Gets CARLA, the carla_interface bridge, the car and the navigator container ready,
    and puts everything back the way it was at the end."""

    def __init__(self, gui, keep_sim=False, log_dir=None):
        domain = os.environ.get('ROS_DOMAIN_ID', '')
        if not domain.isdigit():
            die('ROS_DOMAIN_ID is not set in this terminal. Run: export ROS_DOMAIN_ID=<yours> (yours is 113)')
        self.domain = int(domain)
        self.port = 2000 + self.domain
        self.gui = gui
        self.keep_sim = keep_sim
        self.log_dir = log_dir or '/tmp'   # host folder for logs (in the run's folder when there is one)
        os.makedirs(self.log_dir, exist_ok=True)
        self.started_carla = False
        self.started_bridge_container = None
        self.bridge = None
        self.driver_on = False

    # -- navigator container

    def ensure_navigator(self):
        say(f'[navigator container] {NAV}')
        display = (run(['bash', os.path.join(REPO, 'docker/x11.sh')], check=False, capture=True) or '').strip()
        if run(['docker', 'inspect', '-f', '{{.State.Running}}', NAV], check=False, capture=True).strip() != 'true':
            # PWD too: docker-compose.yml mounts $PWD as /navigator.
            run(['docker', 'compose', 'up', '-d', '--no-recreate', 'navigator_carla'], cwd=REPO,
                env=dict(os.environ, DISPLAY=display, PWD=REPO))
        ok('running' + (f' (RViz opens on display {display})' if display else ''))
        if nav('python3 -c "import map_closures"', check=False, quiet=True) != 0:
            note('installing map_closures in the container (the Dockerfile does this on the next image build)')
            run(['docker', 'exec', NAV, 'pip3', 'install', '-q', '--no-deps', 'map_closures==1.0.1'])
        say('[navigator container] building lidar_localization')
        nav('cd /navigator && rm -rf build/lidar_localization install/lidar_localization && '
            'colcon build --packages-select lidar_localization 2>&1 | tail -2')
        nav('ros2 pkg prefix lidar_localization', quiet=True)
        ok('built')
        self.stop_leftovers()

    def stop_leftovers(self):
        """Stop anything an earlier experiment left behind, and close its windows."""
        # Each pattern starts with [x]: it still matches the program, but never this shell's own command
        # line (otherwise the first pkill would stop this shell before the others run).
        nav(f'pkill -INT -f "[p]ython3 .*ros2 bag record -o {CONTAINER_DATA}"; '
            f'pkill -f "[r]viz2 -d {C_EXPERIMENTS}"; '
            f'pkill -TERM -f "[p]ython3 -u {C_EXPERIMENTS}/container/live_viz.py"; '
            f'pkill -INT -f "[l]idar_localization_node .*publish_debug"; true', check=False, quiet=True)
        close_windows()

    # -- CARLA

    CARLA_PATTERN = '^[^ ]*CarlaUE4-Linux-Shipping .*-carla-rpc-port={port}( |$)'  # POSIX regex for pkill

    def carla_responds(self, timeout_s=15):
        """True if CARLA answers a real request, not just has its port open: a CARLA stuck while
        shutting down keeps the port open but never answers, and the bridge then times out.
        Asked from the bridge image, which has CARLA's Python API."""
        code = ('import carla; c = carla.Client("localhost", %d); c.set_timeout(%d); '
                'print("CARLA_OK", c.get_world().get_map().name)' % (self.port, timeout_s))
        script = ('export PYTHONPATH=/carla/PythonAPI/carla/dist/carla-0.9.13-py3.7-linux-x86_64.egg:'
                  '/carla/PythonAPI/carla; python3 -c ' + "'" + code + "'")
        out = run(['docker', 'run', '--rm', '--network', 'host', '--entrypoint', 'bash',
                   '-v', '/home/share/carla:/carla:ro', 'carla_bridge', '-c', script],
                  check=False, capture=True, timeout=timeout_s + 30) or ''
        return 'CARLA_OK' in out

    def stop_carla(self):
        """Stop the CARLA on this port: ask it to quit, and force it if it hasn't after 20 s."""
        pattern = self.CARLA_PATTERN.format(port=self.port)
        run(['pkill', '-f', pattern], check=False, quiet=True)
        end = time.time() + 20
        while time.time() < end and run(['pgrep', '-f', pattern], check=False, quiet=True) == 0:
            time.sleep(1)
        if run(['pgrep', '-f', pattern], check=False, quiet=True) == 0:
            run(['pkill', '-9', '-f', pattern], check=False, quiet=True)
            time.sleep(2)

    def ensure_carla(self):
        say(f'[host] CARLA on port {self.port}')
        if port_open(self.port):
            if self.carla_responds():
                ok('already running')
                return
            note('a CARLA is on this port but not answering (stuck, e.g. while shutting down): restarting it')
            self.stop_carla()
            wait_for(lambda: not port_open(self.port), 30, f'the stuck CARLA to free port {self.port}')
        log = os.path.join(self.log_dir, 'carla.log')
        subprocess.Popen([CARLA_SH, f'-carla-rpc-port={self.port}', '-RenderOffScreen'],
                         stdout=open(log, 'w'), stderr=subprocess.STDOUT, start_new_session=True)
        self.started_carla = True
        wait_for(lambda: port_open(self.port), 180, f'CARLA to open port {self.port} (log: {log})')
        wait_for(lambda: self.carla_responds(), 120, f'CARLA to answer (log: {log})', every=5)
        ok(f'started (log: {log})')

    # -- the carla_interface bridge (the normal way: docker compose run carla_bridge + ros2 launch)

    def find_bridge(self):
        names = run(['docker', 'ps', '--filter', f'label=com.docker.compose.project.working_dir={CARLA_INTERFACE}',
                     '--format', '{{.Names}}'], capture=True).split()
        return names[0] if names else None

    def bridge_running(self, container):
        return run(['docker', 'exec', container, 'pgrep', '-f', 'ros2 launch launch.carla_interface'],
                   check=False, quiet=True) == 0

    def loaded_town(self):
        out = nav(f'python3 {C_EXPERIMENTS}/container/check_inputs.py --town-only --timeout 60',
                  check=False, capture=True) or ''
        m = re.search(r'TOWN (\S+)', out)
        return m.group(1).split('/')[-1] if m else None

    # The bridge is ready once it has spawned the car's lidar (carla_spawn_objects logs this).
    BRIDGE_READY = "id='lidar') spawned successfully"

    def bridge_log(self, container, own):
        """The bridge's output: `docker logs` for a container we started, /tmp/bridge.log in yours."""
        cmd = ['docker', 'logs', container] if own else ['docker', 'exec', container, 'cat', '/tmp/bridge.log']
        return run(cmd, check=False, capture=True) or ''

    def container_running(self, container):
        return run(['docker', 'inspect', '-f', '{{.State.Running}}', container], check=False,
                   capture=True).strip() == 'true'

    def save_bridge_log(self, container, own, name='bridge.log'):
        path = os.path.join(self.log_dir, name)
        with open(path, 'w') as f:
            f.write(self.bridge_log(container, own))
        return path

    def wait_bridge_ready(self, container, own, seconds=150):
        """True once the bridge has spawned the car; False if it died or never got there."""
        end = time.time() + seconds
        while time.time() < end:
            log = self.bridge_log(container, own)
            if self.BRIDGE_READY in log:
                return True
            died = (not self.container_running(container)) or (
                not own and not self.bridge_running(container)) or '[bridge-1]: process has died' in log
            if died:
                return False
            time.sleep(3)
        return False

    def start_bridge(self, town):
        """Start the bridge the normal way (ros2 launch launch.carla_interface.py) and wait until it has
        spawned the car. It can die while CARLA is still warming up (its first town load has a 30 s
        timeout), so it gets a second try; its log is kept in logs/bridge.log either way."""
        launch = f'ros2 launch launch.carla_interface.py town:={town}'
        for attempt in (1, 2):
            container = self.find_bridge()
            own = container is None
            if own:
                # Not --rm: the container (and its log) must survive the bridge dying, to see why.
                # PWD too: carla_interface's docker-compose.yml mounts ${PWD} as /carla_interface, and
                # running from another folder doesn't change $PWD (the bridge then can't find its launch file).
                run(['docker', 'compose', 'run', '-d', 'carla_bridge', launch], cwd=CARLA_INTERFACE,
                    env=dict(os.environ, ROS_DOMAIN_ID=str(self.domain), PWD=CARLA_INTERFACE), quiet=True)
                wait_for(lambda: self.find_bridge() is not None, 60, 'the carla_interface bridge container')
                container = self.started_bridge_container = self.find_bridge()
            else:
                run(['docker', 'exec', '-d', container, '/entrypoint.sh', f'{launch} > /tmp/bridge.log 2>&1'])
            self.bridge = container
            if self.wait_bridge_ready(container, own):
                where = f'container {container}' if own else f'your container {container}'
                ok(f'started: {launch} ({where})')
                return
            log = self.save_bridge_log(container, own, f'bridge_attempt{attempt}.log')
            if own:
                run(['docker', 'rm', '-f', container], check=False, quiet=True)
                self.started_bridge_container = None
            if attempt == 1:
                note(f'the bridge didn\'t come up (log: {log}); trying once more')
                if not self.carla_responds():
                    note('CARLA isn\'t answering either: restarting CARLA first')
                    self.stop_carla()
                    self.ensure_carla()
                else:
                    time.sleep(15)
        print('\n'.join(read(log).splitlines()[-30:]))
        die(f'The carla_interface bridge didn\'t start twice (its log is above; full log: {log}).')

    def ensure_bridge(self, town):
        say(f'[bridge container] carla_interface bridge, town {town}')
        container = self.find_bridge()
        if container and self.bridge_running(container):
            current = self.loaded_town()
            if current and current.lower() == town.lower():
                self.bridge = container
                ok(f'already running {town} in {container}')
                return
            note(f'it is running {current or "an unknown town"}: restarting it with {town}')
            run(['docker', 'exec', container, 'pkill', '-INT', '-f', 'ros2 launch launch.carla_interface'],
                check=False, quiet=True)
            wait_for(lambda: self.find_bridge() is None or not self.bridge_running(self.find_bridge()), 60,
                     'the old bridge to stop')
            time.sleep(3)
        self.start_bridge(town)

    # -- checks

    def check_inputs(self, town=None, move_seconds=0):
        say('[navigator container] checking the inputs' + (' and that the car is driving' if move_seconds else ''))
        args = f' --expect-town {town}' if town else ''
        args += f' --move-seconds {move_seconds}' if move_seconds else ''
        if nav(f'python3 {C_EXPERIMENTS}/container/check_inputs.py --timeout 120{args}', check=False) != 0:
            if self.bridge:
                own = self.bridge == self.started_bridge_container
                log = self.save_bridge_log(self.bridge, own)
                print('\nThe last lines of the bridge\'s log:\n' + '\n'.join(read(log).splitlines()[-25:]))
                die(f'An input is missing or wrong (the FAIL line above; bridge log: {log}).')
            die('An input is missing or wrong (see the FAIL line above).')

    # -- the car

    def start_driver(self, seed, speed):
        say('[bridge container] driving the car along the lanes')
        for name in ('driver.py', 'follower.py'):
            run(['docker', 'cp', os.path.join(EXPERIMENTS, 'container', name), f'{self.bridge}:/tmp/{name}'],
                quiet=True)
        self.stop_driver(force=True)
        run(['docker', 'exec', self.bridge, 'rm', '-f', '/tmp/driver.log'], check=False, quiet=True)
        cmd = f'python3 -u /tmp/driver.py {self.port} {seed} {speed}'
        run(['docker', 'exec', '-d', self.bridge, '/entrypoint.sh', f'{cmd} > /tmp/driver.log 2>&1'])
        wait_for(lambda: any(k in self.driver_log() for k in ('Driving hero', 'Traceback', 'No vehicle')), 90,
                 'the driver to start')
        if 'Driving hero' not in self.driver_log():
            print(self.driver_log())
            die(f'The car driver did not start (its log is above; /tmp/driver.log in {self.bridge}).')
        self.driver_on = True
        ok(self.driver_log().strip().splitlines()[-1])

    def driver_log(self):
        return run(['docker', 'exec', self.bridge, 'cat', '/tmp/driver.log'], check=False, capture=True) or ''

    def driver_running(self):
        return run(['docker', 'exec', self.bridge, 'pgrep', '-f', '^python3 -u /tmp/driver.py'],
                   check=False, quiet=True) == 0

    def distance(self):
        driven = re.findall(r'([\d.]+) m driven', self.driver_log())
        return float(driven[-1]) if driven else 0.0

    def stop_driver(self, force=False):
        if (self.driver_on or force) and self.bridge:
            run(['docker', 'exec', self.bridge, 'pkill', '-INT', '-f', '^python3 -u /tmp/driver.py'],
                check=False, quiet=True)
            self.driver_on = False

    # -- recording

    def start_recording(self, bag, topics):
        if os.path.exists(bag):
            die(f'{bag} already exists')
        os.makedirs(os.path.dirname(bag), exist_ok=True)
        log = os.path.join(self.log_dir, f'record_{os.path.basename(bag)}.log')
        nav(f'ros2 bag record -o {to_container(bag)} {" ".join(topics)} > {to_container(log)} 2>&1', detach=True)
        wait_for(lambda: os.path.isdir(bag), 60, f'the recording to start (log: {log})')
        ok(f'recording → {bag}')

    def stop_recording(self, bag):
        nav(f'pkill -INT -f "[p]ython3 .*ros2 bag record -o {to_container(bag)}"; true', check=False, quiet=True)
        wait_for(lambda: os.path.isfile(os.path.join(bag, 'metadata.yaml')), 60, 'the recording to close')

    def drive_for(self, minutes, status=None):
        """Wait while the car drives, printing progress; stop if the driver dies."""
        end = time.time() + minutes * 60
        while time.time() < end:
            time.sleep(min(30, max(0.0, end - time.time())))
            if not self.driver_running():
                print(self.driver_log()[-1500:])
                die(f'The car driver stopped (its log is above; /tmp/driver.log in {self.bridge}).')
            extra = f', {status()}' if status else ''
            note(f'{minutes * 60 - (end - time.time()):5.0f} s / {minutes * 60:.0f} s, '
                 f'{self.distance():.0f} m driven{extra}')

    # -- the end

    def finish(self):
        """Stop the car, the experiment's processes and windows, and CARLA / the bridge if this
        command started them (unless keep_sim). Safe to call more than once."""
        self.stop_driver()
        self.stop_leftovers()
        if not self.keep_sim:
            if self.started_bridge_container:
                # Keep its log, then remove it (it's started without --rm so a failure can be read).
                self.save_bridge_log(self.started_bridge_container, own=True)
                run(['docker', 'rm', '-f', self.started_bridge_container], check=False, quiet=True)
                self.started_bridge_container = None
            if self.started_carla:
                # Waits for it to exit and forces it if needed: a CARLA left stuck while shutting down
                # keeps its port open, and the next command's bridge then times out against it.
                self.stop_carla()
                self.started_carla = False
        close_windows()


def give_back(path):
    """Files written in the container belong to root: hand them back to you."""
    run(['docker', 'exec', NAV, 'chown', '-R', f'{os.getuid()}:{os.getgid()}', to_container(path)],
        check=False, quiet=True)


def write_json(path, data):
    with open(path, 'w') as f:
        json.dump(data, f, indent=2)


def read_json(path):
    with open(path) as f:
        return json.load(f)
