#!/usr/bin/env python3
"""LiDAR localization experiments in CARLA: one command per step, from one terminal on the host.

    loc.py build-maps Town05              drive Town05 and build its ground_truth and slam maps
    loc.py build-maps --rebuild <folder>  rebuild the maps from that folder's recorded drive (no driving)
    loc.py localize Town05 --map slam     localize live on that SLAM map (or --map ground_truth)
    loc.py score <run> [<run> ...]        score runs: a report with graphs; several runs = a comparison
    loc.py stop                           stop anything these commands left running

Run it in a normal terminal on the machine (not inside a container). It starts CARLA and the
carla_interface bridge (ros2 launch launch.carla_interface.py town:=...) if they aren't running,
switches town if needed, and drives the car itself. Everything runs in the background with its
log in the run's logs/ folder; only RViz (and the report, for score) opens on your desktop. This
terminal shows the progress. Ctrl-C at any time stops everything cleanly.

Results go to /storage/bags/loc/: maps/<Town>/<date-time>/ (latest = maps/<Town>/latest),
runs/<date-time>_<Town>_<map>/, reports/<date-time>/. `score` also copies the reports it writes to
~/localization-reports/ and opens them from there (some browsers can't open files outside your home).
"""

import argparse
import glob
import json
import os
import re
import shutil
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from common import (C_EXPERIMENTS, LIDAR_TOPIC, MAPS, PARAMS, REPORTS, RUNS, Failed, Gui, Sim,  # noqa: E402
                    close_windows, die, give_back, nav, note, ok, read, say, stamp,
                    to_container, wait_for, write_json)

RVIZ = f'{C_EXPERIMENTS}/rviz'
VIEW = os.path.join(os.path.expanduser('~'), 'localization-reports')  # copies you can open in a browser




def last_live(log):
    lines = [line for line in read(log).splitlines() if line.startswith('LIVE ')]
    try:
        return json.loads(lines[-1][5:]) if lines else {}
    except ValueError:
        return {}


# ---------------------------------------------------------------- build-maps

def build_maps(a, gui):
    if a.rebuild:
        return rebuild_maps(a, gui)
    if not a.town:
        die('Give a town (e.g. loc.py build-maps Town02), or --rebuild <maps folder>')
    town = a.town
    out = os.path.join(MAPS, town, stamp())
    bag = os.path.join(out, 'drive')
    os.makedirs(out, exist_ok=True)
    sim = Sim(gui, a.keep_sim, log_dir=os.path.join(out, 'logs'))
    print(f'\nBuilding maps of {town} → {out}')
    try:
        sim.ensure_navigator()
        sim.ensure_carla()
        sim.ensure_bridge(town)
        sim.check_inputs(town)
        say('[navigator container] RViz: the car driving, its lidar, and the map forming')
        nav(f'python3 -u {C_EXPERIMENTS}/container/live_viz.py --mode build '
            f'> {to_container(os.path.join(sim.log_dir, "live_viz.log"))} 2>&1', detach=True)
        gui.rviz(f'{RVIZ}/build_maps.rviz', os.path.join(sim.log_dir, 'rviz.log'))
        say(f'[navigator container] recording the mapping drive ({a.minutes:g} min)')
        sim.start_recording(bag, [LIDAR_TOPIC, '/tf', '/tf_static', '/clock'])
        sim.start_driver(a.seed, a.speed)
        sim.check_inputs(move_seconds=15)
        sim.drive_for(a.minutes)
        say('Stopping the drive')
        sim.stop_recording(bag)
        sim.stop_driver()
        ok(f'drove {sim.distance():.0f} m')
        sim.finish()   # the simulator isn't needed to build the maps
        make_maps(out, town)
    finally:
        sim.finish()


def rebuild_maps(a, gui):
    """Build the maps again from a folder's recorded drive, without driving."""
    out = os.path.realpath(a.rebuild)
    if not os.path.isfile(os.path.join(out, 'drive', 'metadata.yaml')):
        die(f'{out} has no recorded drive ({out}/drive/metadata.yaml)')
    town = os.path.basename(os.path.dirname(out))
    print(f'\nRebuilding the maps of {town} from {out}/drive')
    Sim(gui, log_dir=os.path.join(out, 'logs')).ensure_navigator()
    make_maps(out, town)


def make_maps(out, town):
    """Build the ground_truth and slam maps from <out>/drive, point maps/<town>/latest at them, report."""
    bag = os.path.join(out, 'drive')
    for mode in ('ground_truth', 'slam'):
        say(f'[navigator container] building the {mode} map')
        target = to_container(os.path.join(out, mode))
        nav(f'rm -rf {target} && export OMP_NUM_THREADS=8 && ros2 run lidar_localization build_map '
            f'{to_container(bag)} {target} --mode {mode} --town {town} --lidar-topic {LIDAR_TOPIC} '
            f'2>&1 | grep -v "^  scan "')
    give_back(out)
    latest = os.path.join(MAPS, town, 'latest')
    if os.path.islink(latest):
        os.remove(latest)
    os.symlink(os.path.basename(out), latest)

    print('\n' + '=' * 70)
    for mode in ('ground_truth', 'slam'):
        meta = read(os.path.join(out, mode, 'metadata.yaml'))
        get = lambda k: (re.search(rf'{k}: (\d+)', meta) or [None, '?'])[1]
        print(f'  {mode:13} {get("num_local_maps")} chunks, {get("loop_closures")} loop closures, '
              f'{get("scans_skipped")} scans skipped  → {os.path.join(out, mode)}')
    closures = re.search(r'loop_closures: (\d+)', read(os.path.join(out, 'slam', 'metadata.yaml')))
    if closures and closures.group(1) == '0':
        print('  ⚠ the SLAM map has no loop closures: the drive never came back to a place it had been, so '
              'its drift can\'t be corrected. Try a longer drive: --minutes 15')
    print(f'\n  Maps of {town} saved (also as {latest}).')
    print(f'  Next: loc localize {town} --map ground_truth   and   loc localize {town} --map slam')
    print('=' * 70)



# ---------------------------------------------------------------- localize

def resolve_map(target, which):
    """A town name, a maps/<Town>/<date-time> folder, or a map folder itself."""
    candidates = [target,
                  os.path.join(target, which),
                  os.path.join(MAPS, target, 'latest', which),
                  os.path.join(target, 'latest', which)]
    for c in candidates:
        if os.path.isfile(os.path.join(c, 'metadata.yaml')):
            return os.path.realpath(c)
    die(f'No {which} map found for "{target}". Build one first: loc.py build-maps <Town>')


def localize(a, gui):
    map_dir = resolve_map(a.target, a.map)
    meta = read(os.path.join(map_dir, 'metadata.yaml'))
    town = (re.search(r'^town: (\S+)', meta, re.M) or [None, ''])[1].strip("'\"")
    mode = (re.search(r'^mode: (\S+)', meta, re.M) or [None, a.map])[1]
    if not town:
        die(f'{map_dir}/metadata.yaml has no town; rebuild it with loc.py build-maps')
    reference = os.path.join(os.path.dirname(map_dir), 'ground_truth') if mode == 'slam' else ''
    if reference and not os.path.isfile(os.path.join(reference, 'metadata.yaml')):
        reference = ''
    run_dir = os.path.join(RUNS, f'{stamp()}_{town}_{mode}')
    os.makedirs(run_dir, exist_ok=True)
    write_json(os.path.join(run_dir, 'info.json'), {
        'town': town, 'map_dir': to_container(map_dir), 'map_mode': mode,
        'reference_dir': to_container(reference) if reference else '', 'seed': a.seed, 'speed_m_s': a.speed,
        'minutes': a.minutes})
    print(f'\nLocalizing in {town} on the {mode} map {map_dir}\nRun → {run_dir}')
    sim = Sim(gui, a.keep_sim, log_dir=os.path.join(run_dir, 'logs'))
    node_log = os.path.join(sim.log_dir, 'localizer.log')
    viz_log = os.path.join(sim.log_dir, 'live_viz.log')
    try:
        sim.ensure_navigator()
        sim.ensure_carla()
        sim.ensure_bridge(town)
        sim.check_inputs(town)

        say('[navigator container] the localizer (lidar_localization_node, with its debug view on)')
        frame = ' -p map_frame:=slam_map' if mode == 'slam' else ''
        nav(f'export OMP_NUM_THREADS=8 && ros2 run lidar_localization lidar_localization_node --ros-args --params-file {PARAMS} '
            f'-p map_dir:={to_container(map_dir)} -p publish_debug:=true{frame} > {to_container(node_log)} 2>&1',
            detach=True)
        wait_for(lambda: 'Adding the map to MapClosures' in read(node_log) or '[ERROR]' in read(node_log), 120,
                 f'the localizer to load the map (log: {node_log})')
        if '[ERROR]' in read(node_log):
            print(read(node_log)[-2000:])
            die(f'The localizer reported an error (above; log: {node_log}).')
        ok(f'running (log: {node_log})')

        say('[navigator container] RViz: what the localizer is doing, next to the truth')
        ref_arg = f' --reference-dir {to_container(reference)}' if reference else ''
        nav(f'python3 -u {C_EXPERIMENTS}/container/live_viz.py --mode localize --map-dir {to_container(map_dir)}'
            f'{ref_arg} > {to_container(viz_log)} 2>&1', detach=True)
        gui.rviz(f'{RVIZ}/localize.rviz', os.path.join(sim.log_dir, 'rviz.log'))
        legend()

        say(f'[navigator container] recording the run ({a.minutes:g} min)')
        topics = ['/localization/lidar_pose', '/localization/debug/step', '/localization/debug/match',
                  '/tf', '/tf_static', '/clock', '/system/heartbeat'] + ([LIDAR_TOPIC] if a.record_lidar else [])
        sim.start_recording(os.path.join(run_dir, 'bag'), topics)
        sim.start_driver(a.seed, a.speed)
        sim.check_inputs(move_seconds=15)

        def status():
            live = last_live(viz_log)
            if not live.get('localized'):
                return 'waiting for the first map match'
            return (f'{live.get("matches", 0)} matches, live error {live.get("error_m", "?")} m '
                    f'(sideways {live.get("sideways_m", "?")} m)')
        sim.drive_for(a.minutes, status)
        say('Stopping')
        sim.stop_recording(os.path.join(run_dir, 'bag'))
        sim.stop_driver()
        matches = read(node_log).count('Matched map chunk')
        give_back(run_dir)
        print('\n' + '=' * 70)
        print(f'  Drove {sim.distance():.0f} m, {matches} map matches. Last live reading: {status()}')
        print(f'  Run saved: {run_dir}')
        print(f'  Score it:  python3 {sys.argv[0]} score {run_dir}')
        print('=' * 70)
    finally:
        sim.finish()


def legend():
    note('In RViz, the colours (also in the Displays list):')
    for line in ('grey        the map being localized on',
                 'light blue  the correct CARLA map (SLAM runs only): where grey and light blue differ, the SLAM '
                 'map is bent',
                 'green       lidar placed by the TRUE pose     yellow  lidar placed by the ESTIMATE '
                 '(they overlap when the estimate is right)',
                 'cyan        the chunk being built (matched against the map every ~60 m)',
                 'red         the map chunk the last match used',
                 'orange      the estimate (arrow + trail)      purple  KISS-ICP alone, without the map (drifts)',
                 'blue        the true path                     label above the car: live error'):
        note('  ' + line)


# ---------------------------------------------------------------- score

def resolve_run(target):
    if target == 'latest':
        runs = sorted(glob.glob(os.path.join(RUNS, '*')))
        if not runs:
            die('No runs yet: loc.py localize first')
        return runs[-1]
    for c in (target, os.path.join(RUNS, target)):
        if os.path.isfile(os.path.join(c, 'info.json')):
            return os.path.realpath(c)
    die(f'"{target}" is not a run folder (expected info.json in it, under {RUNS})')


def score(a, gui):
    runs = [resolve_run(r) for r in a.runs]
    say('[navigator container] scoring')
    compare = os.path.join(REPORTS, stamp()) if len(runs) > 1 else ''
    if compare:
        os.makedirs(compare, exist_ok=True)
    out = nav(f'export OMP_NUM_THREADS=8 && python3 -u {C_EXPERIMENTS}/container/report.py '
              + ' '.join(to_container(r) for r in runs) + (f' --compare {to_container(compare)}' if compare else ''),
              capture=True)
    print(out)
    for r in runs + ([compare] if compare else []):
        give_back(r)
    # Copy the reports into your home folder to view them: some browsers (Firefox installed as a
    # snap) can't open files outside it. The reports only use relative links, so the copies work.
    os.makedirs(VIEW, exist_ok=True)
    if compare:
        shown = os.path.join(VIEW, f'compare-{os.path.basename(compare)}')
        shutil.copytree(compare, shown, dirs_exist_ok=True)
        pages = [os.path.join(shown, 'index.html')]
    else:
        pages = []
        for r in runs:
            shown = os.path.join(VIEW, os.path.basename(r))
            shutil.copytree(os.path.join(r, 'report'), shown, dirs_exist_ok=True)
            pages.append(os.path.join(shown, 'index.html'))
    print('Reports (opening in your browser):')
    for p in pages:
        print(f'  {p}')
        gui.show_file(p)
    print(f'Originals: {compare or ", ".join(os.path.join(r, "report") for r in runs)}')


# ---------------------------------------------------------------- stop

def stop(a, gui):
    sim = Sim(gui, keep_sim=not a.all)
    say('Stopping what the experiment commands left running')
    bridge = sim.find_bridge()
    if bridge:
        sim.bridge = bridge
        sim.stop_driver(force=True)
    sim.stop_leftovers()
    if a.all:
        sim.started_carla = True
        sim.started_bridge_container = bridge
    sim.finish()
    close_windows()
    ok('done' + (' (CARLA and the bridge too)' if a.all else ' (CARLA and the bridge left running; --all stops them)'))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='command', required=True)
    b = sub.add_parser('build-maps', help='drive a town and build its ground_truth and slam maps')
    b.add_argument('town', nargs='?', help='e.g. Town02, Town05')
    b.add_argument('--rebuild', metavar='FOLDER', help='rebuild the maps from FOLDER/drive instead of driving')
    b.add_argument('--minutes', type=float, default=10.0, help='length of the mapping drive (default 10)')
    b.add_argument('--seed', type=int, default=1, help='route: which way the car turns at junctions')
    b.add_argument('--speed', type=float, default=6.0, help='m/s (default 6)')
    b.add_argument('--keep-sim', action='store_true', help='leave CARLA and the bridge running afterwards')
    loc = sub.add_parser('localize', help='localize live on a map')
    loc.add_argument('target', help='a town (uses its latest maps), a maps/<Town>/<date-time> folder, or a map folder')
    loc.add_argument('--map', choices=('slam', 'ground_truth'), default='slam')
    loc.add_argument('--minutes', type=float, default=5.0, help='length of the drive (default 5)')
    loc.add_argument('--seed', type=int, default=2, help='route (default 2: different from the mapping drive)')
    loc.add_argument('--speed', type=float, default=6.0)
    loc.add_argument('--record-lidar', action='store_true', help='also record the lidar (big)')
    loc.add_argument('--keep-sim', action='store_true')
    s = sub.add_parser('score', help='score runs and write reports')
    s.add_argument('runs', nargs='+', help='run folders (or "latest"); two or more also writes a comparison')
    st = sub.add_parser('stop', help='stop what these commands left running')
    st.add_argument('--all', action='store_true', help='also stop CARLA and the bridge')
    for x in (b, loc, s, st):
        x.add_argument('--no-gui', action='store_true', help='don\'t open RViz or the report')
    a = p.parse_args()

    gui = Gui(not a.no_gui)
    try:
        {'build-maps': build_maps, 'localize': localize, 'score': score, 'stop': stop}[a.command](a, gui)
    except Failed as e:
        print(f'\n\033[1;31m✘ {e}\033[0m')
        sys.exit(1)
    except KeyboardInterrupt:
        print('\nStopped (Ctrl-C). Everything it started has been stopped.')
        sys.exit(130)
    time.sleep(0.2)


if __name__ == '__main__':
    main()
