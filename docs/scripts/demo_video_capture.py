#!/usr/bin/env python3
"""Captures the README demo video of the stack in CARLA without rendering during the live run.

`record` runs beside the stack (for example during `make run_benchmark_scenarios`). It starts
CARLA's own recorder and logs the stack's telemetry once per simulator tick, and it attaches no
camera, so the simulator keeps its tick rate. Stop it with Ctrl-C after the run.

`render` runs afterwards with the CARLA server up and the bridge unconfigured. It replays the
recording in synchronous mode with a chase camera on the ego and saves one JPEG per tick.
demo_video_compose.py then draws the overlay. Source the workspace and the bridge overlay first.

    python3 docs/scripts/demo_video_capture.py record --out ~/sigma_demo
    python3 docs/scripts/demo_video_capture.py render --out ~/sigma_demo
"""
import argparse
import csv
import json
import re
import signal
import sys
import threading
import time
from pathlib import Path

import carla
import numpy as np
from PIL import Image

FIELDS = ['carla_frame', 'sim_t', 'x', 'y', 'yaw_deg', 'state', 'v', 'v_cmd', 'steer', 'e_y',
          'solve_ms', 'mu_hat', 'sigma_mu', 'mu_valid', 'mu_plant']
ROS_FIELDS = FIELDS[5:]


def find_hero(world):
    for actor in world.get_actors().filter('vehicle.*'):
        if actor.attributes.get('role_name') == 'hero':
            return actor
    return None


def start_ros():
    import rclpy
    from ackermann_msgs.msg import AckermannDriveStamped
    from adaptive_controller_interfaces.msg import FrictionEstimate
    from nav_msgs.msg import Odometry
    from rclpy.executors import ExternalShutdownException
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sim_manager_msgs.msg import TireForces
    from std_msgs.msg import Float64, String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('demo_video_recorder')
    latest = {k: '' for k in ROS_FIELDS}

    def friction(m):
        latest['mu_valid'] = int(m.valid)
        if m.valid:
            latest.update(mu_hat=m.mu, sigma_mu=m.sigma_mu)

    def put(**kw):
        latest.update(kw)

    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, 'manager/state', lambda m: put(state=m.data), 10)
    node.create_subscription(Float64, 'manager/debug/lateral_error', lambda m: put(e_y=m.data), 10)
    node.create_subscription(Float64, '/mpc/debug/solve_time_ms', lambda m: put(solve_ms=m.data), 10)
    node.create_subscription(Odometry, '/odom', lambda m: put(v=m.twist.twist.linear.x),
                             qos_profile_sensor_data)
    node.create_subscription(AckermannDriveStamped, '/drive',
                             lambda m: put(steer=m.drive.steering_angle, v_cmd=m.drive.speed), 10)
    node.create_subscription(FrictionEstimate, 'sysid/friction', friction, latched)
    node.create_subscription(TireForces, '/sim/feedback/tire_forces',
                             lambda m: put(mu_plant=float(np.mean(m.tire_friction))),
                             qos_profile_sensor_data)

    def spin():
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    threading.Thread(target=spin, daemon=True).start()
    return rclpy, latest


def record(args, client):
    rclpy, latest = start_ros()
    world = client.get_world()
    args.out.mkdir(parents=True, exist_ok=True)
    print('waiting for the ego to spawn', flush=True)
    while find_hero(world) is None:
        time.sleep(0.5)
    # Replay time 0 is the moment the recorder starts, so telemetry time counts from there too
    client.start_recorder(str((args.out / 'carla_recording.log').resolve()), True)
    t0 = world.get_snapshot().timestamp.elapsed_seconds
    lock = threading.Lock()
    fh = (args.out / 'telemetry.csv').open('w', newline='')
    out = csv.DictWriter(fh, FIELDS)
    out.writeheader()
    hero = {'actor': None}
    rows = {'n': 0}

    def on_tick(snapshot):
        actor = hero['actor']
        tf = snapshot.find(actor.id).get_transform() if actor and snapshot.has_actor(actor.id) else None
        if tf is None:
            return
        row = dict(latest, carla_frame=snapshot.frame,
                   sim_t=f'{snapshot.timestamp.elapsed_seconds - t0:.4f}',
                   x=f'{tf.location.x:.3f}', y=f'{-tf.location.y:.3f}', yaw_deg=f'{-tf.rotation.yaw:.2f}')
        with lock:
            out.writerow(row)
            rows['n'] += 1

    callback = world.on_tick(on_tick)
    meta = {'fixed_delta_seconds': None, 'hero_type': None}
    try:
        while True:
            actor = find_hero(world)
            if actor is not None and hero['actor'] is None:
                meta['hero_type'] = actor.type_id
                meta['fixed_delta_seconds'] = world.get_settings().fixed_delta_seconds
            hero['actor'] = actor
            print(f'\r{rows["n"]} telemetry rows', end='', flush=True)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    finally:
        world.remove_on_tick(callback)
        client.stop_recorder()
        with lock:
            fh.close()
        (args.out / 'meta.json').write_text(json.dumps(meta, indent=2))
        if rclpy.ok():
            rclpy.shutdown()
        print(f'\nrecording and {rows["n"]} telemetry rows in {args.out}')


def require_idle_bridge():
    """Exits unless the bridge answers and sits unconfigured, so the replay never drives its ego."""
    import rclpy
    import rclpy.executors
    from rclpy.signals import SignalHandlerOptions
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'benchmark_runner'))
    from sim_control import BridgeLifecycle

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('demo_video_render')
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        bridge = BridgeLifecycle(node)
        bridge.require_running()
        state = bridge.state_name()
    finally:
        executor.shutdown()
        spin.join(timeout=2.0)
        node.destroy_node()
        rclpy.shutdown()
    if state != 'unconfigured':
        sys.exit(f'bridge is {state}: deactivate and clean it up before replaying')
    print('bridge is unconfigured', flush=True)


def render(args, client):
    require_idle_bridge()
    meta = json.loads((args.out / 'meta.json').read_text())
    dt = meta['fixed_delta_seconds'] or 0.033
    frames_dir = args.out / 'frames'
    frames_dir.mkdir(exist_ok=True)
    log = str((args.out / 'carla_recording.log').resolve())
    recorded_map = re.search(r'Map: (\S+)', client.show_recorder_file_info(log, False)).group(1)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != recorded_map:
        world = client.load_world(recorded_map)
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = dt
    world.apply_settings(settings)
    camera = None
    before = {a.id for a in world.get_actors()}
    pose_path = args.out / 'frames.csv'
    # A resumed render continues after the last frame whose pose was written
    n = sum(1 for _ in pose_path.open()) - 1 if args.resume and pose_path.exists() else 0
    try:
        info = client.replay_file(log, args.start + n * dt, 0.0, 0, False)
        # Without this the replayer moves the ego two recorded ticks per world tick on these logs
        client.set_replayer_time_factor(args.time_factor)
        print(info.splitlines()[0] if info else 'replay started')
        world.tick()
        world.tick()
        spawned = [a for a in world.get_actors().filter(meta['hero_type']) if a.id not in before]
        hero = next((a for a in spawned if a.attributes.get('role_name') == 'hero'), spawned[0])
        bp = world.get_blueprint_library().find('sensor.camera.rgb')
        for key, value in (('image_size_x', args.width), ('image_size_y', args.height), ('fov', args.fov),
                           ('motion_blur_intensity', 0.3), ('sensor_tick', 0.0)):
            bp.set_attribute(key, str(value))
        mount = carla.Transform(carla.Location(x=-args.back, z=args.up), carla.Rotation(pitch=-args.pitch))
        camera = world.spawn_actor(bp, mount, attach_to=hero,
                                   attachment_type=carla.AttachmentType.Rigid)
        images = []
        camera.listen(images.append)
        if args.duration > 0:
            length = args.duration
        else:
            info = client.show_recorder_file_info(log, False)
            length = float(re.search(r'Duration: ([0-9.]+)', info).group(1)) - args.start
        poses = pose_path.open('a' if n else 'w', newline='', buffering=1)
        pose_out = csv.writer(poses)
        if not n:
            pose_out.writerow(['frame', 'x', 'y'])
        while n * dt < length:
            # Paced ticks let the GPU idle between frames, since sync mode renders only on a tick
            pace = time.time() + 1.0 / args.max_fps
            frame = world.tick()
            deadline = time.time() + 5.0
            while not any(img.frame == frame for img in images) and time.time() < deadline:
                time.sleep(0.002)
            img = next((i for i in images if i.frame == frame), None)
            images.clear()
            if img is None:
                continue
            bgra = np.frombuffer(img.raw_data, np.uint8).reshape(args.height, args.width, 4)
            Image.fromarray(bgra[:, :, 2::-1]).save(frames_dir / f'{n:06d}.jpg', quality=93)
            # The overlay is matched to telemetry by this pose, since replay time drifts from sim time
            loc = hero.get_transform().location
            pose_out.writerow([n, f'{loc.x:.3f}', f'{-loc.y:.3f}'])
            if loc.distance(camera.get_transform().location) > 2 * args.back:
                print(f'\nwarning: camera left the ego at frame {n}', flush=True)
            n += 1
            time.sleep(max(0.0, pace - time.time()))
            if n % 30 == 0:
                print(f'\r{n} frames ({n * dt:.0f} of {length:.0f} s)', end='', flush=True)
        poses.close()
        (args.out / 'frames.json').write_text(json.dumps({'dt': dt, 'start': args.start, 'count': n}))
        print(f'\n{n} frames in {frames_dir}')
    finally:
        if camera is not None:
            camera.stop()
            camera.destroy()
        client.stop_replayer(False)
        # The replayer leaves its actors in the world after it stops
        for actor in world.get_actors().filter('vehicle.*'):
            if actor.id not in before:
                actor.destroy()
        world.apply_settings(original)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('mode', choices=['record', 'render'])
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--host', default='localhost')
    parser.add_argument('--port', type=int, default=2000)
    parser.add_argument('--start', type=float, default=0.0, help='render: replay start, s into the recording')
    parser.add_argument('--duration', type=float, default=0.0, help='render: seconds to replay, 0 for all')
    parser.add_argument('--resume', action='store_true', help='render: continue after the last saved frame')
    parser.add_argument('--max-fps', type=float, default=22.0, help='render: tick-rate cap, to bound power draw')
    parser.add_argument('--time-factor', type=float, default=0.5, help='render: replayer speed')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--fov', type=float, default=80.0)
    parser.add_argument('--back', type=float, default=4.8, help='camera distance behind the ego, m')
    parser.add_argument('--up', type=float, default=1.7, help='camera height above the ego origin, m')
    parser.add_argument('--pitch', type=float, default=6.0, help='camera downward pitch, deg')
    args = parser.parse_args()
    # A shell starts background jobs with SIGINT ignored, so both stop signals are re-armed here
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    client = carla.Client(args.host, args.port)
    client.set_timeout(30.0)
    (record if args.mode == 'record' else render)(args, client)


if __name__ == '__main__':
    main()
