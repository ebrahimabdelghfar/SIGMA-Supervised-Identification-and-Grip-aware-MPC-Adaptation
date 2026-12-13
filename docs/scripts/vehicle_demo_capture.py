#!/usr/bin/env python3
"""Drives the ego vehicle through scripted manoeuvres in CARLA and records three cameras and wheel telemetry.

Spawns the bridge's vehicle with the physics the bridge applies (carla_interface_config.yaml), without
the bridge or the stack: the bridge must be unconfigured. The car stands and sweeps its steering, then
follows the start of the logged raceline over two plank speed bumps (full width, then left wheels only),
through a slalom, a hard stop and a second slalom at the grip limit. Ticks are
paced so the GPU idles between frames. vehicle_demo_compose.py then edits the shots together.

    python3 docs/scripts/vehicle_demo_capture.py --path ~/sigma_demo_3laps/telemetry.csv --out ~/vehicle_demo
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import carla
import numpy as np
import yaml
from PIL import Image

BRIDGE_CONFIG = Path('/home/ebrahim/Carla_ASU_Bridge/config/carla_interface_config.yaml')
AC_ONLINE = Path('/sys/class/power_supply/ADP1/online')
NON_DRIVEN_FRICTION = 0.1
WHEELS = ['FL', 'FR', 'RL', 'RR']
CAMERAS = ['free', 'side', 'wheel']
LENGTH = 56.0

# Steering sweep at standstill, in seconds of simulated time; everything after it is placed along the path
SWEEP = (3.0, 11.0)
LAUNCH = 11.5
# Metres along the path
BUMP_FULL = 45
BUMP_LEFT = 80
SLALOM = (115, 235)
LIMIT_SLALOM = (330, 450)
STOP_AT = 265
BUMP_SPEED = 8.0
CRUISE = 14.0
STOP_HOLD = 1.5
BUMP_PITCH_DEG = 4.0


def apply_physics(vehicle, cfg):
    """Applies the bridge's physics block to the vehicle, as CarlaVehicle::apply_physics does."""
    phys, trans = cfg['physics'], cfg['transmission']
    pc = vehicle.get_physics_control()
    pc.mass = phys['mass']
    pc.drag_coefficient = phys['drag_coefficient']
    if phys['override_center_of_mass']:
        pc.center_of_mass = carla.Vector3D(**phys['center_of_mass'])
    pc.max_rpm = phys['max_rpm']
    pc.moi = phys['moi']
    pc.damping_rate_full_throttle = phys['damping_rate_full_throttle']
    pc.damping_rate_zero_throttle_clutch_engaged = phys['damping_rate_zero_throttle_clutch_engaged']
    pc.damping_rate_zero_throttle_clutch_disengaged = phys['damping_rate_zero_throttle_clutch_disengaged']
    pc.torque_curve = [carla.Vector2D(a, b) for a, b in phys['torque_curve']]
    pc.steering_curve = [carla.Vector2D(a, b) for a, b in phys['steering_curve']]
    pc.use_sweep_wheel_collision = phys['use_sweep_wheel_collision']
    pc.use_gear_autobox = trans['type'] == 'automatic'
    pc.gear_switch_time = trans['gear_switch_time']
    pc.clutch_strength = trans['clutch_strength']
    pc.final_ratio = trans['final_ratio']
    pc.forward_gears = [carla.GearPhysicsControl(ratio=g['ratio'], down_ratio=g['down_ratio'], up_ratio=g['up_ratio'])
                        for g in trans['forward_gears']]
    wheels = pc.wheels
    for wheel, w in zip(wheels, phys['wheels']):
        for key in ('tire_friction', 'damping_rate', 'max_steer_angle', 'radius', 'max_brake_torque',
                    'max_handbrake_torque'):
            setattr(wheel, key, w[key])
    non_driven = {'FWD': (2, 3), 'RWD': (0, 1)}.get(cfg['drive_mode'], ())
    for i in non_driven:
        wheels[i].tire_friction = NON_DRIVEN_FRICTION
    pc.wheels = wheels
    vehicle.apply_physics_control(pc)


def load_path(path_csv):
    """Returns the logged raceline in CARLA coordinates, resampled every metre."""
    rows = list(csv.DictReader(path_csv.open()))
    xy = np.array([[float(r['x']), -float(r['y'])] for r in rows])
    keep = np.r_[True, np.hypot(*np.diff(xy, axis=0).T) > 0.05]
    xy = xy[keep]
    s = np.r_[0.0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    grid = np.arange(0.0, min(s[-1], 900.0), 1.0)
    return np.column_stack((np.interp(grid, s, xy[:, 0]), np.interp(grid, s, xy[:, 1])))


def pursuit(path, tf, lookahead, wheelbase, max_steer_rad, hint):
    """Steers toward the path point one lookahead ahead of the nearest point; returns steer in [-1, 1]."""
    p = np.array([tf.location.x, tf.location.y])
    lo = max(hint - 20, 0)
    near = lo + int(np.argmin(np.hypot(*(path[lo:hint + 60] - p).T)))
    target = path[min(near + int(lookahead), len(path) - 1)]
    yaw = math.radians(tf.rotation.yaw)
    dx, dy = target - p
    # CARLA is left-handed, so a positive local y is to the right and steers right
    local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
    alpha = math.atan2(local_y, math.hypot(dx, dy))
    delta = math.atan2(2.0 * wheelbase * math.sin(alpha), lookahead)
    return float(np.clip(delta / max_steer_rad, -1.0, 1.0)), near


class Manoeuvre:
    """Gives (throttle, steer, brake) from simulated time, speed and the metres driven along the path."""

    def __init__(self):
        self.stopped_at = None

    def __call__(self, t, v, s, steer_path):
        if t < SWEEP[0] or SWEEP[1] <= t < LAUNCH:
            return 0.0, 0.0, 1.0
        if t < SWEEP[1]:
            return 0.0, math.sin(2 * math.pi * (t - SWEEP[0]) / 4.0), 1.0
        steer = steer_path
        if SLALOM[0] <= s < SLALOM[1]:
            steer += 0.16 * math.sin(2 * math.pi * (s - SLALOM[0]) / 25.0)
        if LIMIT_SLALOM[0] <= s < LIMIT_SLALOM[1]:
            steer += 0.22 * math.sin(2 * math.pi * (s - LIMIT_SLALOM[0]) / 30.0)
        if s >= STOP_AT and (self.stopped_at is None or t - self.stopped_at < STOP_HOLD):
            if self.stopped_at is None and v < 0.3:
                self.stopped_at = t
            return 0.0, steer, 1.0
        target = BUMP_SPEED if s < BUMP_LEFT + 10 else CRUISE
        err = target - v
        return float(np.clip(0.25 * err + 0.25, 0.0, 1.0)), steer, float(np.clip(-0.3 * err, 0.0, 1.0))


def ground_z(world, x, y):
    """Returns the height of the highest surface under (x, y)."""
    hits = world.cast_ray(carla.Location(x=x, y=y, z=100.0), carla.Location(x=x, y=y, z=-100.0))
    return max(h.location.z for h in hits)


def place_bump(world, path, at, lateral):
    """Builds a speed bump from two steel planks pitched against each other, centred `lateral` metres right of the path."""
    lib = world.get_blueprint_library().find('static.prop.ironplank')
    (x0, y0), (x1, y1) = path[at], path[at + 1]
    yaw = math.atan2(y1 - y0, x1 - x0)
    half = 0.725 * math.cos(math.radians(BUMP_PITCH_DEG))
    rise = 0.725 * math.sin(math.radians(BUMP_PITCH_DEG))
    planks = []
    for side in lateral:
        for sign in (-1, 1):
            x = x0 + sign * half * math.cos(yaw) - side * math.sin(yaw)
            y = y0 + sign * half * math.sin(yaw) + side * math.cos(yaw)
            tf = carla.Transform(carla.Location(x=x, y=y, z=ground_z(world, x, y) + rise),
                                 carla.Rotation(pitch=-sign * BUMP_PITCH_DEG, yaw=math.degrees(yaw)))
            planks.append(world.spawn_actor(lib, tf))
    return planks


def look_at(eye, target):
    d = target - eye
    yaw = math.degrees(math.atan2(d.y, d.x))
    pitch = math.degrees(math.atan2(d.z, math.hypot(d.x, d.y)))
    return carla.Transform(eye, carla.Rotation(pitch=pitch, yaw=yaw))


def free_pose(t, tf):
    """Orbits the standing car during the sweep, then hangs overhead with the car pointing up the frame."""
    c = tf.location + carla.Location(z=0.4)
    if t < SWEEP[1] + 1.0:
        a = math.radians(tf.rotation.yaw) + math.pi * 0.75 + 2 * math.pi * max(t - SWEEP[0], 0.0) / 14.0
        eye = c + carla.Location(x=4.2 * math.cos(a), y=4.2 * math.sin(a), z=1.3)
        return look_at(eye, c)
    return carla.Transform(tf.location + carla.Location(z=14.0), carla.Rotation(pitch=-90.0, yaw=tf.rotation.yaw))


def side_pose(tf):
    """Holds the camera beside the car on its left, following yaw only, so body roll and pitch stay visible."""
    yaw = math.radians(tf.rotation.yaw)
    left = carla.Location(x=math.sin(yaw), y=-math.cos(yaw))
    eye = tf.location + left * 5.0 + carla.Location(z=0.55)
    return look_at(eye, tf.location + carla.Location(z=0.35))


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--path', type=Path, required=True, help='telemetry.csv of a recorded lap, for the raceline')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--max-fps', type=float, default=7.0, help='tick-rate cap; every tick renders all cameras')
    parser.add_argument('--length', type=float, default=LENGTH, help='seconds of simulated time to record')
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    args = parser.parse_args()

    cfg = yaml.safe_load(BRIDGE_CONFIG.open())
    vcfg, wcfg = cfg['vehicle'], cfg['world']
    client = carla.Client('localhost', 2000)
    client.set_timeout(60.0)
    world = client.get_world()
    if world.get_map().name.split('/')[-1] != wcfg['town']:
        world = client.load_world(wcfg['town'])
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = cfg['carla']['fixed_delta_seconds']
    settings.no_rendering_mode = False
    world.apply_settings(settings)
    dt = settings.fixed_delta_seconds

    for d in CAMERAS:
        (args.out / d).mkdir(parents=True, exist_ok=True)
    actors = []
    try:
        sp = wcfg['spawn_point_coords']
        bp = world.get_blueprint_library().find(vcfg['blueprint'])
        bp.set_attribute('role_name', 'demo')
        # The configured spawn height is far above the track, so the car is lowered onto the surface
        car = world.spawn_actor(bp, carla.Transform(carla.Location(x=sp['x'], y=sp['y'],
                                                                   z=ground_z(world, sp['x'], sp['y']) + 0.5),
                                                    carla.Rotation(roll=sp['roll'], pitch=sp['pitch'], yaw=sp['yaw'])))
        actors.append(car)
        apply_physics(car, vcfg)
        world.tick()

        pc = car.get_physics_control()
        inv = car.get_transform().get_inverse_matrix()
        wheel_local = [np.array(inv) @ np.array([w.position.x / 100, w.position.y / 100, w.position.z / 100, 1.0])
                       for w in pc.wheels]
        wheelbase = float(abs(wheel_local[0][0] - wheel_local[2][0]))
        track = float(abs(wheel_local[0][1] - wheel_local[1][1]))
        max_steer = math.radians(pc.wheels[0].max_steer_angle)

        cam_bp = world.get_blueprint_library().find('sensor.camera.rgb')
        for key, value in (('image_size_x', args.width), ('image_size_y', args.height), ('fov', 70),
                           ('motion_blur_intensity', 0.2)):
            cam_bp.set_attribute(key, str(value))
        fl = wheel_local[0]
        # Inboard of the front-left wheel, looking out along the wishbones to the upright
        wheel_eye = carla.Location(x=fl[0] + 0.9, y=fl[1] * 0.2, z=fl[2] + 0.02)
        wheel_pose = look_at(wheel_eye, carla.Location(x=fl[0], y=fl[1] * 0.7, z=fl[2]))
        # The free camera moves with the car over static ground, which motion blur would smear
        still_bp = world.get_blueprint_library().find('sensor.camera.rgb')
        for key, value in (('image_size_x', args.width), ('image_size_y', args.height), ('fov', 70),
                           ('motion_blur_intensity', 0.0)):
            still_bp.set_attribute(key, str(value))
        cams = {'free': world.spawn_actor(still_bp, free_pose(0.0, car.get_transform())),
                'side': world.spawn_actor(cam_bp, side_pose(car.get_transform())),
                'wheel': world.spawn_actor(cam_bp, wheel_pose, attach_to=car,
                                           attachment_type=carla.AttachmentType.Rigid)}
        actors += cams.values()
        images = {k: {} for k in cams}
        for k, cam in cams.items():
            cam.listen(lambda img, k=k: images[k].__setitem__(img.frame, img))

        path = load_path(args.path)
        actors += place_bump(world, path, BUMP_FULL, (-0.585, 0.585))
        actors += place_bump(world, path, BUMP_LEFT, (-track / 2,))
        drive = Manoeuvre()
        rows, hint, n = [], 0, 0
        while n * dt < args.length:
            pace = time.time() + 1.0 / (args.max_fps / 2 if AC_ONLINE.exists() and AC_ONLINE.read_text().strip() != '1'
                                        else args.max_fps)
            t = n * dt
            tf = car.get_transform()
            v = car.get_velocity().length()
            steer_path, hint = pursuit(path, tf, max(6.0, 0.9 * v), wheelbase, max_steer, hint)
            throttle, steer, brake = drive(t, v, hint, steer_path)
            car.apply_control(carla.VehicleControl(throttle=throttle, steer=float(np.clip(steer, -1, 1)), brake=brake))
            cams['free'].set_transform(free_pose(t, tf))
            cams['side'].set_transform(side_pose(tf))
            frame = world.tick()

            deadline = time.time() + 10.0
            while not all(frame in images[k] for k in cams) and time.time() < deadline:
                time.sleep(0.002)
            for k in cams:
                img = images[k].pop(frame, None)
                images[k].clear()
                if img is not None:
                    bgra = np.frombuffer(img.raw_data, np.uint8).reshape(args.height, args.width, 4)
                    Image.fromarray(bgra[:, :, 2::-1]).save(args.out / k / f'{n:06d}.jpg', quality=93)

            tel = car.get_telemetry_data()
            tf = car.get_transform()
            acc, ang = car.get_acceleration(), car.get_angular_velocity()
            yaw = math.radians(tf.rotation.yaw)
            row = {'frame': n, 't': round(t, 4), 's': hint, 'v': v, 'throttle': throttle, 'brake': brake, 'steer_cmd': steer,
                   'steer_fl_deg': car.get_wheel_steer_angle(carla.VehicleWheelLocation.FL_Wheel),
                   'steer_fr_deg': car.get_wheel_steer_angle(carla.VehicleWheelLocation.FR_Wheel),
                   'roll_deg': tf.rotation.roll, 'pitch_deg': tf.rotation.pitch, 'yaw_rate_dps': ang.z,
                   'ax': math.cos(yaw) * acc.x + math.sin(yaw) * acc.y,
                   'ay': -math.sin(yaw) * acc.x + math.cos(yaw) * acc.y,
                   'x': tf.location.x, 'y': tf.location.y}
            for name, w in zip(WHEELS, tel.wheels):
                row.update({f'{name}_load': w.tire_load, f'{name}_lat': w.lat_force, f'{name}_long': w.long_force,
                            f'{name}_lat_slip': w.lat_slip, f'{name}_long_slip': w.long_slip,
                            f'{name}_mu': w.tire_friction})
            rows.append(row)
            n += 1
            if n % 30 == 0:
                print(f'\r{n} ticks ({t:.0f} of {args.length:.0f} s)  v {v:4.1f} m/s', end='', flush=True)
            time.sleep(max(0.0, pace - time.time()))

        with (args.out / 'telemetry.csv').open('w', newline='') as fh:
            out = csv.DictWriter(fh, list(rows[0]))
            out.writeheader()
            out.writerows(rows)
        spec = {'dt': dt, 'count': n, 'blueprint': vcfg['blueprint'], 'mass_kg': pc.mass,
                'drive_mode': vcfg['drive_mode'], 'wheelbase_m': wheelbase, 'track_m': track,
                'max_steer_deg': pc.wheels[0].max_steer_angle, 'wheel_radius_cm': pc.wheels[0].radius,
                'peak_motor_torque_nm': max(b for _, b in vcfg['physics']['torque_curve']),
                'final_ratio': vcfg['transmission']['final_ratio'], 'drag_coefficient': pc.drag_coefficient,
                'brake_torque_front_nm': pc.wheels[0].max_brake_torque,
                'brake_torque_rear_nm': pc.wheels[2].max_brake_torque,
                'timeline': {'sweep': SWEEP, 'launch': LAUNCH, 'bump_full': BUMP_FULL, 'bump_left': BUMP_LEFT,
                             'slalom': SLALOM, 'stop_at': STOP_AT, 'limit_slalom': LIMIT_SLALOM}}
        (args.out / 'meta.json').write_text(json.dumps(spec, indent=2))
        print(f'\n{n} ticks in {args.out}')
    finally:
        for a in actors:
            if isinstance(a, carla.Sensor):
                a.stop()
        client.apply_batch_sync([carla.command.DestroyActor(a.id) for a in actors])
        world.apply_settings(original)


if __name__ == '__main__':
    main()
