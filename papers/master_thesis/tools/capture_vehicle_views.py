"""Renders clean views of the ADS-DV on Silverstone and records its measured dimensions.

Run with the CARLA server up and the bridge unconfigured (no hero vehicle). The script
spawns its own vehicle, takes one frame per camera in synchronous mode, restores the
world settings (no-rendering mode on) and destroys everything it spawned.
Outputs: Figures/adsdv_<view>.png and Figures/adsdv_dimensions.json.
"""
import json
import math
import queue
from pathlib import Path

import carla

OUT = Path(__file__).resolve().parents[1] / "Figures"
SPAWN = carla.Location(x=-384.40, y=234.75)      # bridge spawn point, start straight
YAW = -57.332
W, H = 1920, 1080

# view name -> (location relative to the car, rotation, horizontal fov)
VIEWS = {
    "three_quarter": (carla.Location(x=4.0, y=3.4, z=1.35), carla.Rotation(pitch=-12, yaw=-140), 55),
    "side": (carla.Location(x=0.0, y=-14.0, z=0.55), carla.Rotation(pitch=-1, yaw=90), 18),
    "top": (carla.Location(x=0.0, y=0.0, z=22.0), carla.Rotation(pitch=-90, yaw=0), 11),
    "front": (carla.Location(x=14.0, y=0.0, z=0.55), carla.Rotation(pitch=-1, yaw=180), 13),
    "chase": (carla.Location(x=-7.5, y=0.0, z=2.6), carla.Rotation(pitch=-11), 70),
}


def main():
    client = carla.Client("localhost", 2000)
    client.set_timeout(30.0)
    world = client.get_world()
    original = world.get_settings()
    settings = world.get_settings()
    settings.synchronous_mode = True
    settings.fixed_delta_seconds = 0.033
    settings.no_rendering_mode = False
    world.apply_settings(settings)
    world.set_weather(carla.WeatherParameters.ClearNoon)

    actors = []
    try:
        for _ in range(150):                    # let the level stream in after rendering is switched on
            world.tick()
        ground = world.ground_projection(carla.Location(SPAWN.x, SPAWN.y, 20.0), 60.0)
        z = ground.location.z if ground else -6.3
        bp = world.get_blueprint_library().filter("vehicle.imeche.adsdv")[0]
        car = world.spawn_actor(bp, carla.Transform(carla.Location(SPAWN.x, SPAWN.y, z + 0.3),
                                                    carla.Rotation(yaw=YAW)))
        actors.append(car)
        for _ in range(90):                     # let the suspension settle
            world.tick()

        phys = car.get_physics_control()
        wheels = [w.position for w in phys.wheels]           # world frame, cm
        to_m = lambda a, b: math.dist((a.x, a.y), (b.x, b.y)) / 100.0
        bb = car.bounding_box
        inv = car.get_transform().get_inverse_matrix()
        local = lambda p: [sum(inv[r][c] * v for c, v in enumerate((p.x / 100, p.y / 100, p.z / 100, 1.0)))
                           for r in range(3)]
        dims_local = {
            # x, y only: the physics control keeps the wheel heights from the spawn pose
            "wheels_vehicle_frame_m": [local(w)[:2] for w in wheels],    # FL, FR, RL, RR
            "bbox_center_m": [bb.location.x, bb.location.y, bb.location.z],
            "bbox_extent_m": [bb.extent.x, bb.extent.y, bb.extent.z],
            "wheel_radius_m": phys.wheels[0].radius / 100,
        }
        dims = {
            "wheelbase_m": round((to_m(wheels[0], wheels[2]) + to_m(wheels[1], wheels[3])) / 2, 4),
            "track_front_m": round(to_m(wheels[0], wheels[1]), 4),
            "track_rear_m": round(to_m(wheels[2], wheels[3]), 4),
            "length_m": round(2 * bb.extent.x, 3),
            "width_m": round(2 * bb.extent.y, 3),
            "height_m": round(2 * bb.extent.z, 3),
            "mass_kg": phys.mass,
        }
        views = {k: {"loc": [l.x, l.y, l.z], "pitch": r.pitch, "yaw": r.yaw, "fov": f}
                 for k, (l, r, f) in VIEWS.items()}
        (OUT / "adsdv_dimensions.json").write_text(json.dumps(dims | dims_local | {"views": views,
                                                                                  "image": [W, H]}, indent=2))
        print(dims)

        cam_bp = world.get_blueprint_library().find("sensor.camera.rgb")
        cam_bp.set_attribute("image_size_x", str(W))
        cam_bp.set_attribute("image_size_y", str(H))
        for name, (loc_rel, rot, fov) in VIEWS.items():
            cam_bp.set_attribute("fov", str(fov))
            cam = world.spawn_actor(cam_bp, carla.Transform(loc_rel, rot), attach_to=car)
            actors.append(cam)
            frames = queue.Queue()
            cam.listen(frames.put)
            for _ in range(12):                 # a few ticks so exposure adapts
                world.tick()
            image = None
            while not frames.empty():
                image = frames.get()
            image.save_to_disk(str(OUT / f"adsdv_{name}.png"))
            cam.stop()
            print("saved", name)
    finally:
        for a in reversed(actors):
            a.destroy()
        original.no_rendering_mode = True
        world.apply_settings(original)


if __name__ == "__main__":
    main()
