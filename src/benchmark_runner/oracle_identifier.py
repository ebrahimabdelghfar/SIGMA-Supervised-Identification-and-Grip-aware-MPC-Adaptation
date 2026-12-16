"""Oracle stand-in for on_track_sys_id: hands the controller the plant's own tire.

Reads the effective friction the simulator applies (feedback/tire_forces), fits the
Magic Formula to the PhysX lateral curve at that friction inside the manager's
coefficient box, and submits it on sysid/update_params like the identifier does.
It also publishes the true friction on /sysid/friction at 1 Hz with zero spread.
The arm bounds what the controller can do when identification is perfect.
"""
import math
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from scipy.optimize import least_squares
from std_msgs.msg import Bool

from adaptive_controller_interfaces.msg import FrictionEstimate
from adaptive_controller_interfaces.srv import IdentifiedParam
from sim_manager_msgs.msg import TireForces

C_LAT = 14.875        # PhysX initial slope per unit rest load, k_y = 17, k_x = 2
# Plant axle stiffness as the MPC sees it: measured slope d(F_y/F_z)/d alpha
# (14.76 front, 14.51 rear, bl-clip bag) times the measured static axle load
# (1238 / 1191 N), divided by the configured static load the MPC uses (1297 / 1204 N).
BCD_AXLE = {'front': 14.09, 'rear': 14.35}
LO = np.array([4.0, 1.2, -3.0])   # B, C, E box of the manager (tire_param_min)
HI = np.array([20.0, 2.2, 1.0])
D_LO, D_HI = 0.4, 2.0
FIRST_SET_S = 45.0
SET_PERIOD_S = 30.0


def physx(alpha, mu):
    k = C_LAT * np.abs(np.tan(alpha)) / mu
    return mu * np.minimum(1.0, k - k**2 / 3 + k**3 / 27)


def magic(p, alpha, d):
    b, c, e = p
    x = b * alpha
    return d * np.sin(c * np.arctan(x - e * (x - np.arctan(x))))


def fit(mu, bcd=None):
    """Returns [B, C, D, E] matching physx() at `mu`, D clipped to the box.

    With `bcd`, B is rescaled so the axle's cornering stiffness factor BCD equals it.
    """
    # Below the box floor the shape is fitted at the floor, so D = 0.4 keeps a
    # plateau instead of a falling branch; /sysid/friction still carries the true mu.
    d = min(max(mu, D_LO), D_HI)
    alpha = np.linspace(0.0, 0.25, 200)
    target = physx(alpha, d)
    res = least_squares(lambda p: magic(p, alpha, d) - target, x0=[10.0, 1.6, 0.5],
                        bounds=(LO, HI))
    b, c, e = res.x
    if bcd is not None:
        b = min(max(bcd / (c * d), LO[0]), HI[0])
    return [float(b), float(c), float(d), float(e)]


def demo():
    for mu in (0.70, 0.50, 0.35):
        assert abs(np.prod(fit(mu, 14.35)[:3]) - 14.35) < 1e-6
        b, c, d, e = fit(mu)
        a = np.linspace(0, 0.25, 200)
        err = np.max(np.abs(magic([b, c, e], a, d) - physx(a, mu))) / mu
        assert err < 0.25, (mu, err)
        print(f'mu {mu}: B {b:.2f} C {c:.3f} D {d:.3f} E {e:.3f} BCD {b*c*d:.2f} max err {err:.3f}')


class Oracle:

    def __init__(self):
        self.node = rclpy.create_node('oracle_identifier')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.first_run = self.node.create_publisher(Bool, 'sysid/first_run', latched)
        self.first_run.publish(Bool(data=True))
        self.friction_pub = self.node.create_publisher(FrictionEstimate, '/sysid/friction', 10)
        self.client = self.node.create_client(IdentifiedParam, 'sysid/update_params')
        self.node.create_subscription(TireForces, '/sim/feedback/tire_forces', self.on_tires,
                                      qos_profile_sensor_data)
        self.mu = None
        self.t0 = time.time()
        self.next_set = FIRST_SET_S
        self.pending = None
        self.node.create_timer(1.0, self.tick)

    def on_tires(self, msg):
        if len(msg.tire_friction):
            self.mu = float(np.mean(msg.tire_friction))

    def tick(self):
        if self.mu is None:
            return
        out = FrictionEstimate()
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.mu, out.sigma_mu, out.valid = self.mu, 0.0, True
        self.friction_pub.publish(out)
        if self.pending is not None and self.pending.done():
            ack = self.pending.result().ack
            self.node.get_logger().info(f'oracle set ack={ack}')
            if ack:
                self.first_run.publish(Bool(data=False))
            self.pending = None
        if time.time() - self.t0 < self.next_set or not self.client.service_is_ready():
            return
        self.next_set += SET_PERIOD_S
        pf, pr = fit(self.mu, BCD_AXLE['front']), fit(self.mu, BCD_AXLE['rear'])
        req = IdentifiedParam.Request()
        req.param_values = pf + pr
        self.pending = self.client.call_async(req)
        self.node.get_logger().info(
            f'oracle set mu={self.mu:.4f}: front B {pf[0]:.3f} C {pf[1]:.3f} D {pf[2]:.3f} '
            f'E {pf[3]:.3f}; rear B {pr[0]:.3f}')


def main():
    rclpy.init()
    oracle = Oracle()
    try:
        rclpy.spin(oracle.node)
    except KeyboardInterrupt:
        pass
    finally:
        oracle.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    import sys
    demo() if 'demo' in sys.argv else main()
