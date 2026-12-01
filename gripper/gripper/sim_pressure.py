#!/usr/bin/env python3
"""
Sensor geometry (upside-down equilateral triangle, viewed from below):

     B
    (180°)
      |
      O
     / \
    C   A
 (300°)(60°)

  All three cups are SENSOR_RADIUS metres from the gripper TF origin,
  equally spaced at 120° with the flat edge at the top (C pointing down).
  
  
  The angles are measured in the gripper frame's x-y plane (same as air_functions.py),
  so the cups move and tilt with the gripper: p_cup = t + R * (r cos(phi), r sin(phi), 0).
  Use gripper_frame:=gripper_scups_link so that plane is the plane of the cups.


Usage
-----
  # 1. Set apple position as node parameters, then run:
  ros2 run fake_pressure fake_pressure_node.py \\
      --ros-args \\
      -p gripper_frame:=gripper_scups_link \\
      -p world_frame:=world \\
      -p apple_x:=0.5 \\
      -p apple_y:=0.0 \\
      -p apple_z:=0.3

  # 2. Trigger publishing from a second terminal:
  ros2 service call /fake_pressure/start std_srvs/srv/Trigger {}
"""

import math
import random

import rclpy
from rclpy.node import Node
from rclpy.duration import Duration

from std_msgs.msg import Int16MultiArray, MultiArrayDimension, MultiArrayLayout
from std_srvs.srv import Trigger, SetBool

from tf2_ros import (Buffer,TransformListener,LookupException,ExtrapolationException,ConnectivityException)

_rng_a = random.Random(11)
_rng_b = random.Random(22)
_rng_c = random.Random(33)

def compute_pressure(dist_to_surface: float,
                     approach_radius: float,
                     contact_depth_scale: float,
                     pressure_far: float,
                     pressure_contact: float,
                     noise_amplitude: float,
                     rng: random.Random) -> int:
    """
    Return a simulated pressure (mmHg) as int16 for a single sensor given its
    signed distance to the apple surface (negative = penetrating).

    Pressure curve
    ──────────────
    idle  (d ≥ approach_radius) : pressure_far
    approach (0 < d < approach_r): cubic ease-in toward pressure_contact
    contact onset (d = 0)        : ~90 % drop (clamped)
    deep contact (d < 0)         : exponential saturation → pressure_contact
    """
    raw = pressure_noise_free(dist_to_surface, approach_radius, contact_depth_scale,
                              pressure_far, pressure_contact)

    noisy = raw + rng.gauss(0.0, noise_amplitude)
    noisy = max(pressure_contact, min(pressure_far, noisy))

    return int(round(noisy))


def pressure_noise_free(dist_to_surface: float,
                        approach_radius: float,
                        contact_depth_scale: float,
                        pressure_far: float,
                        pressure_contact: float) -> float:
    """Pressure curve of compute_pressure() without noise (see its docstring)."""
    pressure_range = pressure_far - pressure_contact
    contact_depth  = max(0.0, -dist_to_surface)
    in_contact     = dist_to_surface <= 0.0

    if not in_contact:
        if dist_to_surface >= approach_radius:
            drop_fraction = 0.0
        else:
            t = dist_to_surface / approach_radius   # 1 at edge, 0 at surface
            drop_fraction = (1.0 - t) ** 3
    else:
        k = math.log(9.0) / contact_depth_scale
        drop_fraction = 1.0 - math.exp(-k * contact_depth)
        drop_fraction = max(0.9, min(1.0, drop_fraction))
        if contact_depth == 0.0:
            drop_fraction = 0.90

    raw = pressure_far - pressure_range * drop_fraction
    return max(pressure_contact, min(pressure_far, raw))


def rotate_by_quaternion(q, v):
    """Rotate vector v = (x, y, z) by the unit quaternion q = (x, y, z, w)."""
    qx, qy, qz, qw = q
    vx, vy, vz = v
    # v' = v + 2 * q_vec x (q_vec x v + w * v)
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (vx + qw * tx + (qy * tz - qz * ty),
            vy + qw * ty + (qz * tx - qx * tz),
            vz + qw * tz + (qx * ty - qy * tx))


class FakePressureNode(Node):
    """
    Waits for a /fake_pressure/start service call, then publishes
    [pressure_a, pressure_b, pressure_c, tof_mm] at 10 Hz on
    MicroROS/sensor_data until the node is killed.
    """

    def __init__(self):
        super().__init__('fake_pressure_node')

        self.declare_parameter('gripper_frame',       'gripper_scups_link')
        self.declare_parameter('world_frame',         'amiga__base')
        self.declare_parameter('apple_x',             0.5)
        self.declare_parameter('apple_y',             0.0)
        self.declare_parameter('apple_z',             0.3)
        self.declare_parameter('apple_radius',        0.04)    # 80 mm
        self.declare_parameter('sensor_radius',       0.032)    # 20 cm triangle
        self.declare_parameter('approach_radius',     0.005)   # 5 mm sigmoid trigger
        self.declare_parameter('contact_depth_scale', 0.015)
        self.declare_parameter('noise_amplitude',     2.0)
        self.declare_parameter('pressure_far',        1000.0)
        self.declare_parameter('pressure_contact',    223.0)
        self.declare_parameter('publish_rate_hz',     100.0)
        self.declare_parameter('seal_pressure',         600.0)  # [hPa] match ENGAGEMENT_THRESHOLD
        self.declare_parameter('seal_release_distance', 0.0)    # [m] e.g. 0.01 threshold for disengagement

        self._sealed    = [False, False, False]   # per cup A, B, C
        self._apple_key = None                    # apple params the seals belong to

        self._tf_buffer   = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self._pub = self.create_publisher(Int16MultiArray,'microROS/sensor_data',10)

        self._running = False
        self._timer   = None
        self._srv = self.create_service(Trigger,'fake_pressure/start',self._handle_start)

        self.valve_srv = self.create_service(SetBool, 'microROS/toggle_valve', self.valve_cb)
        self.actuation_srv = self.create_service(SetBool, 'microROS/actuate_odrive', self.actuation_cb)

        self.get_logger().info(
            'fake_pressure_node ready.\n'
            '  Call  ros2 service call /fake_pressure/start std_srvs/srv/Trigger {}\n'
            '  to begin publishing on MicroROS/sensor_data at '
            f'{self.get_parameter("publish_rate_hz").value} Hz.'
        )

    def _handle_start(self, _request, response):
        self._sealed = [False, False, False]      # new grasp: no cup sealed
        if self._running:
            response.success = True
            response.message = 'Already publishing — no change.'
            return response

        rate = self.get_parameter('publish_rate_hz').value
        self._timer   = self.create_timer(1.0 / rate, self._publish)
        self._running = True

        apple_x = self.get_parameter('apple_x').value
        apple_y = self.get_parameter('apple_y').value
        apple_z = self.get_parameter('apple_z').value
        r = self.get_parameter('apple_radius').value

        response.success = True
        response.message = (
            f'Publishing started at {rate} Hz.  '
            f'Apple centre ({apple_x}, {apple_y}, {apple_z})  '
            f'radius {r*1000:.0f} mm.'
        )
        self.get_logger().info(response.message)
        return response

    def valve_cb(self, request, response):
        # Implementation for valve control
        response.success = True
        response.message = "Valve toggled."
        return response

    def actuation_cb(self, request, response):
        # Implementation for actuation control
        response.success = True
        response.message = "Actuation requested."
        return response

    def _publish(self):
        gripper_frame       = self.get_parameter('gripper_frame').value
        world_frame         = self.get_parameter('world_frame').value
        apple_x             = self.get_parameter('apple_x').value
        apple_y             = self.get_parameter('apple_y').value
        apple_z             = self.get_parameter('apple_z').value
        apple_radius        = self.get_parameter('apple_radius').value
        sensor_radius       = self.get_parameter('sensor_radius').value
        approach_radius     = self.get_parameter('approach_radius').value
        contact_depth_scale = self.get_parameter('contact_depth_scale').value
        noise_amplitude     = self.get_parameter('noise_amplitude').value
        pressure_far        = self.get_parameter('pressure_far').value
        pressure_contact    = self.get_parameter('pressure_contact').value
        seal_pressure       = self.get_parameter('seal_pressure').value
        seal_release        = self.get_parameter('seal_release_distance').value

        # Moving the apple starts a new contact: drop any seals on the old one
        apple_key = (apple_x, apple_y, apple_z, apple_radius)
        if apple_key != self._apple_key:
            self._sealed = [False, False, False]
            self._apple_key = apple_key

        try:
            tf = self._tf_buffer.lookup_transform(
                world_frame,
                gripper_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except (LookupException, ExtrapolationException, ConnectivityException) as exc:
            self.get_logger().warn(
                f'TF lookup failed: {exc}',
                throttle_duration_sec=2.0,
            )
            return

        gx = tf.transform.translation.x
        gy = tf.transform.translation.y
        gz = tf.transform.translation.z
        rot = tf.transform.rotation
        q = (rot.x, rot.y, rot.z, rot.w)

        # ── Time of flight (gripper centre → apple centre, in mm) ─────────
        dx = gx - apple_x
        dy = gy - apple_y
        dz = gz - apple_z
        tof_m  = math.sqrt(dx*dx + dy*dy + dz*dz)
        tof_mm = int(round(tof_m * 1000.0))

        angles_deg = [60.0, 180.0, 300.0]   # a:60, b:180, c:300 from the gripper +X axis
        sensor_names = ['a', 'b', 'c']
        rngs         = [_rng_a, _rng_b, _rng_c]
        pressures    = []
        dists        = []

        for i, (angle_deg, name, rng) in enumerate(zip(angles_deg, sensor_names, rngs)):
            angle_rad = math.radians(angle_deg)
            # Cup offset in the gripper frame (cup plane z = 0), rotated into the world frame
            ox, oy, oz = rotate_by_quaternion(
                q, (sensor_radius * math.cos(angle_rad), sensor_radius * math.sin(angle_rad), 0.0))
            sx = gx + ox
            sy = gy + oy
            sz = gz + oz

            # Distance from this sensor to the apple centre
            ddx = sx - apple_x
            ddy = sy - apple_y
            ddz = sz - apple_z
            dist_to_centre  = math.sqrt(ddx*ddx + ddy*ddy + ddz*ddz)
            dist_to_surface = dist_to_centre - apple_radius

            # Only disengage based on a distance threshold, otherwise maintain engaged pressure
            if seal_release > 0.0:
                if self._sealed[i] and dist_to_surface > seal_release:
                    self._sealed[i] = False
                    self.get_logger().info(f'Cup {name.upper()} seal released '
                                           f'({dist_to_surface * 1000:.1f} mm from the apple)')
                elif not self._sealed[i] and pressure_noise_free(
                        dist_to_surface, approach_radius, contact_depth_scale,
                        pressure_far, pressure_contact) < seal_pressure:
                    self._sealed[i] = True
                    self.get_logger().info(f'Cup {name.upper()} sealed '
                                           f'({dist_to_surface * 1000:.1f} mm from the apple)')
            else:
                self._sealed[i] = False

            # A sealed cup reads full vacuum: as if touching, or lower if pressed in further
            d_eff = min(dist_to_surface, 0.0) if self._sealed[i] else dist_to_surface
            p = compute_pressure(d_eff,approach_radius,contact_depth_scale,pressure_far,pressure_contact,noise_amplitude,rng)
            pressures.append(p)
            dists.append(dist_to_surface)

        # Layout: [pressure_a, pressure_b, pressure_c, tof_mm]
        msg = Int16MultiArray()
        msg.layout = MultiArrayLayout()
        msg.layout.dim = [
            MultiArrayDimension(
                label='sensor_data',
                size=4,
                stride=4,
            )
        ]
        msg.layout.data_offset = 0
        msg.data = [pressures[0], pressures[1], pressures[2], tof_mm]
 
        self._pub.publish(msg)
 
        # '*' = sealed, (d) = cup distance to the apple surface [mm], negative = pressed in
        cups = '  '.join(f'p{n}={p:4d}{"*" if s else " "}({d * 1000:+6.1f})'
                         for n, p, s, d in zip(sensor_names, pressures, self._sealed, dists))
        self.get_logger().info(f'[{cups}  tof={tof_mm:5d} mm]', throttle_duration_sec=0.5)
 
def main(args=None):
    rclpy.init(args=args)
    node = FakePressureNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
 
 
if __name__ == '__main__':
    main()