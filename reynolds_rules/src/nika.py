#!/usr/bin/env python3
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from geometry_msgs.msg import Twist, Vector3Stamped
from nav_msgs.msg import Odometry


class ReynoldsNode(Node):
    def __init__(self):
        super().__init__('reynolds_node')
        defaults = {
            'num_robots': 6,
            'rate': 20.0,
            'neighbor_radius': 3.0,
            'fov_deg': 360.0,
            'separation_dist': 1.0,
            'w_sep': 1.5,
            'w_ali': 1.0,
            'w_coh': 1.0,
            'max_speed': 0.5,
            'max_accel': 0.5,
            'init_speed': 0.2,
            'duration': 0.0,
        }
        desc = ParameterDescriptor(dynamic_typing=True)
        for name, value in defaults.items():
            self.declare_parameter(name, value, desc)

        self.n = int(self.pf('num_robots'))
        self.pos = np.zeros((self.n, 2))
        self.yaw = np.zeros(self.n)
        self.vel = np.zeros((self.n, 2))
        self.have_odom = [False] * self.n
        self.started = False

        self.cmd_pubs = []
        self.acc_pubs = []
        for i in range(self.n):
            self.create_subscription(
                Odometry, f'robot_{i}/odom',
                lambda msg, i=i: self.odom_cb(i, msg), 10)
            self.cmd_pubs.append(
                self.create_publisher(Twist, f'robot_{i}/cmd_vel', 10))
            self.acc_pubs.append({
                name: self.create_publisher(
                    Vector3Stamped, f'robot_{i}/acc_{name}', 10)
                for name in ('sep', 'ali', 'coh', 'total')})

        self.create_timer(1.0 / self.pf('rate'), self.step)
        self.get_logger().info(f'Reynolds node started with {self.n} robots')

    def pf(self, name):
        return float(self.get_parameter(name).value)

    def odom_cb(self, i, msg):
        self.pos[i] = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        self.yaw[i] = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.have_odom[i] = True

    def publish_acc(self, i, stamp, name, a):
        m = Vector3Stamped()
        m.header.stamp = stamp
        m.vector.x = float(a[0])
        m.vector.y = float(a[1])
        self.acc_pubs[i][name].publish(m)

    def step(self):
        if not all(self.have_odom):
            return

        dt = 1.0 / self.pf('rate')
        radius = self.pf('neighbor_radius')
        fov = self.pf('fov_deg')
        d_sep = self.pf('separation_dist')
        w_sep = self.pf('w_sep')
        w_ali = self.pf('w_ali')
        w_coh = self.pf('w_coh')
        v_max = self.pf('max_speed')
        a_max = self.pf('max_accel')

        if not self.started:
            ang = np.random.uniform(0.0, 2.0 * np.pi) + np.random.normal(0.0, 0.3, self.n)
            self.vel = self.pf('init_speed') * np.column_stack(
                (np.cos(ang), np.sin(ang)))
            self.started = True

        pos = self.pos.copy()
        vel = self.vel.copy()
        new_vel = np.zeros_like(vel)
        stamp = self.get_clock().now().to_msg()

        for i in range(self.n):
            diff = pos - pos[i]
            dist = np.linalg.norm(diff, axis=1)
            mask = (dist < radius) & (dist > 1e-6)

            speed = np.linalg.norm(vel[i])
            if fov < 360.0 and speed > 1e-3:
                heading = vel[i] / speed
                cos_ang = (diff @ heading) / np.maximum(dist, 1e-6)
                mask &= cos_ang >= math.cos(math.radians(fov / 2.0))

            a_sep = np.zeros(2)
            a_ali = np.zeros(2)
            a_coh = np.zeros(2)
            if mask.any():
                for j in np.where(mask & (dist < d_sep))[0]:
                    a_sep -= diff[j] / dist[j] * (d_sep - dist[j]) / d_sep
                a_ali = vel[mask].mean(axis=0) - vel[i]
                a_coh = pos[mask].mean(axis=0) - pos[i]

            a_sep = w_sep * a_sep
            a_ali = w_ali * a_ali
            a_coh = w_coh * a_coh
            a_tot = a_sep + a_ali + a_coh
            a_norm = np.linalg.norm(a_tot)
            if a_norm > a_max:
                a_tot = a_tot / a_norm * a_max

            v = vel[i] + a_tot * dt
            v_norm = np.linalg.norm(v)
            if v_norm > v_max:
                v = v / v_norm * v_max
            new_vel[i] = v

            self.publish_acc(i, stamp, 'sep', a_sep)
            self.publish_acc(i, stamp, 'ali', a_ali)
            self.publish_acc(i, stamp, 'coh', a_coh)
            self.publish_acc(i, stamp, 'total', a_tot)

        self.vel = new_vel
        for i in range(self.n):
            c = math.cos(self.yaw[i])
            s = math.sin(self.yaw[i])
            vx, vy = new_vel[i]
            cmd = Twist()
            cmd.linear.x = float(c * vx + s * vy)
            cmd.linear.y = float(-s * vx + c * vy)
            self.cmd_pubs[i].publish(cmd)


def main():
    rclpy.init()
    node = ReynoldsNode()
    dur = node.pf('duration')
    end = time.time() + dur if dur > 0 else None
    try:
        while rclpy.ok() and (end is None or time.time() < end):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
