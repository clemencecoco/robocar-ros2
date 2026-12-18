#!/usr/bin/env python3
"""Replay a scripted detector timeline through core.Arbiter and plot /cmd_vel.

This is a scripted scenario, not data from the robot. Message rates and values
copy the team's detector nodes:
  constant_speed.py        0.7 m/s at 20 Hz
  color_detection_final.py blue -> 0.17 m/s, republished at 3 Hz while visible
  lidar_detection_final.py 0.5 m/s, yaw slewed at 4 rad/s^2 toward its target,
                           republished at 20 Hz for a 2.5 s hold
  stopsign_detection_node  zero Twist on each detection

Usage: python3 scripts/scenario.py [out.png]
"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'unified_arbiter'))

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from unified_arbiter.core import Arbiter, Twist2D

DT = 0.05
T_END = 13.0
BLUE_SEEN = (1.0, 2.0)
OBSTACLE_AT = 4.5     # nearest return 1.0 m, right of center
LIDAR_HOLD = 2.5
STOP_SEEN = (8.5, 9.0)

# Categorical slots 1-4 of the reference palette, fixed order
COLORS = {'base': '#2a78d6', 'color': '#eb6834', 'lidar': '#1baf7a', 'stop_sign': '#eda100'}
LABELS = {'base': 'base', 'color': 'color (blue)', 'lidar': 'LiDAR avoid', 'stop_sign': 'stop sign'}


def run():
    arb = Arbiter()
    yaw_target = 0.6 + 0.5 * (2.0 - 0.6)  # proximity 0.5 at 1.0 m of a 2.0 m threshold
    yaw = 0.0
    next_color = 0.0
    log = []
    for i in range(int(T_END / DT) + 1):
        t = i * DT
        arb.update_base(Twist2D(0.7, 0.0), t)
        if BLUE_SEEN[0] <= t < BLUE_SEEN[1] and t >= next_color - 1e-9:
            arb.update('color', Twist2D(0.17, 0.0), t)
            next_color = t + 1.0 / 3.0
        if OBSTACLE_AT <= t < OBSTACLE_AT + LIDAR_HOLD:
            yaw = min(yaw + 4.0 * DT, yaw_target)
            arb.update('lidar', Twist2D(0.5, yaw), t)
        if STOP_SEEN[0] <= t < STOP_SEEN[1]:
            arb.update('stop_sign', Twist2D(), t)
        cmd, src = arb.step(t, DT)
        log.append((t, cmd.linear, cmd.angular, src))
    return log


def spans(log):
    out, start = [], 0
    for i in range(1, len(log) + 1):
        if i == len(log) or log[i][3] != log[start][3]:
            out.append((log[start][0], log[i - 1][0] + DT, log[start][3]))
            start = i
    return out


def plot(log, path):
    t = [r[0] for r in log]
    fig, (ax_v, ax_w) = plt.subplots(2, 1, sharex=True, figsize=(9, 4.6),
                                     gridspec_kw={'height_ratios': [3, 2]})
    for a, b, src in spans(log):
        for ax in (ax_v, ax_w):
            ax.axvspan(a, b, color=COLORS[src], alpha=0.14, lw=0)
        if src != 'base':
            ax_v.text((a + b) / 2, 1.04, LABELS[src], ha='center', va='bottom',
                      fontsize=9, color='#52514e')
    ax_v.plot(t, [r[1] for r in log], color='#0b0b0b', lw=2)
    ax_w.plot(t, [r[2] for r in log], color='#0b0b0b', lw=2)
    ax_v.set_ylim(-0.05, 1.0)
    ax_v.set_ylabel('linear.x (m/s)')
    ax_w.set_ylabel('angular.z (rad/s)')
    ax_w.set_xlabel('time (s)')
    ax_v.set_title('Unified arbiter output on a scripted scenario (not robot data)',
                   fontsize=11, loc='left', pad=22)
    for ax in (ax_v, ax_w):
        ax.grid(axis='y', color='#e4e3df', lw=0.8)
        ax.spines[['top', 'right']].set_visible(False)
        ax.tick_params(colors='#52514e')
    ax_v.set_xlim(0, T_END)
    fig.tight_layout()
    fig.savefig(path, dpi=150, facecolor='#fcfcfb')


if __name__ == '__main__':
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(__file__), '..', 'docs', 'img', 'scenario.png')
    log = run()
    plot(log, out)
    for a, b, src in spans(log):
        print(f'{a:5.2f}-{b:5.2f} s  {src}')
