"""
Visualize wedge_of_axes() for: cup A engaged, cups B and C at the same pressure.

Frame: 'gripper_scups_link' axes. Cups lie in the z = 0 plane, +z points toward the apple,
'tool0' sits at (0, 0, -GRIPPER_HEIGHT).

Usage:
    python3 viz_wedge.py [--pa 223] [--pbc 1000] [--d_theta 5] [--wedge_angle 60] [--save out.png]

Opens three windows (top view, 3D twists, cup z-velocity). With --save out.png it writes
out_top.png, out_3d.png and out_zvel.png instead.
"""
import argparse
from pathlib import Path
import sys

from matplotlib import cm
from matplotlib.colors import Normalize
import matplotlib.pyplot as plt
import numpy as np

# air_functions.py lives in ../gripper relative to this script
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'gripper'))
from air_functions import (axis_of_rotation, center_of_rotation,  # noqa: E402, I100
                           net_air_pressure, wedge_of_axes)

R = 0.032                # [m] cup distance to gripper center (same as center_of_rotation)
H = 0.19                 # [m] GRIPPER_HEIGHT
THR = 400                # [hPa] engage threshold
CUP_ANGLES = {'A': np.pi / 3, 'B': np.pi, 'C': -np.pi / 3}

parser = argparse.ArgumentParser()
parser.add_argument('--pa', type=float, default=223, help='pressure at A [hPa] (engaged < 400)')
parser.add_argument('--pbc', type=float, default=1000, help='pressure at B and C [hPa]')
parser.add_argument('--d_theta', type=float, default=5, help='wedge spacing [deg]')
parser.add_argument('--wedge_angle', type=float, default=60, help='passed to wedge_of_axes [deg]')
parser.add_argument('--save', type=str, default=None,
                    help='save the figures as <stem>_top/_3d/_zvel next to this path '
                         'instead of showing them')
args = parser.parse_args()

pressures = [args.pa, args.pbc, args.pbc]
vsum = net_air_pressure(pressures)
best = axis_of_rotation(vsum)
cr = np.array([*center_of_rotation(pressures), 0.0])
tool0 = np.array([0.0, 0.0, -H])
W = wedge_of_axes(pressures, d_theta=args.d_theta, wedge_angle=args.wedge_angle,
                  gripper_height=H)
if len(W) == 0:
    sys.exit(f'No wedge for pressures {pressures} (need exactly 1 or 2 cups engaged).')
v, w = W[:, :3], W[:, 3:]

cups = {k: np.array([R * np.cos(a), R * np.sin(a), 0.0]) for k, a in CUP_ANGLES.items()}
engaged = {k: p < THR for k, p in zip('ABC', pressures)}

# Offset of each candidate from the best axis [deg] -> colour
offsets = np.degrees((np.arctan2(w[:, 1], w[:, 0]) - best + np.pi) % (2 * np.pi) - np.pi)
norm = Normalize(offsets.min(), offsets.max())
colors = cm.coolwarm(norm(offsets))
mid = len(W) // 2
colors[mid] = (0, 0, 0, 1)                 # best axis drawn in black

# Velocity of each cup for every candidate twist: v_cup = v_tool0 + w x (p_cup - p_tool0)
cup_vel = {k: v + np.cross(w, p - tool0) for k, p in cups.items()}

header = (f'pA = {args.pa:.0f} hPa, pB = pC = {args.pbc:.0f} hPa  |  '
          f'best axis = {np.degrees(best):.1f} deg, pivot = ({cr[0]:.4f}, {cr[1]:.4f}) m, '
          f'{len(W)} candidates')
offset_bar = cm.ScalarMappable(norm=norm, cmap='coolwarm')
ring = np.linspace(0, 2 * np.pi, 200)

# ---------- 1. Top view of the cup plane ----------
fig1, ax1 = plt.subplots(figsize=(7.5, 6.5))
# fig1.suptitle(header, fontsize=9)
ax1.plot(R * np.cos(ring), R * np.sin(ring), color='0.8', lw=1)
for k, p in cups.items():
    ax1.add_patch(plt.Circle(p[:2], 0.009, color='tab:green' if engaged[k] else 'tab:red',
                             alpha=0.5))
    ax1.text(p[0], p[1], f'{k}\n{pressures["ABC".index(k)]:.0f}', ha='center', va='center',
             fontsize=9)
L = 0.045
for i in range(len(W)):
    ax1.plot([cr[0] - L * w[i, 0], cr[0] + L * w[i, 0]],
             [cr[1] - L * w[i, 1], cr[1] + L * w[i, 1]],
             color=colors[i], lw=2.5 if i == mid else 0.8, alpha=1 if i == mid else 0.6)
    ax1.arrow(cr[0], cr[1], L * w[i, 0], L * w[i, 1], color=colors[i], width=0.0001,
              head_width=0.0015, length_includes_head=True, alpha=0.6)
vs = 0.03 * vsum / np.linalg.norm(vsum)
ax1.arrow(0, 0, vs[0], vs[1], color='k', width=0.0004, head_width=0.003,
          length_includes_head=True)
ax1.text(vs[0], vs[1], ' vSum', fontsize=9)
ax1.plot(*cr[:2], 'k*', ms=14, label='center of rotation')
ax1.set_aspect('equal')
ax1.set_xlim(-0.06, 0.06)
ax1.set_ylim(-0.06, 0.06)
ax1.set_xlabel('x [m]')
ax1.set_ylabel('y [m]')
ax1.set_title('Wedge of rotation axes')
ax1.legend(loc='lower left', fontsize=8)
ax1.grid(alpha=0.3)
fig1.colorbar(offset_bar, ax=ax1, label='offset from best axis [deg]', shrink=0.8)

# ---------- 2. 3D view: w at the pivot, v at tool0 ----------
fig2 = plt.figure(figsize=(7.5, 7.5))
fig2.suptitle(header, fontsize=9)
ax2 = fig2.add_subplot(1, 1, 1, projection='3d')
ax2.plot(R * np.cos(ring), R * np.sin(ring), 0, color='0.6')
for k, p in cups.items():
    ax2.scatter(*p, s=120, color='tab:green' if engaged[k] else 'tab:red')
    ax2.text(*p, f' {k}')
ax2.plot([0, 0], [0, 0], [0, -H], color='0.6', ls='--')
ax2.scatter(*tool0, s=60, color='k')
ax2.text(*tool0, ' tool0')
ax2.scatter(*cr, s=150, color='k', marker='*')
WS, VS = 0.04, 0.15                      # display scales: w [m per rad/s], v [m per m/s]
for i in range(len(W)):
    lw = 2.5 if i == mid else 1
    ax2.quiver(*cr, *(WS * w[i]), color=colors[i], lw=lw, arrow_length_ratio=0.15)
    ax2.quiver(*tool0, *(VS * v[i]), color=colors[i], lw=lw, arrow_length_ratio=0.1)
ax2.set_xlabel('x')
ax2.set_ylabel('y')
ax2.set_zlabel('z (toward apple)', labelpad=14)
ax2.set_title(f'Unit twists\nw at pivot (x{WS}), v at tool0 (x{VS})')
ax2.set_box_aspect((1, 1, 1.6))
fig2.colorbar(offset_bar, ax=ax2, label='offset from best axis [deg]', shrink=0.6, pad=0.1)

# ---------- 3. Cup z-velocity per candidate ----------
fig3, ax3 = plt.subplots(figsize=(7.5, 5.5))
fig3.suptitle(header, fontsize=9)
for k, style in zip('ABC', ['-', '--', ':']):
    state = 'engaged' if engaged[k] else 'free'
    ax3.plot(offsets, cup_vel[k][:, 2], style, lw=2, label=f'{k} ({state})')
ax3.axhline(0, color='k', lw=0.8)
ax3.axvline(0, color='0.5', lw=0.8, ls='--')
ax3.set_xlabel('candidate offset from best axis [deg]')
ax3.set_ylabel('z-velocity per 1 rad/s [m/s]')
ax3.set_title('Cup z-velocity per candidate\n(+ closes, - lifts)')
ax3.legend(fontsize=9)
ax3.grid(alpha=0.3)

if args.save:
    # out.png -> out_top.png, out_3d.png, out_zvel.png
    out = Path(args.save)
    suffix = out.suffix or '.png'
    for fig, name in ((fig1, 'top'), (fig2, '3d'), (fig3, 'zvel')):
        path = out.with_name(f'{out.stem}_{name}{suffix}')
        fig.savefig(path, dpi=110, bbox_inches='tight')
        print(f'saved {path}')
else:
    plt.show()
