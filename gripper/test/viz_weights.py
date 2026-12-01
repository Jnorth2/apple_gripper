"""
Visualize weight_wedge_pressure() for each weight type.

Two rows: top = one suction cup engaged, bottom = two suction cups engaged.
Frame: 'gripper_scups_link' axes, top view of the suction-cup plane. Each candidate rotation
axis is drawn through the center of rotation with its length and colour scaled by its weight.

Usage:
    python3 viz_weights.py [--one 223,1000,1000] [--two 223,223,1000] [--d_theta 5]
                           [--scale DEG] [--wedge_angle 60] [--save out.png]
    Pressures are given as pA,pB,pC [hPa] (engaged < 400).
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
                           net_air_pressure, wedge_of_axes, weight_wedge_pressure)

R = 0.032                # [m] cup distance to gripper center
THR = 400                # [hPa] engage threshold
CUP_ANGLES = {'A': np.pi / 3, 'B': np.pi, 'C': -np.pi / 3}
TYPES = ['linear', 'gaussian', 'laplace']
CMAP = cm.viridis
NORM = Normalize(0, 1)
L = 0.05                 # [m] display length of an axis with weight 1
RING = np.linspace(0, 2 * np.pi, 200)


def parse_pressures(s):
    """Parse 'pA,pB,pC' into a list of three floats."""
    p = [float(x) for x in s.split(',')]
    if len(p) != 3:
        raise argparse.ArgumentTypeError('expected pA,pB,pC')
    return p


parser = argparse.ArgumentParser()
parser.add_argument('--one', type=parse_pressures, default=[223, 1000, 1000],
                    help='pressures for the one-engaged row, pA,pB,pC [hPa]')
parser.add_argument('--two', type=parse_pressures, default=[223, 223, 1000],
                    help='pressures for the two-engaged row, pA,pB,pC [hPa]')
parser.add_argument('--d_theta', type=float, default=5, help='wedge spacing [deg]')
parser.add_argument('--wedge_angle', type=float, default=60, help='passed to wedge_of_axes [deg]')
parser.add_argument('--scale', type=float, default=None,
                    help='weight spread [deg] (default: from wedge)')
parser.add_argument('--save', type=str, default=None,
                    help='save figure to this path instead of showing')
args = parser.parse_args()


def draw_row(row_axes, pressures, label):
    """Draw the three weighted top views and the weight curves for one set of pressures."""
    vsum = net_air_pressure(pressures)
    best = axis_of_rotation(vsum)
    cr = np.array(center_of_rotation(pressures))
    W = wedge_of_axes(pressures, d_theta=args.d_theta, wedge_angle=args.wedge_angle)
    n_engaged = sum(p < THR for p in pressures)
    header = f'{label}'

    if len(W) == 0:
        for ax in row_axes:
            ax.axis('off')
        row_axes[0].text(0, 0.5, f'{header}\nNo wedge ({n_engaged} cups engaged)', fontsize=11)
        return

    w = W[:, 3:5]
    offsets = np.degrees((np.arctan2(w[:, 1], w[:, 0]) - best + np.pi) % (2 * np.pi) - np.pi)
    weights = {t: weight_wedge_pressure(pressures, W, t, scale=args.scale) for t in TYPES}
    cups = {k: np.array([R * np.cos(a), R * np.sin(a)]) for k, a in CUP_ANGLES.items()}
    engaged = {k: p < THR for k, p in zip('ABC', pressures)}

    for ax, t in zip(row_axes[:3], TYPES):
        wt = weights[t]
        ax.plot(R * np.cos(RING), R * np.sin(RING), color='0.8', lw=1)
        for k, p in cups.items():
            ax.add_patch(plt.Circle(p, 0.009, color='tab:green' if engaged[k] else 'tab:red',
                                    alpha=0.4))
            ax.text(*p, f'{k}\n{pressures["ABC".index(k)]:.0f}', ha='center', va='center',
                    fontsize=8)
        # Draw low weights first so the best axes sit on top
        for i in np.argsort(wt):
            if wt[i] <= 1e-3:
                ax.plot(*(cr + 0.006 * w[i]), 'x', color='0.6', ms=4)   # zero-weight marker
                continue
            ax.annotate('', xy=cr + L * wt[i] * w[i], xytext=cr,
                        arrowprops={'arrowstyle': '-|>', 'color': CMAP(NORM(wt[i])),
                                    'lw': 0.6 + 2.4 * wt[i], 'alpha': 0.35 + 0.65 * wt[i],
                                    'mutation_scale': 8})
        vs = 0.025 * vsum / np.linalg.norm(vsum)
        ax.annotate('', xy=vs[:2], xytext=(0, 0),
                    arrowprops={'arrowstyle': '-|>', 'color': 'k', 'lw': 1.5})
        ax.text(vs[0], vs[1], ' vSum', fontsize=8)
        ax.plot(*cr, 'k*', ms=12)
        ax.set_aspect('equal')
        ax.set_xlim(-0.07, 0.07)
        ax.set_ylim(-0.07, 0.07)
        ax.set_title(t)
        ax.set_xlabel('x [m]')
        ax.grid(alpha=0.3)
    row_axes[0].set_ylabel(f'{header}\n\ny [m]')

    ax = row_axes[3]
    for t, style in zip(TYPES, ['-o', '-s', '-^']):
        ax.plot(offsets, weights[t], style, ms=3, lw=1.8, label=t)
    ax.axvline(0, color='0.5', ls='--', lw=0.8)
    ax.set_xlabel('offset from best axis [deg]')
    ax.set_ylabel('weight')
    ax.set_ylim(-0.03, 1.05)
    ax.set_title(f'Weights across the wedge')
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)


fig, axes = plt.subplots(2, 4, figsize=(21, 11), gridspec_kw={'width_ratios': [1, 1, 1, 1.25]})
scale_txt = 'from wedge' if args.scale is None else f'{args.scale:g} deg'
fig.suptitle(f'Pressure weighting of the wedge')

draw_row(axes[0], args.one, 'One engaged')
draw_row(axes[1], args.two, 'Two engaged')

fig.colorbar(cm.ScalarMappable(norm=NORM, cmap=CMAP), ax=list(axes[:, :3].ravel()),
             label='weight', shrink=0.6, pad=0.01)

if args.save:
    fig.savefig(args.save, dpi=90, bbox_inches='tight')
    print(f'saved {args.save}')
else:
    plt.show()
