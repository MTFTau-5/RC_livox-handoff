"""Score each independent start and plot the measured map and errors from ROS replay."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from field_route import OFFSET, RUNS

SIDES = {'north': '北', 'south': '南', 'east': '东', 'west': '西'}
COLORS = ['#2563ab', '#c95022', '#068474', '#8359a6']


def read(folder, side, kind):
    path = folder / f'{side}_{kind}.csv'
    with path.open() as f:
        columns = len(f.readline().strip().lstrip('# ').split(','))
        return np.array(list(csv.reader(f)), dtype=float).reshape(-1, columns)


def summarize(path, experiments):
    with path.open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['run', 'start', 'direction', 'horizontal_pct', 'local_xy_rmse_m',
                         'global_count', 'first_s', 'xy_rmse_m', 'xy_max_m', 'yaw_rmse_deg', 'yaw_max_deg',
                         'xy_min_m', 'xy_mean_m', 'xy_median_m', 'xy_p95_m',
                         'z_rmse_m', 'z_median_m', 'z_max_m', 'yaw_median_deg'])
        for name, folder in experiments:
            for side in SIDES:
                with np.load(folder / f'{side}_raw.npz') as scan:
                    percent = 100*scan['flat'].sum()/scan['counts'].sum()
                local = read(folder, side, 'local')
                glob = read(folder, side, 'global')
                metrics = ['']*13
                if len(glob):
                    xy, yaw = glob[:, 7:9].T
                    metrics = [f'{v:.4f}' for v in (glob[0, 0], np.sqrt(np.mean(xy**2)), xy.max(),
                                                   np.sqrt(np.mean(yaw**2)), np.abs(yaw).max(),
                                                   xy.min(), xy.mean(), np.median(xy), np.percentile(xy,95))]
                    z = abs(glob[:, 11]) if glob.shape[1] >= 12 else None
                    metrics += (['']*3 if z is None else [f'{v:.4f}' for v in (
                        np.sqrt(np.mean(z*z)), np.median(z), z.max())])
                    metrics.append(f'{np.median(abs(yaw)):.4f}')
                direction = 'CCW' if RUNS[side][1] > 0 else 'CW'
                writer.writerow([name, side, direction, f'{percent:.2f}',
                                 f'{np.sqrt(np.mean(local[:, 7]**2)):.4f}', len(glob), *metrics])
    print(path.read_text())

def summarize_outputs(path, experiments):
    with path.open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['run','start','output','samples','first_s','last_s','max_gap_s',
                         'xy_min_m','xy_mean_m','xy_median_m','xy_p95_m','xy_rmse_m','xy_max_m',
                         'z_median_m','z_rmse_m','z_max_m','yaw_median_deg','yaw_rmse_deg','yaw_max_deg'])
        for name, folder in experiments:
            for side in SIDES:
                for kind in ['local', 'local_opt', 'global']:
                    a = read(folder,side,kind)
                    if not len(a):
                        writer.writerow([name,side,kind,0,*(['']*15)])
                        continue
                    t, xy, yaw, z = a[:,0],a[:,7],abs(a[:,8]),abs(a[:,11])
                    vals = [t[0],t[-1],np.diff(t).max(initial=0.),xy.min(),xy.mean(),np.median(xy),
                            np.percentile(xy,95),np.sqrt(np.mean(xy*xy)),xy.max(),
                            np.median(z),np.sqrt(np.mean(z*z)),z.max(),np.median(yaw),
                            np.sqrt(np.mean(yaw*yaw)),yaw.max()]
                    writer.writerow([name,side,kind,len(a),*[f'{v:.7f}' for v in vals]])

def plot(path, folder):
    plt.rcParams.update({'font.family': ['Noto Sans CJK JP', 'DejaVu Sans'], 'font.size': 10,
                         'text.color': '#1d3550', 'axes.labelcolor': '#29465e', 'axes.edgecolor': '#cbd5de',
                         'xtick.color': '#44566b', 'ytick.color': '#44566b', 'axes.unicode_minus': False})
    fig = plt.figure(figsize=(12, 6.7), facecolor='white')
    grid = fig.add_gridspec(2, 2, left=.055, right=.97, top=.82, bottom=.13,
                            width_ratios=[1.05, 1], wspace=.20, hspace=.46)
    ax = fig.add_subplot(grid[:, 0])
    err, flat = (fig.add_subplot(grid[k, 1]) for k in range(2))
    fig.text(.05, .93, '中央高台绕行   /   双向建图与四次独立重定位', size=18, weight='bold')
    fig.text(.05, .873, 'MID-360 前上倾 45°   ·   G365 + ESKF + Local Opt   ·   BTC + SC++ + iSAM2   ·   无码盘', size=10.5)
    points = np.loadtxt(folder/'ros_reference.ply', skiprows=7)
    x, y, a = np.loadtxt(folder/'mapping_truth.csv', skiprows=1, max_rows=1, delimiter=',')
    xy = points[:, :2] @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]]) + [x, y]
    ax.scatter(*xy.T, c=points[:, 2], cmap='Greys', s=1.4, vmin=-1.4, vmax=.4, alpha=.72, lw=0)
    ax.set(aspect='equal', xlim=(-6.1, 6.1), ylim=(-5.95, 6.25), xlabel='X  (m)', ylabel='Y  (m)')
    ax.set_title('双向地图投影与底盘真值轨迹，箭头标示起步方向', loc='left', pad=9)
    for (side, label), color in zip(SIDES.items(), COLORS):
        gt = np.loadtxt(folder/f'{side}_truth.csv', delimiter=',')
        forward = np.column_stack((np.cos(gt[:, 2]), np.sin(gt[:, 2])))
        base = gt[:, :2] - OFFSET*forward
        ax.plot(*base[::10].T, color=color, lw=1.35)
        ax.annotate('', base[0]+.72*forward[0], base[0]-.35*forward[0],
                    arrowprops={'arrowstyle':'-|>', 'mutation_scale':19, 'lw':2.5, 'color':color})
        ax.text(*(base[0]*.80), label, ha='center', va='center', color=color, weight='bold', size=12,
                bbox={'fc':'white','ec':'none','pad':1})
        glob = read(folder, side, 'global')
        if len(glob):
            err.plot(glob[:, 0], glob[:, 7]*100, color=color, lw=1.65)
            err.scatter(glob[0, 0], glob[0, 7]*100, color=color, s=22, zorder=3)
        with np.load(folder/f'{side}_raw.npz') as data:
            ratio = 100*data['flat'].reshape(-1,10).sum(axis=1)/data['counts'].reshape(-1,10).sum(axis=1)
            flat.plot(np.arange(len(ratio))+.5, ratio, lw=1.5, color=color,
                      label=label+'侧起步 · '+('逆时针' if RUNS[side][1] > 0 else '顺时针'))
    err.set_title('全局平面误差  (cm)    /    圆点为首次输出', loc='left', pad=8)
    flat.set_title('近水平表面回波占比  (%)    /    每秒统计', loc='left', pad=8)
    for panel in [err, flat]:
        panel.set(xlim=(0, 46), ylim=(0, None))
        panel.grid(axis='y', color='#dde5ec')
        panel.set_axisbelow(True)
    flat.set(ylim=(0, 100), xlabel='回放时间  (s)')
    fig.legend(*flat.get_legend_handles_labels(), loc='lower center', ncol=4, frameon=False)
    fig.savefig(path, dpi=160)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('both', type=Path)
    parser.add_argument('--single', type=Path)
    parser.add_argument('--repeat', type=Path)
    parser.add_argument('--short', type=Path, help='ROS 600 ms map and queries')
    parser.add_argument('--long', type=Path, help='ROS 1200 ms map and queries')
    parser.add_argument('--out', type=Path, default=Path('docs/field45'))
    args = parser.parse_args()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    runs = [('single', args.single), ('both', args.both), ('repeat', args.repeat)]
    runs.extend([('both_600', args.short), ('both_1200', args.long)])
    experiments = [(key, p) for key, p in runs if p]
    summarize(args.out.with_suffix('.csv'), experiments)
    summarize_outputs(args.out.with_name(args.out.name+'_outputs').with_suffix('.csv'), experiments)
    plot(args.out.with_suffix('.png'), args.both)
