"""Compare integration times on identical, deskewed laps, using independent maps."""
import argparse
import csv
from pathlib import Path
import subprocess
import numpy as np


def compare(folder, executable):
    with (folder/'windows.csv').open('w', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['width_ms', 'start', 'first_s', 'mean_voxels', 'xy_rmse_m', 'xy_max_m', 'yaw_max_deg'])
        for ms in [600, 900, 1200]:
            run = folder/str(ms)
            run.mkdir(exist_ok=True)
            for name in ['mapping', 'north', 'south', 'east', 'west']:
                source = folder/f'{name}.bin'
                link = run/source.name
                if not link.exists():
                    link.symlink_to(source.resolve())
                if not link.samefile(source):
                    raise ValueError(f'unexpected input in {run}')
            subprocess.run([executable, run, '6', '.20', '.35', '.45', '5', '1.9', str(ms)], check=True)
            for side in ['north', 'south', 'east', 'west']:
                est = np.genfromtxt(run/f'{side}_est.csv', delimiter=',', skip_header=1, ndmin=2)
                mean_points = int(est[:, 1].mean())
                est = est[np.isfinite(est[:, 5])]
                if not len(est):
                    writer.writerow([ms, side, '', mean_points, '', '', ''])
                    continue
                truth = np.loadtxt(folder/f'{side}.csv', delimiter=',', skiprows=1)[est[:, 0].astype(int)]
                xy = np.linalg.norm(est[:, 5:7]-truth[:, 1:3], axis=1)
                yaw = np.rad2deg(np.angle(np.exp(1j*(est[:, 8]-truth[:, 4]))))
                writer.writerow([ms, side, est[0, 0]/10, mean_points, round(np.sqrt(np.mean(xy**2)), 4),
                                 round(xy.max(), 4), round(np.abs(yaw).max(), 4)])
    print((folder/'windows.csv').read_text())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--executable', type=Path, default=Path('build/lixvo_field'))
    args = parser.parse_args()
    compare(args.folder, args.executable)
