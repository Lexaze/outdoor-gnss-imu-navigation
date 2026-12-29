#!/usr/bin/env python3
"""Offline evaluation and plotting for the terrain perception pipeline (Task 2.9).

Runs the exact same ``TerrainPipeline`` used by ``terrain_perception_node`` on
both the ``dev`` scenario (flat, moderate ramp, steep slope, rough patch, step
ledge, obstacles) and the held-out ``unseen`` generalization scenario, reports
per-region classification accuracy and physical feature statistics, and
optionally saves 4-panel PNG figures for the project report.
"""

import argparse
import os
from typing import Dict, Tuple

import numpy as np

from terrain_perception.pipeline import TerrainPipeline
from terrain_perception.synthetic_terrain import (
    generate_dev_terrain,
    generate_unseen_terrain,
)
from terrain_perception.traversability import (
    CLASS_DIFFICULT,
    CLASS_NON_TRAVERSABLE,
    CLASS_TRAVERSABLE,
)

CLASS_NAMES = {
    -1: 'unknown',
    0: 'traversable',
    1: 'difficult',
    2: 'non_traversable',
}


def evaluate_scenario(
    name: str,
    points: np.ndarray,
    regions: Dict[str, Tuple[Tuple[float, float], Tuple[float, float], int]],
    pipeline: TerrainPipeline = None,
):
    """Run ``pipeline`` on ``points`` and score every labelled region."""
    pipe = pipeline if pipeline is not None else TerrainPipeline()
    pipe.reset()
    output = pipe.process_scan(points)
    feat = output.features
    cfg = pipe.config.elevation

    xs = cfg.origin_x + (np.arange(cfg.width_cells) + 0.5) * cfg.resolution
    ys = cfg.origin_y + (np.arange(cfg.height_cells) + 0.5) * cfg.resolution
    grid_x, grid_y = np.meshgrid(xs, ys)

    rows = []
    total_correct = 0
    total_cells = 0

    for region_name, ((xmin, xmax), (ymin, ymax), expected) in regions.items():
        mask = (
            (grid_x >= xmin)
            & (grid_x <= xmax)
            & (grid_y >= ymin)
            & (grid_y <= ymax)
            & (feat.traversability_class != -1)
        )
        n_cells = int(np.sum(mask))
        if n_cells == 0:
            rows.append((region_name, CLASS_NAMES[expected], 0, 0.0, np.nan, np.nan, np.nan))
            continue

        preds = feat.traversability_class[mask]
        correct = int(np.sum(preds == expected))
        acc = 100.0 * correct / n_cells
        total_correct += correct
        total_cells += n_cells

        mean_slope = float(np.nanmean(feat.slope_deg[mask]))
        mean_rough = float(np.nanmean(feat.roughness_m[mask]))
        mean_step = float(np.nanmean(feat.step_m[mask]))
        rows.append((region_name, CLASS_NAMES[expected], n_cells, acc, mean_slope, mean_rough, mean_step))

    overall_acc = (100.0 * total_correct / total_cells) if total_cells > 0 else 0.0
    return output, pipe.config.elevation, rows, overall_acc


def print_report(name: str, rows, overall_acc: float) -> None:
    """Print a readable summary table for one evaluated scenario."""
    print(f'\n=== Scenario: {name} ===')
    header = (
        f"{'Region':<24} {'Expected':<16} {'Cells':>5} {'Acc %':>7} "
        f"{'Slope(deg)':>10} {'Rough(m)':>9} {'Step(m)':>8}"
    )
    print(header)
    print('-' * len(header))
    for r_name, expected, n_cells, acc, slope, rough, step in rows:
        print(
            f'{r_name:<24} {expected:<16} {n_cells:>5d} {acc:>6.1f}% '
            f'{slope:>10.1f} {rough:>9.3f} {step:>8.3f}'
        )
    print(f'Overall labelled-region accuracy: {overall_acc:.1f}%')


def save_plots(name: str, output, elev_cfg, output_dir: str) -> str:
    """Save a 4-panel figure (Elevation, Slope, Roughness, Traversability) to PNG."""
    import matplotlib

    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap

    os.makedirs(output_dir, exist_ok=True)
    feat = output.features
    extent = [
        elev_cfg.origin_x,
        elev_cfg.origin_x + elev_cfg.width_m,
        elev_cfg.origin_y,
        elev_cfg.origin_y + elev_cfg.height_m,
    ]

    fig, axes = plt.subplots(2, 2, figsize=(11, 9), constrained_layout=True)
    fig.suptitle(f'Person 2 Terrain Perception Evaluation — {name}', fontsize=14)

    im0 = axes[0, 0].imshow(feat.elevation, origin='lower', extent=extent, cmap='terrain')
    axes[0, 0].set_title('2D Elevation Map (m)')
    axes[0, 0].set_xlabel('x (m)')
    axes[0, 0].set_ylabel('y (m)')
    fig.colorbar(im0, ax=axes[0, 0], fraction=0.046)

    im1 = axes[0, 1].imshow(
        feat.slope_deg, origin='lower', extent=extent, cmap='magma_r', vmin=0, vmax=35
    )
    axes[0, 1].set_title('Slope Map (deg)')
    axes[0, 1].set_xlabel('x (m)')
    axes[0, 1].set_ylabel('y (m)')
    fig.colorbar(im1, ax=axes[0, 1], fraction=0.046)

    im2 = axes[1, 0].imshow(
        feat.roughness_m, origin='lower', extent=extent, cmap='viridis', vmin=0, vmax=0.20
    )
    axes[1, 0].set_title('Roughness Map (std m)')
    axes[1, 0].set_xlabel('x (m)')
    axes[1, 0].set_ylabel('y (m)')
    fig.colorbar(im2, ax=axes[1, 0], fraction=0.046)

    cmap = ListedColormap(['#2c3e50', '#2ecc71', '#f39c12', '#e74c3c'])
    im3 = axes[1, 1].imshow(
        feat.traversability_class,
        origin='lower',
        extent=extent,
        cmap=cmap,
        vmin=-1,
        vmax=2,
        interpolation='nearest',
    )
    axes[1, 1].set_title('Traversability Classes')
    axes[1, 1].set_xlabel('x (m)')
    axes[1, 1].set_ylabel('y (m)')
    cbar = fig.colorbar(im3, ax=axes[1, 1], ticks=[-1, 0, 1, 2], fraction=0.046)
    cbar.ax.set_yticklabels(['unknown', 'safe', 'difficult', 'blocked'])

    out_path = os.path.join(output_dir, f'terrain_eval_{name}.png')
    fig.savefig(out_path, dpi=150)
    plt.close(fig)
    return out_path


def main(args=None) -> int:
    parser = argparse.ArgumentParser(description='Evaluate terrain perception on dev/unseen scenes.')
    parser.add_argument(
        '--output-dir',
        default='',
        help='Optional directory where PNG evaluation plots will be saved.',
    )
    parsed = parser.parse_args(args)

    scenarios = [
        ('dev', *generate_dev_terrain()),
        ('unseen', *generate_unseen_terrain()),
    ]

    for name, points, regions in scenarios:
        output, elev_cfg, rows, overall_acc = evaluate_scenario(name, points, regions)
        print_report(name, rows, overall_acc)
        if parsed.output_dir:
            path = save_plots(name, output, elev_cfg, parsed.output_dir)
            print(f'Saved plot: {path}')

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
