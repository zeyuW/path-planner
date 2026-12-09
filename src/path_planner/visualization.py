"""在壁板局部 XY 投影上绘制实际访问顺序。"""
from __future__ import annotations

import numpy as np
from matplotlib import font_manager, rc_context
from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator, StrMethodFormatter
from shapely.affinity import affine_transform
from shapely.geometry.polygon import orient
from shapely.plotting import patch_from_polygon


def visualize_path(overall_path, points, vis_config, png_path, boundary=None) -> None:
    """横轴以壁板左端为零，单位为米。未传入轮廓时以最左视点为零。"""
    route = np.array([(points[i]['x'], points[i]['y']) for i in overall_path], dtype=float)
    origin_x = boundary.bounds[0] if boundary is not None else route[:, 0].min()
    route[:, 0] -= origin_x
    route /= 1000
    panel = None
    if boundary is not None:
        panel = orient(affine_transform(boundary, [0.001, 0, 0, 0.001, -origin_x / 1000, 0]))

    x_min, y_min = route.min(axis=0)
    x_max, y_max = route.max(axis=0)
    if panel is not None:
        left, bottom, right, top = panel.bounds
        x_min, x_max = min(left, x_min), max(right, x_max)
        y_min, y_max = min(bottom, y_min), max(top, y_max)
    length = max(x_max - x_min, 0.001)
    width = max(y_max - y_min, length * 0.015)

    fonts = font_manager.get_font_names()
    font = next((name for name in ('Microsoft YaHei', 'SimHei', 'Noto Sans CJK SC',
                                   'Source Han Sans SC', 'PingFang SC') if name in fonts), None)
    axis_label = '长度方向位置（m）' if font else 'Longitudinal position (m)'
    overview = '全板访问顺序' if font else 'Full-panel visit order'
    labels = ('视点及连线', '起点', '终点') if font else ('Viewpoints and path', 'Start', 'End')

    with rc_context({'font.family': font or 'DejaVu Sans'}):
        fig = Figure(figsize=vis_config['figsize'], layout='constrained')
        ax = fig.subplots()
        if panel is not None:
            ax.add_patch(patch_from_polygon(panel, facecolor='#e2e7ea', edgecolor='#80929c',
                                            linewidth=0.75, zorder=1))
        ax.plot(*route.T, color='#174868', linewidth=vis_config['linewidth'],
                marker='o', markersize=np.sqrt(vis_config['point_size']), markeredgewidth=0,
                label=labels[0], zorder=2)
        for point, marker, color, label in (
            (route[0], vis_config['start_marker'], '#19774c', labels[1]),
            (route[-1], vis_config['end_marker'], '#b24435', labels[2]),
        ):
            ax.scatter(*point, marker=marker, color=color, s=95 if marker == '*' else 52,
                       edgecolors='white', linewidths=0.55, label=label, zorder=3)
        pad = length * 0.015
        ax.set_xlim(x_min - pad, x_max + pad)
        ax.set_ylim(y_min - width * 0.15, y_max + width * 0.15)
        ax.set_aspect('equal', adjustable='box')
        ax.set_title(overview, loc='left', fontsize=12, pad=9)
        ax.set_xlabel(axis_label, fontsize=10)
        ax.set_yticks([])
        ax.spines[['left', 'top', 'right']].set_visible(False)
        ax.spines['bottom'].set_color('#91a0a9')
        ax.tick_params(axis='x', color='#91a0a9', labelsize=9)
        board_length = panel.bounds[2] if panel is not None else x_max
        values = MaxNLocator(nbins=9, steps=[1, 2, 5, 10]).tick_values(0, board_length)
        ax.set_xticks(values[(values >= 0) & (values <= board_length)])
        ax.xaxis.set_major_formatter(StrMethodFormatter('{x:g}'))
        ax.legend(loc='lower right', bbox_to_anchor=(1, 1.02), ncol=3, frameon=False,
                  fontsize=9, columnspacing=1.3)
        fig.savefig(png_path, dpi=vis_config['dpi'], bbox_inches='tight', pad_inches=0.12)
