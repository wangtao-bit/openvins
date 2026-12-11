"""Headless PNG report from a saved session; never runs in the sampling callback.

Only visualization uses numpy/matplotlib. Collection statistics stay in the
ROS-independent standard-library core. XYZ is shown via an orthographic
isometric projection, avoiding any dependency on an interactive 3D backend.
"""
from array import array
import csv
import math
import os
from pathlib import Path
import warnings


def plotting_dependencies():
    try:
        import numpy as np
        import matplotlib as mpl
        # Mixed distro/user Matplotlib installs can lack mplot3d. We do not use it.
        with warnings.catch_warnings():
            warnings.filterwarnings('ignore', message='Unable to import Axes3D.*')
            from matplotlib.figure import Figure
        from matplotlib.backends.backend_agg import FigureCanvasAgg
        from matplotlib.collections import LineCollection
        from matplotlib.colors import Normalize
        from matplotlib import font_manager
    except ImportError as error:
        raise ValueError('图片报告需要本地 matplotlib 和 numpy；请安装本目录 requirements.txt 中的依赖') from error
    return np, mpl, Figure, FigureCanvasAgg, LineCollection, Normalize, font_manager


def read_trajectory(path):
    """Load all accepted positions, including messages outside sampling windows."""
    np = plotting_dependencies()[0]
    stamps, xyz, ids = array('q'), array('d'), array('q')
    frames = None
    with Path(path).open(newline='', encoding='utf-8') as stream:
        reader = csv.DictReader(stream)
        required = {'stamp_ns', 'x', 'y', 'z', 'frame_id', 'child_frame_id', 'window_id'}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError(f'{path}: missing trajectory CSV columns')
        for line, row in enumerate(reader, 2):
            try:
                stamp = int(row['stamp_ns'])
                position = [float(row[key]) for key in ('x', 'y', 'z')]
                frame = (row['frame_id'], row['child_frame_id'])
                window_id = int(row['window_id']) if row['window_id'] else -1
                if not 0 <= stamp <= 2**63 - 1:
                    raise ValueError('timestamp outside int64 nanosecond range')
                if stamps and stamp <= stamps[-1]:
                    raise ValueError('timestamps are not strictly increasing')
                if not all(math.isfinite(value) for value in position):
                    raise ValueError('nonfinite position')
                if not all(frame) or (frames is not None and frame != frames):
                    raise ValueError('coordinate frames changed or are empty')
            except (KeyError, ValueError, TypeError, OverflowError) as error:
                raise ValueError(f'{path}:{line}: {error}') from error
            stamps.append(stamp)
            xyz.extend(position)
            ids.append(window_id)
            frames = frame
    return (np.frombuffer(stamps, dtype=np.int64),
            np.frombuffer(xyz, dtype=np.float64).reshape(-1, 3),
            np.frombuffer(ids, dtype=np.int64))


def display_indices(positions, limit=30000):
    """Bound raster cost, preserving first/last and per-axis extrema per bucket."""
    np = plotting_dependencies()[0]
    count = len(positions)
    if count <= limit:
        return np.arange(count)
    indices = {0, count - 1}
    edges = np.linspace(0, count, max(1, limit // 8) + 1, dtype=int)
    for lo, hi in zip(edges[:-1], edges[1:]):
        if lo == hi:
            continue
        indices.update((int(lo), int(hi - 1)))
        for axis in range(3):
            part = positions[lo:hi, axis]
            indices.add(int(lo + np.argmin(part)))
            indices.add(int(lo + np.argmax(part)))
    return np.array(sorted(indices), dtype=int)


def connected_segments(stamps, indices, max_gap):
    """Do not bridge gaps, even when their endpoints were thinned out."""
    np = plotting_dependencies()[0]
    breaks = np.cumsum(np.r_[0, np.diff(stamps) > max_gap * 1e9]) if len(stamps) else np.empty(0)
    connected = np.diff(breaks[indices]) == 0 if len(indices) > 1 else np.empty(0, dtype=bool)
    return connected, int(breaks[-1]) if len(breaks) else 0


def isometric(positions):
    np = plotting_dependencies()[0]
    positions = np.asarray(positions, dtype=float).reshape(-1, 3)
    return np.column_stack(((positions[:, 0] - positions[:, 1]) / math.sqrt(2),
                            (-positions[:, 0] - positions[:, 1] + 2 * positions[:, 2]) / math.sqrt(6)))


def render_report(root, summary):
    """Atomically write report.png; failure leaves prior PNG and source data intact."""
    np, mpl, Figure, Canvas, LineCollection, Normalize, font_manager = plotting_dependencies()
    root = Path(root)
    stamps, positions, _ = read_trajectory(root / 'odometry.csv')
    indices = display_indices(positions)
    times = (stamps - stamps[0]).astype(float) * 1e-9 if len(stamps) else np.empty(0)
    max_gap = summary['session'].get('max_gap_s', .25)
    connected, break_count = connected_segments(stamps, indices, max_gap)
    windows = summary['returns']
    baseline = summary['baseline']
    metric = summary['metrics'] or {}
    state = summary['stream']
    english = False
    families = {entry.name for entry in font_manager.fontManager.ttflist}
    # Noto TTC may not have been included in an already-populated font cache.
    noto = Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    if noto.exists():
        font_manager.fontManager.addfont(str(noto))
        families.add(font_manager.FontProperties(fname=str(noto)).get_name())
    font = next((name for name in ('Noto Sans CJK SC', 'Noto Sans CJK JP', 'Source Han Sans SC',
                                  'Microsoft YaHei', 'SimHei', 'WenQuanYi Zen Hei', 'PingFang SC')
                 if name in families), None)
    if font is None:
        font = 'DejaVu Sans'
        english = True

    def text(zh, en):
        return en if english else zh

    def fmt(value, scale=1, unit=''):
        return 'N/A' if value is None else f'{value * scale:.2f}{unit}'

    def clean(value, limit=90):
        value = ' '.join(str(value).split())
        if english:
            value = value.encode('ascii', errors='replace').decode('ascii')
        return value if len(value) <= limit else value[:limit - 1] + '…'

    colors = ['#1673b8', '#e77627', '#7959ac']
    config = {'font.family': font, 'font.size': 10, 'axes.titlesize': 13,
              'axes.titleweight': 'bold', 'axes.labelcolor': '#334155',
              'text.color': '#15273c', 'axes.spines.top': False, 'axes.spines.right': False,
              'axes.edgecolor': '#cbd5e1', 'grid.color': '#dbe4ee', 'grid.alpha': .65,
              'axes.unicode_minus': False, 'figure.facecolor': '#eef3f8',
              'axes.facecolor': 'white', 'savefig.facecolor': '#eef3f8'}
    with mpl.rc_context(config):
        fig = Figure(figsize=(20, 17), dpi=150)
        Canvas(fig)
        fig.text(.045, .967, text('重复回位精度报告', 'RETURN-TO-FIXTURE REPORT'), fontsize=25, weight='bold')
        if summary['session'].get('description'):
            fig.text(.965, .967, clean(summary['session']['description'], 55),
                     fontsize=12, ha='right', color='#a86416', weight='bold')
        topic = summary['session'].get('resolved_topic', summary['session']['topic'])
        frame = (state.get('frames') or ['?'])[0]
        duration = float(times[-1]) if len(times) else 0
        fig.text(.045, .939,
                 clean(f'{topic}  |  frame: {frame}  |  {len(stamps):,} samples  |  {duration:.2f} s  |  {root.name}', 145),
                 fontsize=10, color='#536579')
        cards = [
            (text('有效回位次数', 'Completed returns'), str(summary['return_count'])),
            (text('基准偏差 RMS', 'Baseline distance RMS'), fmt(metric.get('baseline_distance_rms_m'), 1000, ' mm')),
            (text('最大回位偏差', 'Max baseline distance'), fmt(metric.get('baseline_distance_max_m'), 1000, ' mm')),
            (text('跨回位径向 RMS', 'Repeatability radial RMS'), fmt(metric.get('repeatability_radial_rms_m'), 1000, ' mm')),
            (text('流状态 / 拒绝或取消', 'Stream / rejected or cancelled'), f"{state['status']} / {summary['rejected_or_cancelled_count']}")]
        for x, (label, value) in zip(np.linspace(.045, .80, len(cards)), cards):
            fig.text(x, .910, label, fontsize=10, color='#536579')
            fig.text(x, .884, value, fontsize=18, weight='bold', color='#142c46')
        grid = fig.add_gridspec(3, 3, left=.055, right=.965, bottom=.14, top=.835,
                               height_ratios=[1.18, 1, 1], hspace=.49, wspace=.34)
        iso_ax = fig.add_subplot(grid[0, :2])
        xy_ax = fig.add_subplot(grid[0, 2])
        time_ax = fig.add_subplot(grid[1, :2])
        zoom_ax = fig.add_subplot(grid[1, 2])
        error_ax = fig.add_subplot(grid[2, 0])
        angle_ax = fig.add_subplot(grid[2, 1])
        subgrid = grid[2, 2].subgridspec(2, 1, hspace=.72)
        jitter_ax = fig.add_subplot(subgrid[0])
        drift_ax = fig.add_subplot(subgrid[1])

        def style(ax, title, xlabel, ylabel):
            ax.set_title(title, loc='left', pad=12)
            ax.set_xlabel(xlabel)
            ax.set_ylabel(ylabel)
            ax.grid(True)
            ax.tick_params(labelsize=9)
            ax.ticklabel_format(style='plain', useOffset=False, axis='both')

        def empty(ax, message):
            ax.text(.5, .5, message, ha='center', va='center', transform=ax.transAxes,
                    fontsize=11, color='#64748b', wrap=True)

        norm = Normalize(0, max(duration, 1e-9))
        cmap = mpl.colormaps['viridis']

        def track(ax, projected):
            data = projected[indices]
            if len(data) > 1:
                segments = np.stack((data[:-1], data[1:]), axis=1)[connected]
                collection = LineCollection(segments, cmap=cmap, norm=norm, linewidth=1.35, alpha=.88)
                collection.set_array(times[indices][1:][connected])
                ax.add_collection(collection)
            if len(data):
                ax.update_datalim(data)
                ax.autoscale_view()
                # Points remain visible for single samples / entirely disconnected runs.
                ax.scatter(data[:, 0], data[:, 1], c=times[indices], cmap=cmap, norm=norm, s=2, alpha=.5)
                ax.scatter(*data[0], marker='o', color='#16a071', edgecolor='white', s=75, zorder=5,
                           label=text('开始', 'Start'))
                ax.scatter(*data[-1], marker='X', color='#d6434d', edgecolor='white', s=80, zorder=6,
                           label=text('结束', 'End'))
            else:
                empty(ax, text('没有收到有效里程计', 'No accepted odometry'))
            ax.set_aspect('equal', adjustable='datalim')
            ax.margins(.12)

        style(iso_ax, text('01  全程轨迹 · 三维等轴投影', '01  Full trajectory · isometric XYZ projection'),
              text('投影 U (m)', 'Projected U (m)'), text('投影 V (m)', 'Projected V (m)'))
        track(iso_ax, isometric(positions))
        # Unit XYZ direction key in axes coordinates; not a trajectory alignment.
        for vector, label, color in [((.035, -.020), 'X', colors[0]), ((-.035, -.020), 'Y', colors[1]),
                                     ((0, .040), 'Z', colors[2])]:
            origin = (.91, .84)
            end = (origin[0] + vector[0], origin[1] + vector[1])
            iso_ax.annotate('', xy=end, xytext=origin, xycoords='axes fraction',
                            arrowprops={'arrowstyle': '->', 'color': color, 'lw': 1.8})
            iso_ax.text(end[0], end[1] + .012, label, transform=iso_ax.transAxes,
                        color=color, ha='center', fontsize=9)
        style(xy_ax, text('02  全程轨迹 · XY 俯视', '02  Full trajectory · XY view'), 'X (m)', 'Y (m)')
        track(xy_ax, positions[:, :2])
        for ax, project in [(iso_ax, isometric), (xy_ax, lambda p: np.asarray(p).reshape(-1, 3)[:, :2])]:
            if baseline:
                point = project([baseline['position_m']])[0]
                ax.scatter(*point, marker='*', s=230, color='#eab020', edgecolor='#614608',
                           linewidth=.6, zorder=8, label=text('基准均值', 'Baseline mean'))
            if windows:
                means = project([w['position_m'] for w in windows])
                ax.scatter(means[:, 0], means[:, 1], marker='D', s=30, c='#147bbd',
                           edgecolor='white', linewidth=.5, zorder=7, label=text('回位均值', 'Return means'))
            if len(positions) or baseline or windows:
                ax.legend(loc='best', fontsize=8, framealpha=.85)
        if len(positions):
            from matplotlib.cm import ScalarMappable
            colorbar = fig.colorbar(ScalarMappable(norm=norm, cmap=cmap), ax=iso_ax, fraction=.025, pad=.02)
            colorbar.set_label(text('距首条消息时间 (s)', 'Elapsed message time (s)'), fontsize=9)

        style(time_ax, text('03  全程 XYZ 与采样窗口', '03  Full XYZ history and sampling windows'),
              text('距首条消息时间 (s)', 'Elapsed message time (s)'), text('位置 (m)', 'Position (m)'))
        if len(positions):
            t = times[indices]
            # Insert NaNs at every acquisition gap, including gaps hidden by thinning.
            for j, name in enumerate('XYZ'):
                tx, py = [], []
                for i, (ti, value) in enumerate(zip(t, positions[indices, j])):
                    if i and not connected[i - 1]:
                        tx.append(float('nan'))
                        py.append(float('nan'))
                    tx.append(ti)
                    py.append(value)
                time_ax.plot(tx, py, color=colors[j], lw=1.15, label=name)
            for ordinal, w in enumerate(([baseline] if baseline else []) + windows):
                start = (w['start_ns'] - int(stamps[0])) * 1e-9
                end = (w['end_ns'] - int(stamps[0])) * 1e-9
                color = '#eab020' if w['kind'] == 'baseline' else '#1688b0'
                time_ax.axvspan(start, end, color=color, alpha=.14)
                label = 'B' if w['kind'] == 'baseline' else f"R{ordinal if baseline else ordinal + 1}"
                time_ax.text((start + end) / 2, .98, label, transform=time_ax.get_xaxis_transform(),
                             ha='center', va='top', fontsize=8, color='#334155')
            time_ax.legend(loc='best', ncol=3, fontsize=9)
        else:
            empty(time_ax, text('没有有效轨迹', 'No accepted trajectory'))

        style(zoom_ax, text('04  回位均值 · XY 放大', '04  Return means · XY detail'),
              text('相对基准 dx (mm)', 'dx from baseline (mm)'), text('相对基准 dy (mm)', 'dy from baseline (mm)'))
        if baseline:
            zoom_ax.scatter(0, 0, marker='*', color='#eab020', edgecolor='#614608', s=180, zorder=5)
            zoom_ax.axhline(0, color='#b0becd', lw=.7)
            zoom_ax.axvline(0, color='#b0becd', lw=.7)
            if windows:
                deltas = np.array([w['delta_m'] for w in windows]) * 1000
                zoom_ax.scatter(deltas[:, 0], deltas[:, 1], c=np.arange(len(windows)), cmap='plasma', s=42, zorder=4)
                for i, (x, y, _) in enumerate(deltas):
                    if len(windows) <= 25 or i in (0, len(windows) - 1):
                        zoom_ax.annotate(f'R{i + 1}', (x, y), xytext=(5, 5), textcoords='offset points', fontsize=8)
            else:
                empty(zoom_ax, text('已有基准，尚无完成回位', 'Baseline only; no completed returns'))
            zoom_ax.set_aspect('equal', adjustable='datalim')
            zoom_ax.margins(.25)
        else:
            empty(zoom_ax, text('尚无有效基准', 'No completed baseline'))

        style(error_ax, text('05  每次回位的位置偏差', '05  Position error per return'),
              text('回位编号', 'Return index'), text('相对基准偏差 (mm)', 'Offset from baseline (mm)'))
        style(angle_ax, text('06  每次回位的姿态差', '06  Orientation error per return'),
              text('回位编号', 'Return index'), text('最短旋转角 (°)', 'Shortest rotation angle (deg)'))
        x = np.arange(1, len(windows) + 1)
        if windows:
            error_ax.bar(x, [w['distance_to_baseline_m'] * 1000 for w in windows], color='#c6dfef', label='3D')
            for j, name in enumerate(('dx', 'dy', 'dz')):
                error_ax.plot(x, [w['delta_m'][j] * 1000 for w in windows], '.-', color=colors[j], lw=1, label=name)
            error_ax.axhline(0, color='#94a3b8', lw=.7)
            error_ax.legend(fontsize=8, ncol=4, loc='best')
            angle_ax.bar(x, [w['angle_to_baseline_deg'] for w in windows], color='#8f7aba', width=.6)
            angle_ax.set_ylim(bottom=0)
            if max(w['angle_to_baseline_deg'] for w in windows) == 0:
                angle_ax.set_ylim(0, 1)
            for ax in (error_ax, angle_ax):
                ax.set_xticks(x[::max(1, math.ceil(len(x) / 12))])
        else:
            for ax in (error_ax, angle_ax):
                empty(ax, text('尚无完成回位，不显示零精度', 'No completed returns; error is not zero'))

        stat_windows = ([baseline] if baseline else []) + windows
        labels = (['B'] if baseline else []) + [f'R{i + 1}' for i in range(len(windows))]
        for ax, key, title, unit, color in [
            (jitter_ax, 'position_rms_m', text('07  窗口内位置 RMS（含漂移）', '07  Within-window position RMS'), 'mm', '#238faf'),
            (drift_ax, 'drift_speed_mps', text('08  窗口内线性漂移速度', '08  Within-window drift speed'), 'mm/s', '#d78436')]:
            style(ax, title, '', unit)
            if stat_windows:
                xx = np.arange(len(stat_windows))
                ax.bar(xx, [w[key] * 1000 for w in stat_windows], color=color, width=.6)
                ticks = xx[::max(1, math.ceil(len(xx) / 12))]
                ax.set_xticks(ticks, [labels[i] for i in ticks])
                ax.set_ylim(bottom=0)
                if max(w[key] for w in stat_windows) == 0:
                    ax.set_ylim(0, 1)
            else:
                empty(ax, text('尚无完成窗口', 'No completed windows'))

        notes = [text('B = 初始基准；R1… = 按完成顺序的回位。星号为基准，圆点为开始，叉号为结束。',
                      'B = baseline; R1… = returns in completion order. Star: baseline; circle: start; cross: end.'),
                 text('全程轨迹包含采样窗口外的有效消息；无对齐、缩放或平滑。断流处不连线。回位图为 XY，完整 dz 见偏差图。',
                      'Trajectory includes off-window messages; no alignment, scaling or smoothing. Gaps are not connected. See dz in panel 05.'),
                 text('这是人工同点同朝向回位的估计偏差，不是有外部真值的绝对精度。仅一次回位时，跨回位重复性显示 N/A。',
                      'Manually confirmed returns, not absolute ground-truth accuracy. Cross-return repeatability needs at least two returns.')]
        if len(indices) < len(positions):
            notes.append(text(f'绘图按桶保留 XYZ 极值：显示 {len(indices):,}/{len(positions):,} 点；统计仍使用全部窗口数据。',
                              f'Extrema-preserving display: {len(indices):,}/{len(positions):,} points; metrics use all window samples.'))
        notes.append(text(f'消息时间间断 > {max_gap:g} s：{break_count} 处；原始记录和详细标签见同目录 CSV / JSON / report.md。',
                          f'Message gaps > {max_gap:g} s: {break_count}. See CSV / JSON / report.md for source records and trial labels.'))
        for i, note in enumerate(notes):
            fig.text(.045, .087 - i * .015, note, fontsize=9, color='#536579')
        if state.get('fault'):
            fig.text(.045, .013, clean('FAULT: ' + state['fault'], 160), fontsize=10, color='#b42332', weight='bold')
        elif state['status'] == 'recording':
            fig.text(.045, .013, text('采集中快照，非最终报告', 'Recording snapshot, not a final report'),
                     fontsize=10, color='#a86416', weight='bold')
        temporary = root / 'report.png.tmp'
        try:
            fig.savefig(temporary, format='png', dpi=150, metadata={'Title': 'Return-to-fixture report',
                        'Description': 'Estimated full trajectory and manually marked return statistics; not ground truth.'})
            os.replace(temporary, root / 'report.png')
        finally:
            fig.clear()
            if temporary.exists():
                temporary.unlink()
    return root / 'report.png'
