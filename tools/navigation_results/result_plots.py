"""Draw benchmark trajectories and metrics on a Matplotlib Figure."""

import math
from statistics import median
import textwrap

from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Polygon
import numpy as np


INK = '#243548'
MUTED = '#506276'
GRID = '#e4eaf0'
WALL = '#d6e0eb'
WALL_EDGE = '#8394a8'
GOAL = '#187652'
MOTION = '#7652a8'
MODES = {'vfh': ('VFH', '#17689a'), 'vfh_astar': ('VFH+A*', '#b4481b')}
OUTCOMES = {
    'SUCCEEDED': ('Goal reached', '-', 'o'),
    'FAILED': ('Failed', '--', 'X'),
    'TIMEOUT': ('Timed out', ':', '^'),
    'INTERRUPTED': ('Interrupted', '-.', 'D'),
}


def mode_style(mode):
    """Return the same visible label and color on plots and in the viewer."""
    return MODES.get(mode, (mode.replace('_', ' '), '#7652a8'))


def outcome_style(outcome):
    """Return a label, line style, and point marker for a run outcome."""
    return OUTCOMES.get(outcome, (outcome.replace('_', ' ').title(), '-.', 's'))


def _modes(runs):
    return sorted({r.mode for r in runs}, key=lambda mode: (mode not in MODES, mode))


def _name(scenario, runs):
    name = scenario.replace('_', ' ').capitalize()
    test_id = next((r.summary['test_id'] for r in runs if r.summary.get('test_id')), None)
    return f'{test_id} · {name}' if test_id else name


def _heading(figure, title, subtitle):
    figure.clear()
    figure.set_facecolor('white')
    figure.text(.045, .96, title, color=INK, fontsize=15, weight='bold', va='top')
    figure.text(.045, .898, subtitle, color=MUTED, fontsize=9, va='top')


def _style(ax, grid_axis='both'):
    ax.set_axisbelow(True)
    ax.grid(axis=grid_axis, color=GRID, linewidth=.65)
    ax.spines[['top', 'right']].set_visible(False)
    for name in ('left', 'bottom'):
        ax.spines[name].set_color(WALL_EDGE)
    ax.tick_params(labelsize=8, color=WALL_EDGE, labelcolor=INK, length=3)
    ax.xaxis.label.set_color(MUTED)
    ax.yaxis.label.set_color(MUTED)
    ax.xaxis.label.set_size(8)
    ax.yaxis.label.set_size(8)


def _note(figure, text):
    if text:
        width = max(60, int(figure.get_figwidth() * 15))
        figure.text(.045, .023, textwrap.fill(text, width=width),
                    color=MUTED, fontsize=8, va='bottom')


def _empty(figure):
    figure.text(.5, .49, 'No saved trials', color=MUTED,
                fontsize=12, ha='center', va='center')


def plot_trajectories(figure, scenario, runs, world, selected=None):
    """Overlay all recorded trajectories using identical scales for the planners."""
    available = sum(bool(len(run.trajectory)) for run in runs)
    caption = f'{available} recorded paths from {len(runs)} trials'
    if selected is not None:
        label, _ = mode_style(selected.mode)
        outcome, _, _ = outcome_style(selected.outcome)
        caption += f'   •   Selected {label} trial {selected.trial} · {outcome}'
    _heading(figure, _name(scenario, runs), caption)
    modes = _modes(runs)
    if not modes:
        _empty(figure)
        return

    axes = figure.subplots(
        1, len(modes), sharex=True, sharey=True, squeeze=False,
    )[0]
    figure.subplots_adjust(left=.09, right=.96, top=.79, bottom=.22, wspace=.20)
    for ax, mode in zip(axes, modes):
        label, color = mode_style(mode)
        mode_runs = [run for run in runs if run.mode == mode]
        successes = sum(run.outcome == 'SUCCEEDED' for run in mode_runs)
        ax.set_title(f'{label}  ·  {successes}/{len(mode_runs)} reached goal',
                     loc='left', color=color, fontsize=10, weight='bold')
        _style(ax)
        ax.set_aspect('equal', adjustable='box')
        ax.set_xlabel('Gazebo x (m)')
        for _, vertices in world.obstacles:
            ax.add_patch(Polygon(vertices, closed=True, facecolor=WALL, edgecolor=WALL_EDGE,
                                 linewidth=.8, zorder=1))
        for _, vertices in world.dynamic_routes:
            ax.plot(vertices[:, 0], vertices[:, 1], linestyle='-.', color=MOTION,
                    marker='.', markersize=3, linewidth=1.1, alpha=.85, zorder=2)
        for run in sorted(mode_runs, key=lambda item: item is selected):
            if not len(run.trajectory):
                continue
            _, linestyle, marker = outcome_style(run.outcome)
            x, y = run.trajectory.T
            highlight = run is selected
            alpha = 1.0 if highlight else .30 if selected is not None else .57
            zorder = 5 if highlight else 3
            ax.plot(x, y, color=color, linestyle=linestyle, alpha=alpha,
                    linewidth=2.5 if highlight else 1.05, zorder=zorder)
            ax.plot(x[-1], y[-1], color=color, marker=marker, linestyle='none',
                    alpha=alpha, markersize=5.5 if highlight else 3.2, zorder=zorder)
        if world.start is not None:
            ax.plot(*world.start, marker='s', markersize=5, color=INK,
                    markeredgecolor='white', zorder=6)
        if world.goal is not None:
            ax.plot(*world.goal, marker='*', markersize=10, color=GOAL,
                    markeredgecolor='white', zorder=6)
        if not any(len(run.trajectory) for run in mode_runs):
            ax.text(.5, .5, 'Trajectory unavailable', transform=ax.transAxes,
                    ha='center', va='center', color=MUTED, fontsize=9)
        ax.autoscale_view()
        ax.margins(.045)
    axes[0].set_ylabel('Gazebo y (m)')

    legend = []
    if world.obstacles:
        legend.append(Patch(facecolor=WALL, edgecolor=WALL_EDGE, label='World collision geometry'))
    if world.start is not None:
        legend.append(Line2D([], [], marker='s', linestyle='none', color=INK, label='Start'))
    if world.goal is not None:
        legend.append(Line2D([], [], marker='*', linestyle='none', color=GOAL, label='Goal'))
    if world.dynamic_routes:
        legend.append(Line2D([], [], linestyle='-.', color=MOTION, label='Scheduled mover path'))
    for outcome in sorted({r.outcome for r in runs if len(r.trajectory)}):
        label, linestyle, marker = outcome_style(outcome)
        legend.append(Line2D([], [], color=INK, linestyle=linestyle, marker=marker,
                             markersize=4, label=label))
    if legend:
        figure.legend(handles=legend, loc='upper center', bbox_to_anchor=(.52, .15),
                      ncol=min(4, len(legend)), frameon=False, fontsize=8)
    _note(figure, world.note)


def _number(run, key):
    try:
        number = float(run.summary.get(key))
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _strip(ax, runs, modes, title, key):
    ax.set_title(title, loc='left', fontsize=10, color=INK)
    _style(ax, grid_axis='y')
    ax.set_xticks(range(len(modes)), [mode_style(mode)[0] for mode in modes])
    any_values = False
    for index, mode in enumerate(modes):
        samples = [(run, n) for run in runs if run.mode == mode
                   and (n := _number(run, key)) is not None]
        if not samples:
            ax.text(index, .5, '—', transform=ax.get_xaxis_transform(),
                    ha='center', color=MUTED)
            continue
        any_values = True
        values = [n for _, n in samples]
        _, color = mode_style(mode)
        offsets = np.linspace(-.18, .18, len(samples)) if len(samples) > 1 else [0]
        for (run, value), offset in zip(samples, offsets):
            _, _, marker = outcome_style(run.outcome)
            ax.scatter(index + offset, value, marker=marker, color=color,
                       s=22, alpha=.72, linewidths=.25, edgecolors='white', zorder=3)
        ax.hlines(median(values), index - .28, index + .28, color=INK,
                  linewidth=1.4, zorder=4)
    ax.set_xlim(-.55, len(modes) - .45)
    if not any_values:
        ax.set_yticks([])


def plot_metrics(figure, scenario, runs):
    """Show goal completion and the observed values from individual trials."""
    _heading(figure, f'{_name(scenario, runs)} · Trial metrics',
             f'{len(runs)} trials   •   Points show individual runs, lines show medians')
    modes = _modes(runs)
    if not modes:
        _empty(figure)
        return
    figure.subplots_adjust(left=.08, right=.97, top=.77, bottom=.16, hspace=.63, wspace=.34)
    axes = figure.subplots(2, 3).ravel()
    completion = axes[0]
    _style(completion, grid_axis='y')
    completion.set_title('Reached goal (%)', loc='left', fontsize=10, color=INK)
    completion.set_xticks(range(len(modes)), [mode_style(mode)[0] for mode in modes])
    completion.set_ylim(0, 121)
    completion.set_yticks([0, 25, 50, 75, 100])
    for index, mode in enumerate(modes):
        mode_runs = [run for run in runs if run.mode == mode]
        successes = sum(run.outcome == 'SUCCEEDED' for run in mode_runs)
        rate = 100 * successes / len(mode_runs)
        completion.bar(index, rate, width=.52, color=mode_style(mode)[1], zorder=3)
        completion.text(index, rate + 4, f'{successes}/{len(mode_runs)}',
                        color=INK, ha='center', va='bottom', fontsize=8)
    completion.set_xlim(-.55, len(modes) - .45)
    panels = [
        ('Elapsed simulation time (s)', 'elapsed_sim_seconds'),
        ('Distance driven (m)', 'trajectory_length_m'),
        ('Minimum LiDAR clearance (m)', 'minimum_observed_clearance_m'),
        ('Stuck events (count)', 'stuck_events'),
        ('Turn reversals (count)', 'turn_reversals'),
    ]
    for ax, (title, key) in zip(axes[1:], panels):
        _strip(ax, runs, modes, title, key)
    handles = []
    for outcome in sorted({r.outcome for r in runs}):
        label, _, marker = outcome_style(outcome)
        handles.append(Line2D([], [], marker=marker, color=INK, markersize=5,
                              linestyle='none', label=label))
    figure.legend(handles=handles, loc='upper center', bbox_to_anchor=(.52, .86),
                  ncol=min(4, len(handles)), frameon=False, fontsize=8)
    _note(figure, 'Elapsed times include unsuccessful and interrupted runs when available. '
          'LiDAR clearance is a distance estimate.')


def plot_batch(figure, groups):
    """Compare scenarios using goal rates and observed median metrics by planner."""
    runs = [run for group in groups.values() for run in group]
    _heading(figure, 'Navigation batch overview',
             f'{len(runs)} trials across {len(groups)} environments')
    modes = _modes(runs)
    if not modes:
        _empty(figure)
        return
    figure.subplots_adjust(left=.22, right=.97, top=.79, bottom=.13, wspace=.20, hspace=.53)
    axes = figure.subplots(2, 2).ravel()
    labels = [_name(name, group) for name, group in groups.items()]
    bars = .76 / len(modes)
    panels = [
        ('Reached goal', 'Trials (%)', None, False),
        ('Median time to goal', 'Simulation time (s)', 'elapsed_sim_seconds', True),
        ('Median distance driven', 'Distance (m)', 'trajectory_length_m', False),
        ('Median minimum LiDAR clearance', 'Clearance (m)', 'minimum_observed_clearance_m', False),
    ]
    for panel_index, (ax, (title, unit, key, successes_only)) in enumerate(zip(axes, panels)):
        _style(ax, grid_axis='x')
        ax.set_title(title, loc='left', fontsize=10, color=INK)
        ax.set_xlabel(unit)
        ax.set_yticks(range(len(labels)), labels if panel_index % 2 == 0 else [])
        ax.set_ylim(len(labels) - .5, -.5)
        for index, group in enumerate(groups.values()):
            for offset, mode in enumerate(modes):
                mode_runs = [run for run in group if run.mode == mode]
                successful = [run for run in mode_runs if run.outcome == 'SUCCEEDED']
                y = index + bars * (offset - (len(modes) - 1) / 2)
                color = mode_style(mode)[1]
                if key is None:
                    value = 100 * len(successful) / len(mode_runs) if mode_runs else None
                else:
                    sample = successful if successes_only else mode_runs
                    values = [val for run in sample if (val := _number(run, key)) is not None]
                    value = median(values) if values else None
                if value is None:
                    ax.text(.03, y, '—', transform=ax.get_yaxis_transform(),
                            color=MUTED, fontsize=8, va='center')
                    continue
                ax.barh(y, value, height=bars * .79, color=color, zorder=3)
                if key is None:
                    ax.annotate(f'{len(successful)}/{len(mode_runs)}', (value, y),
                                xytext=(3, 0), textcoords='offset points',
                                color=INK, fontsize=7, va='center')
        if key is None:
            ax.set_xlim(0, 117)
            ax.set_xticks([0, 25, 50, 75, 100])
    figure.legend(handles=[Patch(facecolor=mode_style(mode)[1], label=mode_style(mode)[0])
                           for mode in modes],
                  loc='upper center', bbox_to_anchor=(.53, .86), ncol=len(modes),
                  frameon=False, fontsize=8)
    _note(figure, 'Time to goal uses successful trials. A dash indicates a missing value.')
