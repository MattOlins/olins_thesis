"""Browse recorded navigation trials with Tk or export Matplotlib figures."""

import argparse
from pathlib import Path

from matplotlib.figure import Figure

from result_plots import plot_batch, plot_metrics, plot_trajectories
from run_data import RESULTS_ROOT, batches, load_batch, load_world


PLANNER_NAMES = {'vfh': 'VFH', 'vfh_astar': 'VFH+A*'}
TABS = ('Trajectories', 'Environment metrics', 'Batch overview')


def export_graphs(groups, output):
    """Write two graphs per environment and one batch overview."""
    output = output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    paths = [output / 'batch_overview.png']
    for scenario in groups:
        paths.extend(output / f'{scenario}_{suffix}.png'
                     for suffix in ('trajectories', 'metrics'))
    for path in paths:
        if path.exists():
            raise FileExistsError(f'Graph already exists: {path}')
    figure = Figure(figsize=(11, 7))
    plot_batch(figure, groups)
    figure.savefig(paths[0], dpi=180)
    for scenario, runs in groups.items():
        plot_trajectories(figure, scenario, runs, load_world(runs))
        figure.savefig(output / f'{scenario}_trajectories.png', dpi=180)
        plot_metrics(figure, scenario, runs)
        figure.savefig(output / f'{scenario}_metrics.png', dpi=180)
    return paths


def run_gui(results_root, initial_batch):
    """Open the desktop browser for recorded trials."""
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk

    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg, NavigationToolbar2Tk

    class ResultsViewer(ttk.Frame):
        def __init__(self, window):
            super().__init__(window, padding=12)
            self.batch_paths = []
            self.batch_path = None
            self.groups = {}
            self.runs = []
            self.world = None
            self.scenario = tk.StringVar()
            self.status = tk.StringVar()
            self.details = tk.StringVar(value='Select a trial to highlight its path.')
            self.pack(fill='both', expand=True)
            self.columnconfigure(0, weight=1)
            self.rowconfigure(1, weight=1)
            self.build_controls()
            self.build_content()
            ttk.Label(self, textvariable=self.status).grid(row=2, column=0, sticky='w',
                                                           pady=(8, 0))
            self.refresh_batches(initial_batch)

        def build_controls(self):
            controls = ttk.Frame(self)
            controls.grid(row=0, column=0, sticky='ew', pady=(0, 10))
            controls.columnconfigure(1, weight=1)
            ttk.Label(controls, text='Batch').grid(row=0, column=0, padx=(0, 6))
            self.batch_box = ttk.Combobox(controls, state='readonly', width=27)
            self.batch_box.grid(row=0, column=1, sticky='ew')
            self.batch_box.bind('<<ComboboxSelected>>', self.change_batch)
            ttk.Button(controls, text='Browse…', command=self.browse).grid(
                row=0, column=2, padx=(6, 10))
            ttk.Label(controls, text='Environment').grid(row=0, column=3, padx=(0, 6))
            self.environment_box = ttk.Combobox(
                controls, textvariable=self.scenario, state='readonly', width=22)
            self.environment_box.grid(row=0, column=4)
            self.environment_box.bind('<<ComboboxSelected>>', self.change_environment)
            ttk.Button(controls, text='Reload', command=self.reload).grid(
                row=0, column=5, padx=(10, 0))

        def build_content(self):
            panes = ttk.Panedwindow(self, orient='horizontal')
            panes.grid(row=1, column=0, sticky='nsew')
            listing = ttk.Frame(panes, padding=(0, 0, 8, 0))
            listing.columnconfigure(0, weight=1)
            listing.rowconfigure(1, weight=1)
            ttk.Label(listing, text='Trials').grid(row=0, column=0, sticky='w',
                                                   pady=(4, 6))
            self.trials = ttk.Treeview(
                listing, columns=('planner', 'trial', 'outcome'), show='headings',
                selectmode='browse', height=15)
            for column, label, width in (
                ('planner', 'Planner', 77), ('trial', 'Trial', 45),
                ('outcome', 'Outcome', 90),
            ):
                self.trials.heading(column, text=label)
                self.trials.column(column, width=width, stretch=False)
            self.trials.grid(row=1, column=0, sticky='nsew')
            scroll = ttk.Scrollbar(listing, orient='vertical', command=self.trials.yview)
            scroll.grid(row=1, column=1, sticky='ns')
            self.trials.configure(yscrollcommand=scroll.set)
            self.trials.bind('<<TreeviewSelect>>', self.change_trial)
            ttk.Label(listing, textvariable=self.details, wraplength=215,
                      justify='left').grid(row=2, column=0, columnspan=2, sticky='nw',
                                           pady=(10, 3))
            ttk.Button(listing, text='Show all trials', command=self.clear_selection).grid(
                row=3, column=0, sticky='w')
            panes.add(listing, weight=0)

            self.notebook = ttk.Notebook(panes)
            panes.add(self.notebook, weight=1)
            self.figures, self.canvases, self.toolbars = [], [], []
            for title in TABS:
                frame = ttk.Frame(self.notebook)
                self.notebook.add(frame, text=title)
                figure = Figure(figsize=(8.8, 5.8))
                canvas = FigureCanvasTkAgg(figure, master=frame)
                toolbar = NavigationToolbar2Tk(canvas, frame, pack_toolbar=False)
                toolbar.pack(side='bottom', fill='x')
                canvas.get_tk_widget().pack(fill='both', expand=True)
                self.figures.append(figure)
                self.canvases.append(canvas)
                self.toolbars.append(toolbar)
            self.notebook.bind('<<NotebookTabChanged>>', self.redraw)

        def refresh_batches(self, selected):
            self.batch_paths = batches(results_root)
            if selected is not None and selected not in self.batch_paths:
                self.batch_paths.insert(0, selected)
            self.batch_box['values'] = [path.name for path in self.batch_paths]
            if self.batch_paths:
                selected = selected or self.batch_paths[0]
                self.batch_box.current(self.batch_paths.index(selected))
                self.open_batch(selected)
            else:
                self.status.set(f'No recorded batches found under {results_root}')
                self.redraw()

        def change_batch(self, _event):
            index = self.batch_box.current()
            if index >= 0:
                self.open_batch(self.batch_paths[index])

        def browse(self):
            path = filedialog.askdirectory(title='Select a recorded batch',
                                           initialdir=self.batch_path or results_root)
            if path:
                self.refresh_batches(Path(path).resolve())

        def reload(self):
            self.refresh_batches(self.batch_path)

        def open_batch(self, path):
            try:
                groups = load_batch(path)
            except (OSError, ValueError) as error:
                messagebox.showerror('Could not open batch', str(error))
                return
            self.batch_path = path
            self.groups = groups
            environments = list(groups)
            self.environment_box['values'] = environments
            if self.scenario.get() not in environments:
                self.scenario.set(environments[0] if environments else '')
            self.change_environment()

        def change_environment(self, _event=None):
            name = self.scenario.get()
            self.runs = self.groups.get(name, [])
            self.world = load_world(self.runs) if self.runs else None
            self.trials.delete(*self.trials.get_children())
            for index, run in enumerate(self.runs):
                self.trials.insert('', 'end', iid=str(index), values=(
                    PLANNER_NAMES.get(run.mode, run.mode), run.trial,
                    run.outcome.replace('_', ' ').title(),
                ))
            self.details.set('Select a trial to highlight its path.')
            count = sum(len(runs) for runs in self.groups.values())
            if self.batch_path is not None:
                self.status.set(f'{len(self.runs)} trials in {name or "environment"}'
                                f'  •  {count} in {self.batch_path.name}')
            self.redraw()

        def selected_run(self):
            rows = self.trials.selection()
            return self.runs[int(rows[0])] if rows else None

        def change_trial(self, _event=None):
            run = self.selected_run()
            if run is None:
                self.details.set('Select a trial to highlight its path.')
            else:
                reason = (run.summary.get('reason') or run.outcome).replace('_', ' ')
                elapsed = run.summary.get('elapsed_sim_seconds')
                distance = run.summary.get('trajectory_length_m')
                fields = [reason]
                for value, unit in ((elapsed, 'sim s'), (distance, 'm driven')):
                    if value not in (None, ''):
                        fields.append(f'{float(value):.2f} {unit}')
                self.details.set('\n'.join(fields))
            if self.notebook.index('current') == 0:
                self.redraw()

        def clear_selection(self):
            self.trials.selection_remove(*self.trials.selection())
            self.change_trial()

        def redraw(self, _event=None):
            index = self.notebook.index('current')
            figure = self.figures[index]
            if not self.runs:
                figure.clear()
                axis = figure.subplots()
                axis.set_axis_off()
                axis.text(.5, .5, 'Open a batch to view recorded trials.',
                          ha='center', va='center', transform=axis.transAxes)
            elif index == 0:
                plot_trajectories(figure, self.scenario.get(), self.runs, self.world,
                                  self.selected_run())
            elif index == 1:
                plot_metrics(figure, self.scenario.get(), self.runs)
            else:
                plot_batch(figure, self.groups)
            self.toolbars[index].update()
            self.canvases[index].draw_idle()

    root = tk.Tk()
    root.title('Navigation Results')
    root.geometry('1220x800')
    root.minsize(880, 630)
    ResultsViewer(root)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--results-root', type=Path, default=RESULTS_ROOT,
                        help='Directory containing recorded batches')
    parser.add_argument('--batch', type=Path, help='Batch directory, defaults to the latest')
    parser.add_argument('--export', type=Path,
                        help='Write PNG graphs to this directory without opening the GUI')
    args = parser.parse_args()
    results_root = args.results_root.expanduser().resolve()
    batch = args.batch.expanduser().resolve() if args.batch is not None else None
    if batch is not None and not batch.is_dir():
        parser.error(f'batch directory does not exist: {batch}')
    if args.export is None:
        run_gui(results_root, batch)
        return
    if batch is None:
        available = batches(results_root)
        if not available:
            parser.error(f'no recorded batches under {results_root}')
        batch = available[0]
    try:
        groups = load_batch(batch)
        if not groups:
            parser.error(f'no completed trial records in {batch}')
        paths = export_graphs(groups, args.export.expanduser())
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(f'Exported {len(paths)} graphs from {batch.name} to {paths[0].parent}')


if __name__ == '__main__':
    main()
