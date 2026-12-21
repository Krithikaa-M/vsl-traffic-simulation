from math import isfinite
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from matplotlib.colors import Normalize, TwoSlopeNorm
from matplotlib.patches import Rectangle
from matplotlib.widgets import Slider, Button

from BP1_simulation import (compare, print_table, sweep, save_tables, car_rows, monte_carlo,
                            comparison_rows, save_pairs,
                            equilibrium, theory_wave_speed, theory_check, START_SPEED,
                            ROAD_LENGTH, SPEED_LIMIT,
                            FRONT_CARS, N_CARS, CAR_LENGTH, BRAKE_PLACE,
                            DT, TOTAL_TIME, LIMITS, STEP_LENGTH)

LABEL_CARS = [0, FRONT_CARS - 1, FRONT_CARS, N_CARS - 1]   # cars with a speed label
METRICS = ('Cars hit by the shockwave (< 60 km/h)', 'Shockwave duration (s)',
           'Total delay of all cars (s)')

PINK = '#813C5E'
TEXT = '#F2EFED'

plt.rcParams['font.family'] = ['Segoe UI', 'DejaVu Sans']

def car_color(i, acc):
    if i == 0:
        return TEXT          # lead car
    if acc < -2:
        return '#D58EAE'     # hard braking
    if i < FRONT_CARS:
        return '#B8B8B4'     # front group
    return '#82827E'         # rear group

def end_of_run(fixed, vsl):
    times = fixed['pass_time'] + vsl['pass_time']
    if None in times:
        return TOTAL_TIME
    return max(times)

def show_graphs(fixed, vsl, gap, brake):
    """Speed traces, sign history and run totals."""
    fig, axes = plt.subplot_mosaic([['speed', 'limit'], ['summary', 'summary']],
                                  figsize=(12, 8), layout='constrained')
    fig.suptitle(f'Selected run | Group gap {gap:g} m | Braking target {brake:g} km/h')
    names = ['Lead car', 'Last front car', 'First rear car', 'Last rear car']
    colors = ['black', 'tab:blue', 'tab:orange', 'tab:red']
    for car, name, color in zip(LABEL_CARS, names, colors):
        for result, style in ((fixed, '-'), (vsl, '--')):
            speeds = [frame[car] for frame in result['speeds']]
            axes['speed'].plot(result['times'], speeds, style, color=color)
        axes['speed'].plot([], [], color=color, label=name)
    axes['speed'].set(title='Speed of selected cars (dashed = VSL)',
                      xlabel='Time (s)', ylabel='Speed (km/h)')
    axes['speed'].legend(fontsize=9)

    axes['limit'].step(vsl['times'], vsl['limit'], where='post', color='tab:orange')
    axes['limit'].axvline(vsl['brake_start'], color='grey', linestyle=':', label='Lead car brakes')
    axes['limit'].set(title='Lowest posted VSL', xlabel='Time (s)', ylabel='Speed limit (km/h)',
                      ylim=(60, 115), yticks=LIMITS)
    axes['limit'].legend()
    end_time = end_of_run(fixed, vsl)
    for ax in (axes['speed'], axes['limit']):
        ax.set_xlim(0, end_time)
    axes['summary'].axis('off')
    axes['summary'].table(cellText=comparison_rows(fixed, vsl), colLabels=['Measurement', 'Fixed 110', 'VSL', 'VSL − fixed'],
                          cellLoc='left', colWidths=[0.58, 0.14, 0.14, 0.14], bbox=[0, 0, 1, 1])
    plt.show(block=False)

def show_time_space(fixed, vsl, gap, brake):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), sharex=True, sharey=True,
                             layout='constrained')
    fig.suptitle(f'Time–space diagrams | Group gap {gap:g} m | Braking target {brake:g} km/h')
    end_time = end_of_run(fixed, vsl)
    for row, key, cmap, scale, unit, extend in (
        (0, 'speeds', 'RdYlGn', Normalize(0, START_SPEED), 'Speed (km/h)', 'max'),
        (1, 'accs', 'RdBu', TwoSlopeNorm(vmin=-3, vcenter=0, vmax=1),
         'Acceleration (m/s²)', 'min'),
    ):
        for col, result, name in ((0, fixed, 'Fixed 110'), (1, vsl, 'Automatic VSL')):
            ax = axes[row][col]
            times, places, values = [], [], []
            for k in range(0, len(result['times']), 2):
                if result['times'][k] > end_time:
                    break
                for i, position in enumerate(result['positions'][k]):
                    if 0 <= position <= ROAD_LENGTH:
                        times.append(result['times'][k])
                        places.append(position / 1000)
                        values.append(result[key][k][i])
            ax.set_facecolor('#eeeeee')
            dots = ax.scatter(times, places, c=values, cmap=cmap, norm=scale,
                              s=3, linewidths=0)
            if row == 0:
                hits = result['hits']
                if hits:
                    hit_times, hit_places, _ = zip(*hits)
                    ax.plot(hit_times, [x / 1000 for x in hit_places], 'k.-', markersize=3,
                            label='First drop below 60 km/h')
                    ax.legend(loc='lower right', fontsize=8)
            ax.set(title=name, xlim=(0, end_time), ylim=(0, ROAD_LENGTH / 1000))
        axes[row][0].set_ylabel('Road position (km)')
        colorbar = fig.colorbar(dots, ax=axes[row], label=unit, extend=extend)
        colorbar.solids.set_rasterized(False)
    for ax in axes[1]:
        ax.set_xlabel('Time (s)')
    plt.show(block=False)

def show_differences(cars, gap, brake):
    fig, axes = plt.subplots(3, 1, figsize=(11, 8), sharex=True, layout='constrained')
    fig.suptitle(f'Per-car difference (VSL − fixed) | Gap {gap:g} m | Target {brake:g} km/h')
    ids = [row[0] for row in cars]
    for ax, col, label in zip(axes, (8, 2, 4), ('Delay (s)', 'Minimum speed (km/h)',
                                              'Hardest braking (m/s²)')):
        differences = [row[col + 1] - row[col] for row in cars]
        ax.axhline(0, color='0.5', linewidth=0.8)
        ax.axvspan(FRONT_CARS - 0.5, N_CARS - 0.5, color='tab:orange', alpha=0.10)
        ax.plot(ids, differences, 'o-', color='tab:blue', markersize=3)
        ax.set_ylabel(label)
    axes[-1].set(xlabel='Car ID (shaded area = rear group)', xlim=(-0.5, N_CARS - 0.5))
    plt.show(block=False)

def show_sweep(rows, gap):
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.5), sharex=True, layout='constrained')
    fig.suptitle(f'Braking target sweep | Group gap {gap:g} m')
    targets = [row[0] for row in rows]
    for ax, metric, label in zip(axes, METRICS, ('Cars hit', 'Shockwave duration (s)',
                                               'Total delay (s)')):
        ax.plot(targets, [row[1][metric] for row in rows], 'o-', label='Fixed 110')
        ax.plot(targets, [row[2][metric] for row in rows], 'o--', label='Automatic VSL')
        ax.set(xlabel='Braking target (km/h)', ylabel=label, xticks=range(0, 100, 30))
        ax.grid(axis='y', alpha=0.2)
    axes[0].legend()
    plt.show(block=False)

def show_monte_carlo(rows, gap, brake):
    fig, axes = plt.subplots(1, 3, figsize=(12, 4.5), layout='constrained')
    fig.suptitle(f'Monte Carlo | {len(rows)} pairs | Gap {gap:g} m | Target {brake:g} km/h')
    fixed_mean, vsl_mean, counts = {}, {}, {}
    for name in rows[0][1]:
        fixed, vsl = [], []
        for _, a, b in rows:
            if isfinite(a[name]) and isfinite(b[name]):  # Keep complete pairs only.
                fixed.append(a[name])
                vsl.append(b[name])
        n = len(fixed)
        counts[name] = n
        fixed_mean[name] = vsl_mean[name] = float('nan')
        if n:
            fixed_mean[name], vsl_mean[name] = sum(fixed) / n, sum(vsl) / n
        if name in METRICS:
            ax = axes[METRICS.index(name)]
            ax.boxplot([fixed, vsl], showmeans=True)
            ax.set(xticks=[1, 2], xticklabels=['Fixed 110', 'VSL'], ylabel=name,
                   title=f'Means: {fixed_mean[name]:.1f} / {vsl_mean[name]:.1f} | n={n}')
    save_pairs('BP1_monte_carlo.csv', rows + [['Mean', fixed_mean, vsl_mean],
                                            ['Valid pairs', counts, counts]],
               f'Seed (gap {gap:g} m; target {brake:g} km/h)')
    plt.show(block=False)
    print('Saved BP1_monte_carlo.csv')

def show_heatmap():
    gaps = range(50, 501, 50)
    targets = range(0, 100, 10)
    reductions = []
    metric = 'Shockwave duration (s)'
    for gap in gaps:
        print(f'Heatmap: group gap {gap} m of 500 m', flush=True)
        for_target = []
        for _, fixed, vsl in sweep(gap):
            for_target.append(fixed[metric] - vsl[metric])
        reductions.append(for_target)

    scale = max(1, max(abs(value) for row in reductions for value in row))
    fig, ax = plt.subplots(figsize=(9, 6), layout='constrained')
    tiles = ax.pcolormesh(targets, gaps, reductions, shading='nearest', cmap='RdBu',
                          vmin=-scale, vmax=scale)
    ax.set(title='Change in shockwave duration across group gaps and braking targets',
           xlabel='Lead car braking target (km/h)', ylabel='Initial gap between groups (m)',
           xticks=targets, yticks=gaps)
    colorbar = fig.colorbar(tiles, ax=ax, label='Duration saved (fixed − VSL, s)')
    colorbar.solids.set_rasterized(False)
    plt.show(block=False)

def show_theory(fixed, vsl, check_rows, gap, brake):
    """Second window: does the simulation agree with the theory (4.1, 4.2)?"""
    fig, axes = plt.subplots(1, 2, figsize=(13, 5), layout='constrained')
    fig.suptitle('Model validation')

    # related to the fundamental diagram: the IDM curve and the detector measurements
    ax = axes[0]
    for result, name, color in [(fixed, 'Detectors, fixed 110', 'tab:blue'),
                                (vsl, 'Detectors, VSL', 'tab:orange')]:
        if result['points']:
            densities, flows = zip(*result['points'])
            ax.scatter(densities, flows, s=8, alpha=0.3, color=color, label=name)
    densities, flows = [], []
    for speed in range(0, 110):
        _, density, flow = equilibrium(speed)
        densities.append(density)
        flows.append(flow)
    ax.plot(densities, flows, color='black', label='IDM theory (eq. 1, 3, 4)')
    _, rho1, q1 = equilibrium(START_SPEED)
    _, rho2, q2 = equilibrium(0)
    w = round(theory_wave_speed(0), 1)
    ax.plot([rho1, rho2], [q1, q2], 'r--o', label=f'Stop to 0: slope w = {w} km/h')
    ax.set(title=f'A. Flow vs density (gap {gap:g} m, target {brake:g} km/h)',
           xlabel='Density (vehicles/km)', ylabel='Flow (vehicles/h)')
    ax.legend(fontsize=8)

    # related to the shockwave speed: simulation vs eq. 2 for longer and longer stops
    ax = axes[1]
    stops, measured = zip(*check_rows)
    ax.plot(stops, measured, 'o-', color='tab:blue', label='Measured in the simulation')
    ax.axhline(w, color='red', linestyle='--', label=f'Theory, eq. 2 ({w} km/h)')
    ax.axhline(0, color='grey', linewidth=0.5)
    ax.set(title='B. Stopping-time check (fixed 110, group gap 200 m)',
           xlabel='Time the lead car brakes + stays stopped (s)',
           ylabel='Shockwave speed (km/h, - = backwards)')
    ax.legend(fontsize=8)
    plt.show(block=False)

def run_gui():
    fig = plt.figure(figsize=(13, 7.5))
    fig.suptitle('BP1 | one lane, two groups: fixed 110 km/h vs automatic VSL')

    #two views of the same single-lane road.
    roads = [fig.add_axes([0.06, 0.70, 0.9, 0.15]),
             fig.add_axes([0.06, 0.44, 0.9, 0.15])]
    titles = ['A. Fixed speed limit 110 km/h', 'B. Automatic variable speed limit']
    boxes, labels = [[], []], [[], []]
    status = []
    for r in range(2):
        ax = roads[r]
        ax.set(ylim=(0, 1), yticks=[])
        ax.set_title(titles[r], loc='left', color=TEXT)
        ax.axvline(BRAKE_PLACE, color='#B2B2AE', linestyle=':')
        if r == 1:
            zone = Rectangle((0, 0), 0, 1, color=PINK, alpha=0.35)
            ax.add_patch(zone)
        for _ in range(N_CARS):
            box = Rectangle((0, 0.35), CAR_LENGTH, 0.3)
            ax.add_patch(box)
            boxes[r].append(box)
        for _ in LABEL_CARS:
            labels[r].append(ax.text(0, 0.72, '', fontsize=8, ha='center', clip_on=True))
        status.append(ax.text(1, 1.05, '', transform=ax.transAxes, ha='right'))
    roads[1].set_xlabel('Position on the road (m)')
    fig.text(0.06, 0.34, 'White = lead car   Silver = front group   Gray = rear group\n'
             'Light pink = hard braking   Dotted line = braking point   Pink area = VSL zone',
             fontsize=9, va='center')

    #controls
    gap_slider = Slider(fig.add_axes([0.22, 0.25, 0.4, 0.03]),
                        'Gap between groups (m)', 50, 500, valinit=200, valstep=25)
    brake_slider = Slider(fig.add_axes([0.22, 0.19, 0.4, 0.03]),
                          'Lead car brakes to (km/h)', 0, 90, valinit=0, valstep=10)
    time_slider = Slider(fig.add_axes([0.22, 0.13, 0.4, 0.03]),
                         'Time (s)', 0, TOTAL_TIME, valinit=0, valstep=DT)
    run_button = Button(fig.add_axes([0.72, 0.23, 0.2, 0.05]), 'Run / Reset')
    play_button = Button(fig.add_axes([0.72, 0.16, 0.2, 0.05]), 'Play / Pause')
    graph_button = Button(fig.add_axes([0.72, 0.09, 0.2, 0.05]), 'Open Graphs')

    heatmap_button = Button(fig.add_axes([0.72, 0.02, 0.2, 0.05]), 'Parameter Heatmap')
    monte_button = Button(fig.add_axes([0.22, 0.02, 0.4, 0.05]), 'Monte Carlo (200 pairs)')
    fig.set_facecolor('#191918')

    for ax in roads:
        ax.set_facecolor('#242423')
        ax.tick_params(colors=TEXT)
        ax.xaxis.label.set_color(TEXT)
        for border in ax.spines.values():
            border.set_color('#686865')

    for label in fig.texts + status + labels[0] + labels[1]:
        label.set_color(TEXT)

    for slider in (gap_slider, brake_slider, time_slider):
        slider.track.set_facecolor('#484846')
        slider.poly.set_facecolor(PINK)
        slider.vline.set_visible(False)
        slider.label.set_color(TEXT)
        slider.valtext.set_color(TEXT)

    for button in (run_button, play_button, graph_button, heatmap_button, monte_button):
        button.color = '#30302F'
        button.hovercolor = '#454543'
        button.ax.set_facecolor(button.color)
        button.label.set_color(TEXT)
        for border in button.ax.spines.values():
            border.set_color('#686865')

    run_button.color = PINK
    run_button.hovercolor = '#995173'
    run_button.ax.set_facecolor(PINK)
    state = {'frame': 0, 'playing': False, 'gap': gap_slider.val, 'brake': brake_slider.val}
    state['fixed'], state['vsl'] = compare(state['gap'], state['brake'])
    print_table(state['fixed'], state['vsl'])

    def draw_frame():
        k = state['frame']
        results = [state['fixed'], state['vsl']]

        #Camera: 1500 m wide. It starts 1100 m before the braking place and
        #follows the last car when that car drives on.
        last_car = min(state['fixed']['positions'][k][-1], state['vsl']['positions'][k][-1])
        left = min(max(BRAKE_PLACE - 1100, last_car - 200), ROAD_LENGTH - 1500)
        for r in range(2):
            roads[r].set_xlim(left, left + 1500)
            result = results[r]
            positions, accs, speeds = result['positions'][k], result['accs'][k], result['speeds'][k]
            for i in range(N_CARS):
                boxes[r][i].set_x(positions[i] - CAR_LENGTH)
                boxes[r][i].set_color(car_color(i, accs[i]))
            for j in range(4):
                car = LABEL_CARS[j]
                height = 0.72 + (j % 2) * 0.13      # every other label higher
                labels[r][j].set_position((positions[car], height))
                labels[r][j].set_text(round(speeds[car]))

        #VSL zone is from the first sign to the tail of the jam.
        limit = state['vsl']['limit'][k]
        tail = state['vsl']['tail'][k]
        steps = LIMITS.index(limit)
        zone.set_x(tail - steps * STEP_LENGTH)
        zone.set_width(steps * STEP_LENGTH)

        time = round(state['fixed']['times'][k], 1)
        status[0].set_text(f't = {time} s    limit 110 km/h everywhere')
        if limit < SPEED_LIMIT:
            status[1].set_text(f't = {time} s    VSL ON: {limit} km/h just before the jam')
        else:
            status[1].set_text(f't = {time} s    VSL off (110 km/h)')

    def on_time(value):
        state['frame'] = round(value / DT)
        draw_frame()
        fig.canvas.draw_idle()

    def on_run(event):
        state['gap'], state['brake'] = gap_slider.val, brake_slider.val
        state['fixed'], state['vsl'] = compare(state['gap'], state['brake'])
        print_table(state['fixed'], state['vsl'])
        state['playing'] = False
        time_slider.set_val(0)

    def on_play(event):
        state['playing'] = not state['playing']

    def on_graphs(event):
        state['playing'] = False
        fixed, vsl = state['fixed'], state['vsl']
        gap, brake = state['gap'], state['brake']
        show_time_space(fixed, vsl, gap, brake)
        show_graphs(fixed, vsl, gap, brake)
        cars = car_rows(fixed, vsl)
        show_differences(cars, gap, brake)
        print(f'Running the 10 braking targets for group gap {gap:g} m ...', flush=True)
        rows = sweep(gap)
        show_sweep(rows, gap)
        show_theory(fixed, vsl, theory_check(), gap, brake)
        save_tables(fixed, vsl, rows, cars)
        print('Saved BP1_summary.csv, BP1_cars.csv and BP1_sweep.csv')

    def on_heatmap(event):
        state['playing'] = False
        print('Running 100 gap and braking target combinations ...', flush=True)
        show_heatmap()

    def on_monte_carlo(event):
        state['playing'] = False
        gap, brake = state['gap'], state['brake']
        rows = monte_carlo(gap, brake)
        show_monte_carlo(rows, gap, brake)

    def advance(tick):
        """Called 20 times per second. Moves 0.3 s forward (6x real time)."""
        if state['playing']:
            last = len(state['fixed']['times']) - 1
            frame = min(state['frame'] + 3, last)
            last_car = min(state['fixed']['positions'][frame][-1],
                           state['vsl']['positions'][frame][-1])
            if frame == last or last_car > ROAD_LENGTH:
                state['playing'] = False   # every car has left the road
            time_slider.set_val(frame * DT)  # this also calls on_time

    time_slider.on_changed(on_time)
    run_button.on_clicked(on_run)
    play_button.on_clicked(on_play)
    graph_button.on_clicked(on_graphs)
    heatmap_button.on_clicked(on_heatmap)
    monte_button.on_clicked(on_monte_carlo)

    draw_frame()
    animation = FuncAnimation(fig, advance, interval=50, cache_frame_data=False)
    plt.show()


if __name__ == '__main__':
    run_gui()
