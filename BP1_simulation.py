from math import ceil
import random

#road and cars
ROAD_LENGTH = 8000  # m
SPEED_LIMIT = 110  # km/h
START_SPEED = 100 # km/h
FRONT_CARS = 10
REAR_CARS = 40
N_CARS = FRONT_CARS + REAR_CARS
CAR_LENGTH = 5.0 # m
LEAD_START = 4200  # m, start position of the lead car

#time
DT = 0.1 # s
TOTAL_TIME = 360 # s

#IDM parameters (fromtypical motorway values, referenced in report)
A_MAX = 1.0   # m/s^2, maximum acceleration
B_COMF = 2.0 # m/s^2, comfortable braking
S0 = 2.0    # m, gap when standing still
T_GAP = 1.0  # s, safe time gap

#disturbance.... the lead car brakes at 5 km and drives on after 20 s
BRAKE_PLACE = 5000 # m
BRAKE_RATE = 3.0 # m/s^2
BRAKE_TIME = 20 # s

#implementation of the automatic VSL
SECTION = 250 # m, detector sections
DETECTOR_STEPS = 10 # steps between readings (1 s with the default DT)
SLOW_SPEED = 60# km/h, a section is congested below this
DELAY = 5  # s, detection delay
SIGN_STEP_TIME = 5   # s, signs change at most one step per 5 s
LIMITS = [110, 95, 85, 70]
STEP_LENGTH = 500  # m, length of each sign step before the jam

def idm(speed, speed_ahead, gap, desired, T=T_GAP, a=A_MAX, b=B_COMF):
    """here the IDM acceleration (m/s2). gap = None means an empty road ahead."""
    free_road = 1 - (speed / desired) ** 4
    if gap is None:
        return a * free_road
    wanted_gap = S0 + max(0, speed * T + speed * (speed - speed_ahead)
                          / (2 * (a * b) ** 0.5))
    return a * (free_road - (wanted_gap / max(gap, 0.1)) ** 2)

def equilibrium(speed_kmh, T=T_GAP, v0=SPEED_LIMIT):
    """setting the IDM acceleration to zero at equal speeds to find the equilibrium gap.
    Density = 1000 / (gap + car length); flow = density * speed (q = rho * v)."""
    v = speed_kmh / 3.6
    gap = (S0 + v * T) / (1 - (speed_kmh / v0) ** 4) ** 0.5
    density = 1000 / (gap + CAR_LENGTH)
    flow = density * speed_kmh
    return gap, density, flow

def theory_wave_speed(brake_target):
    """shockwave eq: w = (q2 - q1) / (rho2 - rho1), using the two equilibrium states."""
    _, rho1, q1 = equilibrium(START_SPEED)
    _, rho2, q2 = equilibrium(brake_target)
    return (q2 - q1) / (rho2 - rho1)

def start_positions(group_gap):
    """addinsg the equillibrium spacing within each group; group boundary uses group_gap."""
    spacing = equilibrium(START_SPEED)[0] + CAR_LENGTH
    positions = []
    for i in range(FRONT_CARS):
        positions.append(LEAD_START - i * spacing)
    first_rear = positions[-1] - CAR_LENGTH - group_gap
    for i in range(REAR_CARS):
        positions.append(first_rear - i * spacing)
    return positions

def detect(positions, speeds):
    """a 250 m section is congested if at least 2 cars average below 60 km/h.
    goal is to Return slowest congested speed, upstream jam boundary and density/flow points."""
    count = [0] * (ROAD_LENGTH // SECTION)
    total = [0.0] * (ROAD_LENGTH // SECTION)
    for i in range(N_CARS):
        s = int(positions[i] // SECTION)
        if 0 <= s < len(count):
            count[s] += 1
            total[s] += speeds[i] * 3.6
    slowest = None
    tail = None
    points = []
    for s in range(len(count)):
        if count[s] >= 2:
            density = count[s] / (SECTION / 1000)          # rho = N / L
            points.append([density, density * total[s] / count[s]])
            mean_speed = total[s] / count[s]
            if mean_speed < SLOW_SPEED:
                if tail is None:
                    tail = s * SECTION
                if slowest is None or mean_speed < slowest:
                    slowest = mean_speed
    return slowest, tail, points

def choose_limit(slowest):
    """basically showing that the slower the jam, the lower the limit in front of it."""
    if slowest is None:
        return SPEED_LIMIT
    if slowest < 30:
        return 70
    if slowest < 45:
        return 85
    return 95

def limit_at(x, vsl):
    """the speed limit at x: signs step down every 500 m towards the jam."""
    if vsl['limit'] == SPEED_LIMIT or x > vsl['tail']:
        return SPEED_LIMIT
    level = LIMITS.index(vsl['limit']) - int((vsl['tail'] - x) // STEP_LENGTH)
    if level <= 0:
        return SPEED_LIMIT
    return LIMITS[level]

def simulate(group_gap=200, brake_target=0, use_vsl=False, stop_time=BRAKE_TIME, seed=None):
    """calculates the whole experiment. brake_target=None: no disturbance.
    stop_time = how long the lead car brakes and stays slow (s)."""
    #the same seed = same drivers and starting positions in all three runs.
    drivers = [(T_GAP, A_MAX, B_COMF, SPEED_LIMIT)] * N_CARS
    if seed is None:
        positions = start_positions(group_gap)
    else:
        rng = random.Random(seed)
        positions = [LEAD_START]
        for i in range(1, N_CARS):
            T = rng.uniform(0.9, 1.1)
            a = rng.uniform(0.9, 1.1)
            b = rng.uniform(1.8, 2.2)
            v0 = rng.uniform(105, 115)
            drivers[i] = (T, a, b, v0)
            gap = group_gap
            if i != FRONT_CARS:
                gap = equilibrium(START_SPEED, T, min(v0, SPEED_LIMIT))[0]
            positions.append(positions[-1] - CAR_LENGTH - gap)
    speeds = [START_SPEED / 3.6] * N_CARS
    vsl = {'limit': SPEED_LIMIT, 'tail': 0, 'last_change': -100}
    readings = []
    #rounds up so the controller never uses a reading newer than DELAY.
    delay_readings = ceil(DELAY / (DETECTOR_STEPS * DT))
    brake_start = None
    pass_time = [None] * N_CARS  # time each car reaches the end
    min_gap = 1000.0
    result = {'times': [], 'positions': [], 'speeds': [], 'accs': [],
              'limit': [], 'tail': [], 'points': []}

    for step in range(int(TOTAL_TIME / DT) + 1):
        time = step * DT

        #the ddisturbance starts when the lead car reaches BRAKE_PLACE (5 km).
        if brake_target is not None and brake_start is None and positions[0] >= BRAKE_PLACE:
            brake_start = time

        #this records a "snapshot", then give VSL the delayed reading.
        if step % DETECTOR_STEPS == 0:
            slowest, tail, points = detect(positions, speeds)
            if use_vsl:
                readings.append([slowest, tail])
            result['points'].extend(points)
            if use_vsl and len(readings) > delay_readings:
                slowest, tail = readings[-1 - delay_readings]
                target = choose_limit(slowest)
                if tail is not None:
                    vsl['tail'] = tail
                if target != vsl['limit'] and time - vsl['last_change'] >= SIGN_STEP_TIME:
                    level = LIMITS.index(vsl['limit'])
                    if target < vsl['limit']:
                        vsl['limit'] = LIMITS[level + 1] # one step down
                    else:
                        vsl['limit'] = LIMITS[level - 1]  # one step up
                    vsl['last_change'] = time

        #acceleration of every car (IDM).
        accs = []
        for i in range(N_CARS):
            T, a, b, v0 = drivers[i]
            desired = min(v0, limit_at(positions[i], vsl)) / 3.6
            if i == 0:
                acc = idm(speeds[0], 0, None, desired, T, a, b)
                if brake_start is not None and time < brake_start + stop_time:
                    acc = 0.0
                    if speeds[0] > brake_target / 3.6:
                        acc = -BRAKE_RATE
            else:
                gap = positions[i - 1] - CAR_LENGTH - positions[i]
                acc = idm(speeds[i], speeds[i - 1], gap, desired, T, a, b)
            accs.append(acc)

        #saves this moment (speeds in km/h).
        speeds_kmh = []
        for v in speeds:
            speeds_kmh.append(v * 3.6)
        result['times'].append(time)
        result['positions'].append(positions[:])
        result['speeds'].append(speeds_kmh)
        result['accs'].append(accs)
        result['limit'].append(vsl['limit'])
        result['tail'].append(vsl['tail'])

        #moves front to back so each gap uses two updated positions.
        for i in range(N_CARS):
            new_speed = max(0.0, speeds[i] + accs[i] * DT)
            #uses the average of the old and new speeds over this step.
            positions[i] += (speeds[i] + new_speed) / 2 * DT
            speeds[i] = new_speed
            if pass_time[i] is None and positions[i] >= ROAD_LENGTH:
                pass_time[i] = time + DT # the update reaches the end of the step
            if i > 0:
                min_gap = min(min_gap, positions[i - 1] - CAR_LENGTH - positions[i])

    result['brake_start'] = brake_start
    result['pass_time'] = pass_time
    result['min_gap'] = min_gap
    return result

def shockwave(result):
    """used to follow consecutive cars below 60 km/h; stop at the first unaffected car.
    Return [first time below, position at first drop, last time below] per car."""
    hits = []
    for i in range(1, N_CARS):
        first = None
        last = None
        for k in range(len(result['times'])):
            if result['speeds'][k][i] < SLOW_SPEED:
                if first is None:
                    first = k
                last = k
        if first is None:
            break
        hits.append([result['times'][first], result['positions'][first][i],
                     result['times'][last]])
    return hits

def measured_wave_speed(hits):
    """the slope from first to last hit car (km/h); negative means upstream."""
    if len(hits) < 2 or hits[-1][0] == hits[0][0]:
        return float('nan')  # No measurable slope.
    return (hits[-1][1] - hits[0][1]) / (hits[-1][0] - hits[0][0]) * 3.6

def measure(result, reference, brake_target):
    """the numbers we compare. reference = the same run without braking."""
    hits = shockwave(result)
    result['hits'] = hits
    duration = 0
    for hit in hits:
        duration = max(duration, hit[2] - hits[0][0])
    # scans each car once for braking events and the per-car table.
    rear_min, strong_brakes, affected = float('inf'), 0, 0
    result['lowest'], result['hardest'], result['car_delays'] = [], [], []
    for i in range(N_CARS):
        low, hard = result['speeds'][0][i], min(0.0, result['accs'][0][i])
        for k in range(1, len(result['times'])):
            speed, acc = result['speeds'][k][i], result['accs'][k][i]
            low, hard = min(low, speed), min(hard, acc)
            if i >= FRONT_CARS:
                rear_min = min(rear_min, speed)
            if i > 0 and acc < -3 and result['accs'][k - 1][i] >= -3:
                strong_brakes += 1
        if i > 0 and low < SLOW_SPEED:
            affected += 1
        result['lowest'].append(low)
        result['hardest'].append(hard)
        end, ref = result['pass_time'][i], reference['pass_time'][i]
        delay = float('nan')  # undefined if either car has not finished.
        if end is not None and ref is not None:
            delay = end - ref
        result['car_delays'].append(delay)

    return {'Cars hit by the shockwave (< 60 km/h)': len(hits),
            'Shockwave speed measured (km/h; - = backwards)': measured_wave_speed(hits),
            'Shockwave speed from theory eq. 2 (km/h)': theory_wave_speed(brake_target),
            'Shockwave duration (s)': duration,
            'Lowest speed in rear group (km/h)': rear_min,
            'Strong braking events (< -3 m/s^2)': strong_brakes,
            'Total delay of all cars (s)': sum(result['car_delays']),
            'Smallest gap between cars (m)': result['min_gap'],
            'All followers below 60 km/h': affected,
            'Cars not reaching road end': result['pass_time'].count(None)}

def compare(group_gap=200, brake_target=0, seed=None, reference=None):
    """comaperes the same disturbance and drivers; delay uses an undisturbed reference.
    Reuse a reference only for identical group gap and seed."""
    if reference is None:
        reference = simulate(group_gap, None, False, seed=seed)
    fixed = simulate(group_gap, brake_target, False, seed=seed)
    vsl = simulate(group_gap, brake_target, True, seed=seed)
    for name, result in (('Reference', reference), ('Fixed', fixed), ('VSL', vsl)):
        if result['min_gap'] < 0 or None in result['pass_time']:
            print(f'WARNING: {name}, seed {seed}: min gap {result["min_gap"]:.4f} m; '
                  f'{result["pass_time"].count(None)} unfinished cars')
    fixed['metrics'] = measure(fixed, reference, brake_target)
    vsl['metrics'] = measure(vsl, reference, brake_target)
    return fixed, vsl

def monte_carlo(group_gap=200, brake_target=0, runs=200):
    """One fixed/VSL comparison per seed; retain metrics, not trajectories."""
    rows = []
    for seed in range(1, runs + 1):
        fixed, vsl = compare(group_gap, brake_target, seed)
        rows.append([seed, fixed['metrics'], vsl['metrics']])
        print(f'Monte Carlo: {seed}/{runs}', flush=True)
    return rows

def theory_check():
    """Test eq. 2 with longer stops, approaching its steady-state assumption."""
    rows = []
    for stop in (10, 20, 30, 40, 60, 90):
        result = simulate(200, 0, False, stop)
        rows.append([stop, measured_wave_speed(shockwave(result))])
    return rows

def comparison_rows(fixed, vsl):
    rows = []
    for name in fixed['metrics']:
        a = round(fixed['metrics'][name], 1)
        b = round(vsl['metrics'][name], 1)
        rows.append([name, a, b, round(b - a, 1)])
    return rows

def print_table(fixed, vsl):
    print('Measurement | Fixed 110 | VSL | Change')
    for name, a, b, change in comparison_rows(fixed, vsl):
        print(f'{name} | {a} | {b} | {change}')

def sweep(group_gap=200):
    """Repeat the experiment for every braking target 0, 10, ... 90 km/h."""
    reference = simulate(group_gap, None, False)
    rows = []
    for brake in range(0, 100, 10):
        fixed, vsl = compare(group_gap, brake, reference=reference)
        rows.append([brake, fixed['metrics'], vsl['metrics']])
    return rows

def car_rows(fixed, vsl):
    """One row per car, in the same column order as BP1_cars.csv."""
    rows = []
    hits_fixed, hits_vsl = len(fixed['hits']), len(vsl['hits'])
    for i in range(N_CARS):
        group = 'rear'
        if i < FRONT_CARS:
            group = 'front'
        rows.append([i, group, fixed['lowest'][i], vsl['lowest'][i],
                     fixed['hardest'][i], vsl['hardest'][i],
                     0 < i <= hits_fixed, 0 < i <= hits_vsl,
                     fixed['car_delays'][i], vsl['car_delays'][i]])
    return rows

def save_tables(fixed, vsl, rows, cars):
    """Save three tables as .csv files (open them in Excel)."""
    with open('BP1_summary.csv', 'w') as file:
        file.write('Measurement,Fixed 110,VSL,Change\n')
        for name, a, b, change in comparison_rows(fixed, vsl):
            file.write(f'{name},{a},{b},{change}\n')

    with open('BP1_cars.csv', 'w') as file:
        file.write('Car,Group,Lowest speed fixed (km/h),Lowest speed VSL (km/h),'
                   'Hardest braking fixed (m/s^2),Hardest braking VSL (m/s^2),'
                   'Hit by shockwave fixed,Hit by shockwave VSL,'
                   'Delay fixed (s),Delay VSL (s)\n')
        for i, group, low_a, low_b, hard_a, hard_b, hit_a, hit_b, delay_a, delay_b in cars:
            file.write(f'{i},{group},{round(low_a, 1)},{round(low_b, 1)},'
                       f'{round(hard_a, 2)},{round(hard_b, 2)},{hit_a},{hit_b},'
                       f'{round(delay_a, 1)},{round(delay_b, 1)}\n')

    save_pairs('BP1_sweep.csv', rows, 'Brake target (km/h)')

def save_pairs(filename, rows, heading):
    """Save one row for each braking target or random seed."""
    with open(filename, 'w') as file:
        file.write(heading)
        for name in rows[0][1]:
            file.write(f',{name} fixed,{name} VSL')
        file.write('\n')
        for label, fixed, vsl in rows:
            file.write(str(label))
            for name in fixed:
                file.write(f',{fixed[name]},{vsl[name]}')
            file.write('\n')


if __name__ == '__main__':
    fixed, vsl = compare()
    print_table(fixed, vsl)
