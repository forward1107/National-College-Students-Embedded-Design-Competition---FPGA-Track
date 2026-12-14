"""Offline IP570 rotary-pendulum assessment. No serial/FPGA access.

Only NumPy is needed. Reproduce the vendor's printed 20 ms example before
assessing 1 ms control. Results describe a nominal model, never hardware proof.
"""
from __future__ import annotations

import csv
import hashlib
import json
from dataclasses import asdict, dataclass, replace
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DT = 0.001


@dataclass(frozen=True)
class Plant:
    mass: float = 0.140
    length_com: float = 0.135 / 2
    arm_radius: float = 0.156
    pendulum_inertia_com: float = 0.140 * ((0.135 / 2) ** 2 + 0.018**2) / 3
    arm_inertia: float = (0.140 * ((0.135 / 2) ** 2 + 0.018**2) / 3
                          + 0.140 * (0.135 / 2) ** 2)
    gravity: float = 9.8
    resistance: float = 4.286
    torque_constant: float = 0.1797
    back_emf: float = 0.2087


def continuous(p: Plant):
    m, l, r, J, I = (p.mass, p.length_com, p.arm_radius,
                      p.pendulum_inertia_com, p.arm_inertia)
    den = I * J + I * m * l*l + J * m * r*r
    b2 = p.torque_constant * (J + m*l*l) / (den * p.resistance)
    b4 = m*r*l*p.torque_constant / (den * p.resistance)
    a = np.array([[0, 1, 0, 0],
                  [0, -b2*p.back_emf, m*m*l*l*r*p.gravity/den, 0],
                  [0, 0, 0, 1],
                  [0, -b4*p.back_emf, m*p.gravity*l*(I+m*r*r)/den, 0.]])
    b = np.array([[0.], [b2], [0.], [b4]])
    assert den > 0
    return a, b


def expm(a):
    """Scaled Taylor expansion, then squaring; tiny matrices, double precision."""
    norm = float(np.linalg.norm(a, np.inf))
    scale = max(0, int(np.ceil(np.log2(max(norm, 1e-300)/0.5))))
    small = a / 2**scale
    result = term = np.eye(len(a))
    for n in range(1, 100):
        term = term @ small / n
        result = result + term
        if np.linalg.norm(term, np.inf) < 2e-17:
            break
    else:
        raise ArithmeticError('matrix exponential did not converge')
    for _ in range(scale):
        result = result @ result
    return result


def discretize(a, b, dt):
    block = np.zeros((len(a)+b.shape[1], len(a)+b.shape[1]))
    block[:len(a), :len(a)] = a
    block[:len(a), len(a):] = b
    e = expm(block*dt)
    return e[:len(a), :len(a)], e[:len(a), len(a):]


def dare_iteration(a, b, q, r):
    p = q.copy()
    for steps in range(100000):
        k = np.linalg.solve(r+b.T@p@b, b.T@p@a)
        new = q+a.T@p@a-a.T@p@b@k
        new = (new+new.T)/2
        if np.max(np.abs(new-p)) < 2e-13*max(1, np.max(np.abs(new))):
            p = new
            break
        p = new
    else:
        raise ArithmeticError('DARE value iteration did not converge')
    k = np.linalg.solve(r+b.T@p@b, b.T@p@a)
    return p, k, steps+1


def dare_doubling(a, b, q, r):
    """Independent structure-preserving doubling check on the Riccati solution."""
    aa, gg, hh = a.copy(), b@np.linalg.solve(r, b.T), q.copy()
    ident = np.eye(len(a))
    for steps in range(100):
        new_h = hh+aa.T@np.linalg.solve(ident+hh@gg, hh@aa)
        new_g = gg+aa@gg@np.linalg.solve(ident+hh@gg, aa.T)
        new_a = aa@np.linalg.solve(ident+gg@hh, aa)
        new_h, new_g = (new_h+new_h.T)/2, (new_g+new_g.T)/2
        if np.max(np.abs(new_h-hh)) < 2e-14*max(1, np.max(np.abs(new_h))):
            hh = new_h
            break
        aa, gg, hh = new_a, new_g, new_h
    else:
        raise ArithmeticError('DARE doubling did not converge')
    return hh, np.linalg.solve(r+b.T@hh@b, b.T@hh@a), steps+1


def design(a, b, q, r):
    p, k, count = dare_doubling(a, b, q, r)
    pv, kv, countv = dare_iteration(a, b, q, r)
    cross = float(np.max(np.abs(k-kv)))
    residual = q+a.T@p@a-a.T@p@b@k-p
    relative_residual = float(np.linalg.norm(residual, np.inf)/np.linalg.norm(p, np.inf))
    assert cross < 2e-7, cross
    assert relative_residual < 1e-10, relative_residual
    assert np.linalg.eigvalsh(p).min() > 0
    return k, dict(K_V_per_rad=k[0].tolist(),
                   ideal_poles=complex_list(np.linalg.eigvals(a-b@k)),
                   relative_DARE_residual=relative_residual,
                   independent_solver_max_gain_difference=cross,
                   doubling_steps=count, value_iteration_steps=countv)


def complex_list(x):
    return [[float(v.real), float(v.imag)] for v in x]


def sensor_step(memory, x, angle=None, theta=None):
    """Current firmware's linear filter dynamics, expressed in vendor signs.

    Angle IIR ASHIFT=1; alpha-beta 128/4; encoder finite differences with
    VSHIFT=5. No outer-loop lean offset: this assesses direct state feedback.
    """
    z, phat, vhat, wf, previous_theta = memory
    angle = x[2] if angle is None else angle
    theta = x[0] if theta is None else theta
    z += (angle-z)/2
    predicted = phat+vhat*DT
    innovation = angle-predicted
    phat = predicted+128/1024*innovation
    vhat += (4/1024)/DT*innovation
    wf += ((theta-previous_theta)/DT-wf)/32
    return np.array([z, phat, vhat, wf, theta]), np.array([theta, wf, z, vhat])


def filtered_matrix(ad, bd, k, delay=False):
    def step(state):
        x, memory = state[:4], state[4:9]
        memory, estimate = sensor_step(memory, x)
        u = float((-k@estimate).item())
        if delay:
            return np.r_[ad@x+bd[:, 0]*state[9], memory, u]
        return np.r_[ad@x+bd[:, 0]*u, memory]
    eye = np.eye(10 if delay else 9)
    return np.column_stack([step(col) for col in eye.T])


def kalman_gain(ad, bd):
    """Nominal steady-state measurement update; process noise is an assumption.

    White acceleration disturbances 20 rad/s^2 on arm, 30 rad/s^2 on rod
    are discrete per-step process assumptions, not measured identification.
    """
    c = np.array([[1., 0, 0, 0], [0, 0, 1., 0]])
    process_map = np.array([[DT*DT/2, 0], [DT, 0], [0, DT*DT/2], [0, DT]])
    w = process_map@np.diag([20.**2, 30.**2])@process_map.T
    v = np.diag([(2*np.pi/1040)**2/12, np.deg2rad(.13527)**2])
    # Posterior form: predict, then incorporate theta and alpha measurements.
    p = np.eye(4)
    for count in range(100000):
        pred = ad@p@ad.T+w
        l = np.linalg.solve(c@pred@c.T+v, c@pred).T
        new = (np.eye(4)-l@c)@pred
        new = (new+new.T)/2
        if np.max(np.abs(new-p)) < 1e-15:
            p = new
            break
        p = new
    else:
        raise ArithmeticError('Kalman covariance did not converge')
    assert np.linalg.eigvalsh(p).min() > -1e-12
    return c, l, w, v


def lqg_matrix(ad, bd, k, c, l):
    # State [true x at sample, prior xhat]. Sensor update -> feedback -> prediction.
    def step(s):
        x, prior = s[:4], s[4:]
        post = prior+l@(c@x-c@prior)
        u = (-k@post).item()
        return np.r_[ad@x+bd[:, 0]*u, ad@post+bd[:, 0]*u]
    return np.column_stack([step(v) for v in np.eye(8).T])


def nonlinear_rhs(x, u, p):
    theta, omega, alpha, alphadot = x
    m, l, r = p.mass, p.length_com, p.arm_radius
    inertia1 = p.arm_inertia+m*r*r
    inertia2 = p.pendulum_inertia_com+m*l*l
    cross = -m*r*l*np.cos(alpha)
    tau = p.torque_constant/p.resistance*(u-p.back_emf*omega)
    f1 = tau-m*r*l*alphadot*alphadot*np.sin(alpha)
    f2 = m*p.gravity*l*np.sin(alpha)
    det = inertia1*inertia2-cross*cross
    return np.array([omega, (inertia2*f1-cross*f2)/det,
                     alphadot, (inertia1*f2-cross*f1)/det])


def rk4(x, u, p):
    a = nonlinear_rhs(x, u, p)
    b = nonlinear_rhs(x+DT*a/2, u, p)
    c = nonlinear_rhs(x+DT*b/2, u, p)
    d = nonlinear_rhs(x+DT*c, u, p)
    return x+DT*(a+2*b+2*c+d)/6


def simulate(k, estimator, *, noise, seed=570, impulse=0., plant=None,
             initial_angle_deg=2., duration=12., trim_bias_deg=0., noise_std_deg=.13527):
    plant = plant or Plant()
    nominal_a, nominal_b = continuous(Plant())
    ad, bd = discretize(nominal_a, nominal_b, DT)
    c, l, _, _ = kalman_gain(ad, bd)
    x = np.array([0., 0., np.deg2rad(initial_angle_deg), 0.])
    theta_previous = 0.
    initial_measure = x[2]+np.deg2rad(trim_bias_deg)
    memory = np.array([initial_measure, initial_measure, 0., 0., theta_previous])
    prior = np.array([0., 0., initial_measure, 0.])
    rng = np.random.default_rng(seed)
    voltage, rows, fell = 0., [], False
    adc_step = np.deg2rad(345/4095)
    encoder_step = 2*np.pi/1040
    adc_noise = max(0., np.deg2rad(noise_std_deg)**2-adc_step**2/12)**.5
    for n in range(int(duration/DT)):
        t = n*DT
        if n == int(4/DT):
            x[3] += impulse
        alpha_meas = x[2]+np.deg2rad(trim_bias_deg)
        theta_meas = x[0]
        if noise:
            alpha_meas = np.round((alpha_meas+rng.normal(0, adc_noise))/adc_step)*adc_step
            theta_meas = np.round(theta_meas/encoder_step)*encoder_step
        if estimator == 'current_filters':
            memory, estimate = sensor_step(memory, x, alpha_meas, theta_meas)
        elif estimator == 'nominal_kalman':
            measurement = np.array([theta_meas, alpha_meas])
            estimate = prior+l@(measurement-c@prior)
        elif estimator == 'ideal_state':
            estimate = x.copy()
        else:
            raise ValueError(estimator)
        command = (-k@estimate).item()
        clipped = np.clip(command, -4.2, 4.2)  # 12 V bus, 35% PWM assumption
        voltage = float(np.clip(clipped, voltage-.96, voltage+.96))  # SLEW8
        voltage = float(np.round(voltage/.012)*.012)  # integer permille PWM
        if estimator == 'nominal_kalman':
            # Applied, saturated and slew-limited voltage, not unsaturated command.
            prior = ad@estimate+bd[:, 0]*voltage
        rows.append([t, *x, voltage, command, *estimate])
        x = rk4(x, voltage, plant)
        if abs(x[2]) > np.deg2rad(45) or not np.all(np.isfinite(x)):
            fell = True
            break
    rows = np.asarray(rows)
    tail = rows[rows[:, 0] >= 8]
    result = dict(estimator=estimator, noise=noise, seed=seed,
                  disturbance_delta_alphadot_rad_s=impulse,
                  initial_angle_deg=initial_angle_deg, trim_bias_deg=trim_bias_deg, noise_std_deg=noise_std_deg,
                  duration_s=float(rows[-1, 0]+DT), crossed_45deg_or_diverged=fell,
                  max_angle_deg=float(np.rad2deg(np.max(np.abs(rows[:, 3])))),
                  max_arm_excursion_deg=float(np.rad2deg(np.max(np.abs(rows[:, 1])))),
                  saturated_fraction=float(np.mean(np.abs(rows[:, 6]) > 4.2)),
                  pwm_rms_percent=float(np.sqrt(np.mean(rows[:, 5]**2))/12*100))
    if len(tail):
        result['tail_8_to_12s'] = dict(
            angle_std_deg=float(np.std(np.rad2deg(tail[:, 3]))),
            arm_span_deg=float(np.ptp(np.rad2deg(tail[:, 1]))),
            arm_mean_deg=float(np.mean(np.rad2deg(tail[:, 1]))),
            pwm_rms_percent=float(np.sqrt(np.mean(tail[:, 5]**2))/12*100))
    return result, rows


def index_sources():
    root = Path('D:/BaiduNetdiskDownload/WHEELTEC IP570 直线和旋转倒立摆附送资料')
    result = []
    for p in sorted(root.rglob('parameter.m')):
        raw = p.read_bytes()
        text = raw.decode('gb18030')
        assert 'M = 0.1945' in text and 'Displacement(m)' in text
        result.append(dict(path=str(p), sha256=hashlib.sha256(raw).hexdigest(),
                           model='linear_cart_pendulum', applicable_as_rotary=False,
                           evidence=['M=0.1945 cart mass', 'r=0.018 belt pulley radius',
                                     'Displacement(m) output label']))
    return result


def main():
    a, b = continuous(Plant())
    q = np.diag([50., 25., 50., 10.])
    r = np.eye(1)
    # Exact reproduction is also an external numerical reference for our solvers.
    g20, h20 = discretize(a, b, .020)
    k20, ref20 = design(g20, h20, q, r)
    assert np.max(np.abs(k20-np.array([[-1.6349, -1.7563, 26.8000, 2.3682]]))) < .00006
    ad, bd = discretize(a, b, DT)
    assert np.allclose(np.linalg.matrix_power(expm(a*DT), 20), g20, atol=1e-12)
    ctrb = np.column_stack([np.linalg.matrix_power(ad, n)@bd for n in range(4)])
    assert np.linalg.matrix_rank(ctrb) == 4
    k1, ref1 = design(ad, bd, q, r)
    c, l, process_noise, measurement_noise = kalman_gain(ad, bd)
    definitions = [
        ('same_vendor_weights_1ms', [50., 25., 50., 10.], 1.),
        ('lower_effort_1ms', [4., .5, 50., .1], 4.),
        ('position_soft_1ms', [.25, .25, 25., .05], 4.),
    ]
    results, candidate_gains = [], {}
    traces = HERE/'simulation_traces'
    traces.mkdir(exist_ok=True)
    for name, weights, input_weight in definitions:
        k, detail = design(ad, bd, np.diag(weights), np.array([[input_weight]]))
        candidate_gains[name] = k
        filtered_eigs = np.linalg.eigvals(filtered_matrix(ad, bd, k))
        lqg_eigs = np.linalg.eigvals(lqg_matrix(ad, bd, k, c, l))
        detail.update(name=name, Q_diag=weights, R=input_weight,
                      current_filter_spectral_radius=float(max(abs(filtered_eigs))),
                      current_filter_poles=complex_list(filtered_eigs),
                      extra_1ms_delay_spectral_radius=float(max(abs(np.linalg.eigvals(filtered_matrix(ad, bd, k, True))))),
                      nominal_LQG_spectral_radius=float(max(abs(lqg_eigs))),
                      K_permille_per_cdeg_if_12V=(k[0]*np.pi/180/100*1000/12).tolist(),
                      board_mapping_hypothesis='u_duty_positive=vendor_voltage_positive; vendor_alpha=-board_angle_error; vendor_theta=board_arm_relative; requires physical verification',
                      simulations=[])
        for estimator, noise, impulse in [('ideal_state', False, 0.),
                                          ('current_filters', False, 0.),
                                          ('current_filters', True, .5),
                                          ('nominal_kalman', True, .5)]:
            metrics, rows = simulate(k, estimator, noise=noise, impulse=impulse)
            detail['simulations'].append(metrics)
            path = traces/f'{name}_{estimator}_{int(noise)}.csv'
            with path.open('w', newline='', encoding='utf-8') as f:
                writer = csv.writer(f)
                writer.writerow(['time_s', 'theta_rad', 'theta_dot_rad_s',
                                 'alpha_rad', 'alpha_dot_rad_s', 'applied_volts',
                                 'command_volts', 'estimate_theta_rad',
                                 'estimate_theta_dot_rad_s', 'estimate_alpha_rad',
                                 'estimate_alpha_dot_rad_s'])
                writer.writerows(rows[::10])
        # Fixed nominal controller/observer, actual inertia and motor gain varied.
        detail['mismatch_checks'] = []
        for estimator in ['current_filters', 'nominal_kalman']:
            for inertia_factor, motor_factor in [(.5, .8), (2., .8), (.5, 1.2), (2., 1.2)]:
                other = replace(Plant(), arm_inertia=Plant().arm_inertia*inertia_factor,
                                torque_constant=Plant().torque_constant*motor_factor)
                metrics, _ = simulate(k, estimator, noise=True, impulse=.5, plant=other)
                oa, ob = continuous(other)
                od, oh = discretize(oa, ob, DT)
                entry = dict(arm_inertia_factor=inertia_factor,
                             motor_gain_factor=motor_factor, **metrics)
                if estimator == 'current_filters':
                    entry['linear_spectral_radius'] = float(max(abs(np.linalg.eigvals(filtered_matrix(od, oh, k)))))
                detail['mismatch_checks'].append(entry)
        detail['angle_zero_bias_checks'] = []
        for bias in [.25, .91]:
            metrics, _ = simulate(k, 'current_filters', noise=True, trim_bias_deg=bias)
            detail['angle_zero_bias_checks'].append(metrics)
        results.append(detail)
    report = dict(
        scope='OFFLINE NOMINAL MODEL ONLY; no FPGA image generated, no serial port opened',
        source_model='vendor_lqr.pdf pages 4-6, 9-11; simplified rotary model',
        state_order=['arm_theta_rad', 'arm_omega_rad_s', 'rod_alpha_from_up_rad', 'rod_alpha_dot_rad_s'],
        input_unit='armature voltage V, effective output-shaft Km/Ke as in vendor PDF',
        feedback='u=-K*x', sample_period_s=DT,
        plant_parameters=asdict(Plant()), A=a.tolist(), B=b.tolist(),
        Ad=ad.tolist(), Bd=bd.tolist(), controllability_rank=int(np.linalg.matrix_rank(ctrb)),
        vendor_20ms_reproduction=ref20, same_weights_1ms=ref1,
        nominal_kalman=dict(C=c.tolist(), update_gain=l.tolist(),
                            process_covariance=process_noise.tolist(),
                            measurement_covariance=measurement_noise.tolist()),
        candidates=results, source_classification=index_sources(),
        uncertainties=[
            'PDF computes arm inertia from rod dimensions; actual arm inertia not measured',
            '12V bus and zero bridge loss are assumptions, not a supply measurement',
            'sensor/encoder/bridge coordinate signs require physical verification before use',
            'synthetic 1kHz white ADC noise matches only static SD, not measured noise spectrum',
            'nonlinear model is the simplified PDF model; no friction/backlash/cable torque/inductance',
            'Kalman process covariance is assumed, not identified from this machine',
            'perturbation is an angular-velocity jump, not a calibrated physical touch force',
                      'small scenario grid is not a robust stability proof or a hardware performance claim',
            'filter model uses high precision transfers, not bit-exact RTL; Q8 rounding bias is excluded',
            'direct four-state feedback is assessed; the existing cascaded controller is not simulated here',
        ])
    (HERE/'rotary_lqr_assessment.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n', encoding='utf-8')
    print('PASS vendor 20ms reproduction:', k20[0])
    print('PASS 1ms DARE, independent solver, controllability, discretization checks')
    print('1ms same weights K:', k1[0])
    for d in results:
        print(d['name'], 'filter radius', round(d['current_filter_spectral_radius'], 6),
              'LQG radius', round(d['nominal_LQG_spectral_radius'], 6))
        for s in d['simulations']:
            print(' ', s['estimator'], 'noise', s['noise'], 'crossed45', s['crossed_45deg_or_diverged'],
                  'tail', s.get('tail_8_to_12s'))
        print(' mismatch crossed45', sum(s['crossed_45deg_or_diverged'] for s in d['mismatch_checks']), '/8')
        print(' extra 1ms delay radius', d['extra_1ms_delay_spectral_radius'])
        print(' bias .91deg arm mean', d['angle_zero_bias_checks'][1].get('tail_8_to_12s', {}).get('arm_mean_deg'))


if __name__ == '__main__':
    main()
