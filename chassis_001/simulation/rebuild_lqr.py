"""Numerical equivalent of get_k_length.m; does not flash or edit C sources.

Requirements: numpy, scipy, matplotlib. Run from any directory.
The fixed-length, upright linear model does not simulate self-righting/contact.
"""
from pathlib import Path
import argparse
import json
import re
import numpy as np
from scipy.linalg import solve_continuous_are, expm

Q = np.diag([17., 1., 70., 1., 7000., 20.])
R = np.diag([45., 2.])
DT = 0.003


def model(length, mass):
    """Original MATLAB equations linearized at theta=phi=0, zero velocities.

    Acceleration order [theta_ddot, x_ddot, phi_ddot]. Each MATLAB force
    balance is rearranged into H*q_ddot = G*q + U*[T,Tp]. No mass halving.
    """
    radius, wheel_mass, leg_mass, body_offset = .068, .566, 1.258, .05
    lower = length / 2.
    iw = .5 * wheel_mass * radius**2
    ip = leg_mass * (length**2 + .06**2) / 12.
    im = mass * (.14**2 + .35**2) / 12.
    coupling = mass * length + leg_mass * lower
    h = np.array([
        [ip + mass * length**2 + leg_mass * lower**2, coupling, -mass * body_offset * length],
        [coupling, mass + leg_mass + wheel_mass + iw / radius**2, -mass * body_offset],
        [-mass * body_offset * length, -mass * body_offset, im + mass * body_offset**2],
    ])
    g = np.diag([9.8 * coupling, 0., mass * 9.8 * body_offset])
    u = np.array([[-1., 1.], [1. / radius, 0.], [0., 1.]])
    a, b = np.zeros((6, 6)), np.zeros((6, 2))
    a[[0, 2, 4], [1, 3, 5]] = 1.
    a[np.ix_([1, 3, 5], [0, 2, 4])] = np.linalg.solve(h, g)
    b[[1, 3, 5], :] = np.linalg.solve(h, u)
    return a, b


def gain(length, mass):
    a, b = model(length, mass)
    p = solve_continuous_are(a, b, Q, R)
    k = np.linalg.solve(R, b.T @ p)
    residual = a.T @ p + p @ a - p @ b @ np.linalg.solve(R, b.T @ p) + Q
    assert np.linalg.norm(residual) / np.linalg.norm(Q) < 1.e-7
    return k


def fit(mass, lengths):
    gains = np.array([gain(length, mass).reshape(12) for length in lengths])
    return np.array([np.polyfit(lengths, gains[:, i], 3) for i in range(12)])


def firmware_gain(coefficients, length):
    """Match float32 and the existing C multiplication/addition order."""
    c = np.asarray(coefficients, dtype=np.float32)
    l = np.float32(length)
    return (c[:, 0]*l*l*l + c[:, 1]*l*l + c[:, 2]*l + c[:, 3]).astype(float).reshape(2, 6)


def discrete(a, b):
    augmented = np.zeros((8, 8))
    augmented[:6, :6], augmented[:6, 6:] = a, b
    z = expm(augmented * DT)
    return z[:6, :6], z[:6, 6:]


def validate(mass, coefficients, lengths):
    metrics = dict(max_absolute_gain_error=0., max_relative_gain_error=0.,
                   worst_continuous_real_part=-float('inf'),
                   worst_discrete_radius=0., worst_observer_real_part=-float('inf'),
                   worst_observer_discrete_radius=0.)
    exacts, fitted, poles = [], [], []
    for length in lengths:
        a, b = model(length, mass)
        k, actual = gain(length, mass), firmware_gain(coefficients, length)
        ad, bd = discrete(a, b)
        real_part = max(np.linalg.eigvals(a - b @ actual).real)
        radius = max(abs(np.linalg.eigvals(ad - bd @ actual)))
        metrics['max_absolute_gain_error'] = max(metrics['max_absolute_gain_error'], np.max(abs(k-actual)))
        metrics['max_relative_gain_error'] = max(metrics['max_relative_gain_error'], np.linalg.norm(k-actual)/np.linalg.norm(k))
        metrics['worst_continuous_real_part'] = max(metrics['worst_continuous_real_part'], real_part)
        metrics['worst_discrete_radius'] = max(metrics['worst_discrete_radius'], radius)
        # Additional sensitivity check, not a complete firmware simulation.
        # Assume the existing encoder signs yield hip x/v from observe_task.c.
        conversion = np.eye(6)
        conversion[2, 2] = conversion[3, 3] = .065/.068
        conversion[2, 0] = conversion[3, 1] = length
        for power in [.6, .8, 1.]:
            scale = np.diag([1., 1., power, 2.5*power, 1., 1.])
            observed = actual @ scale @ conversion
            metrics['worst_observer_real_part'] = max(metrics['worst_observer_real_part'], max(np.linalg.eigvals(a-b@observed).real))
            metrics['worst_observer_discrete_radius'] = max(metrics['worst_observer_discrete_radius'], max(abs(np.linalg.eigvals(ad-bd@observed))))
        exacts.append(k.reshape(12)); fitted.append(actual.reshape(12)); poles.append(real_part)
    assert metrics['worst_continuous_real_part'] < 0
    assert metrics['worst_discrete_radius'] < 1
    assert metrics['worst_observer_real_part'] < 0
    assert metrics['worst_observer_discrete_radius'] < 1
    return {key:float(value) for key,value in metrics.items()}, np.array(exacts), np.array(fitted), np.array(poles)


def plots(out, mass, coefficients, old, lengths, exact, fitted, poles):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(3, 4, figsize=(13, 8), sharex=True, constrained_layout=True)
    for i, ax in enumerate(axes.flat):
        ax.plot(lengths, exact[:, i], label='Direct LQR', lw=1.8)
        ax.plot(lengths, fitted[:, i], '--', label='C float32 cubic', lw=1.2)
        ax.set_title(f'K[{i//6+1},{i%6+1}]'); ax.grid(alpha=.25)
        if i >= 8: ax.set_xlabel('Leg length (m)')
    axes[0, 0].legend(fontsize=8)
    fig.suptitle(f'M1 = {mass:g} kg: direct gains and firmware polynomial')
    fig.savefig(out/'gain_fit.png', dpi=160); plt.close(fig)
    fig, axes = plt.subplots(2, 3, figsize=(12, 6), sharex=True, constrained_layout=True)
    time = np.arange(0., 8. + DT/2., DT)
    trials = []
    for col, length in enumerate([.19, .34, .46]):
        a,b = model(length,mass); ad,bd = discrete(a,b)
        for label, coeff in [('Previous M1=13 coefficients',old),('Updated coefficients',coefficients)]:
            k = firmware_gain(coeff,length)
            z = ad-bd@k
            state = np.array([np.deg2rad(3.),0.,.02,0.,np.deg2rad(2.),0.])
            history=[]
            for _ in time:
                history.append(state.copy()); state=z@state
            history=np.array(history); commands=-history@k.T
            for row, index in enumerate([0,4]):
                axes[row,col].plot(time,np.rad2deg(history[:,index]),label=label,lw=1.2)
            trials.append(dict(length_m=length,controller=label,
                final_state_norm=float(np.linalg.norm(history[-1])),
                peak_wheel_torque_nm=float(np.max(abs(commands[:,0]))),
                peak_virtual_hip_torque_nm=float(np.max(abs(commands[:,1])))))
        axes[0,col].set_title(f'L = {length:.2f} m'); axes[1,col].set_xlabel('Time (s)')
    for row in range(2):
        axes[row,0].set_ylabel(['Leg angle (deg)','Body pitch (deg)'][row])
    for ax in axes.flat: ax.grid(alpha=.25)
    axes[0,0].legend(fontsize=7)
    fig.suptitle(f'M1 = {mass:g} kg, 3 ms sample/hold, fixed leg length; no contact/recovery model')
    fig.savefig(out/'linear_response.png',dpi=160); plt.close(fig)
    return trials


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mass',type=float,default=16.85)
    parser.add_argument('--out',type=Path,default=Path(__file__).resolve().parent/'mass_16p85_results')
    parser.add_argument('--baseline-coeff',type=Path)
    args=parser.parse_args()
    assert np.isfinite(args.mass) and args.mass>0
    args.out.mkdir(parents=True,exist_ok=True)
    old=fit(13.,np.linspace(.14,.34,21))
    baseline_error=None
    if args.baseline_coeff:
        text=args.baseline_coeff.read_text(encoding='utf-8-sig')
        expected=np.array([float(x) for x in re.findall(r'[-+]?\d+\.\d+',text)]).reshape(12,4)
        baseline_error=float(np.max(abs(old-expected)))
        assert baseline_error <= 5.1e-7, f'Original MATLAB coefficient reproduction failed: {baseline_error}'
    fit_lengths=np.linspace(.10,.46,37)
    coeff=fit(args.mass,fit_lengths)
    # Validate the exact rounded decimal coefficients copied to firmware.
    rounded=np.round(coeff,6)
    lengths=np.linspace(.10,.46,721)
    metrics,exact,fitted,poles=validate(args.mass,rounded,lengths)
    txt=''.join(',   '.join(f'{v:.6f}' for v in row)+',\n' for row in rounded)
    (args.out/'poly_coeff.txt').write_text(txt,encoding='ascii')
    trials=plots(args.out,args.mass,rounded,np.round(old,6),lengths,exact,fitted,poles)
    summary=dict(engine='Python NumPy/SciPy CARE; MATLAB not installed',
                 mass_kg=args.mass,old_model_mass_kg=13.,
                 body_inertia_kg_m2=args.mass*(.14**2+.35**2)/12.,
                 per_leg_gravity_n=args.mass*9.8/2.,
                 Q_diagonal=np.diag(Q).tolist(),R_diagonal=np.diag(R).tolist(),
                 fit_range_m=[.10,.46],fit_points=len(fit_lengths),validation_points=len(lengths),
                 sample_period_s=DT,baseline_max_coefficient_difference=baseline_error,
                 nominal_length_m=.19,nominal_direct_K=gain(.19,args.mass).tolist(),
                 nominal_firmware_K=firmware_gain(rounded,.19).tolist(),
                 coefficients=rounded.tolist(),validation=metrics,linear_trials=trials,
                 limitations=['Upright, fixed-length linear model; not a ground-contact or self-righting simulation.',
                              'Preserves original single-leg model mass convention; no new geometry/COM measurements.',
                              'Observer sensitivity check assumes existing encoder coordinate signs and omits filters, saturation, task timing and state transitions.'])
    (args.out/'results.json').write_text(json.dumps(summary,indent=2),encoding='utf-8')
    np.savez(args.out/'sweep.npz',lengths=lengths,exact_gain=exact,firmware_gain=fitted,pole_real=poles)
    print(json.dumps({k:summary[k] for k in ['engine','mass_kg','body_inertia_kg_m2','per_leg_gravity_n','baseline_max_coefficient_difference','validation']},indent=2),flush=True)


if __name__=='__main__':
    main()
