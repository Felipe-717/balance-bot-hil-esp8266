"""Identifica el modelo discreto del Webots y calcula un LQR local.

CSV requerido: t,x,v,theta,omega,u. Unidades: s, m, m/s, rad, rad/s, N.
Convención: theta positivo inclina la parte superior hacia delante (+z).
La fuerza u es la orden virtual en N que Webots convierte a torque de rueda.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.linalg import solve_discrete_are


STATE_ORDER = ["x_error_m", "velocity_mps", "pitch_rad", "pitch_rate_rad_s"]


def read_csv(path):
    rows = []
    with Path(path).open("r", encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        required = {"t", "x", "v", "theta", "omega", "u"}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError("El CSV requiere las columnas: t,x,v,theta,omega,u")
        for line_number, row in enumerate(reader, start=2):
            try:
                values = [float(row[key]) for key in ("t", "x", "v", "theta", "omega", "u")]
            except (ValueError, TypeError) as exc:
                raise ValueError(f"Fila {line_number}: valor no numérico") from exc
            if not np.all(np.isfinite(values)):
                continue
            rows.append(values)
    if len(rows) < 100:
        raise ValueError(f"Solo hay {len(rows)} filas válidas; se requieren al menos 100")
    data = np.asarray(rows, dtype=float)
    if np.any(np.diff(data[:, 0]) <= 0):
        raise ValueError("La columna t debe crecer sin repetir tiempos")
    return data


def identify(data, expected_dt, max_angle):
    times = data[:, 0]
    dts = np.diff(times)
    dt = float(np.median(dts))
    tolerance = max(1e-6, dt * 0.05)
    if expected_dt is not None and abs(dt - expected_dt) > tolerance:
        raise ValueError(f"Paso mediano {dt:.6f}s no coincide con --dt {expected_dt:.6f}s")

    states = data[:, 1:5]
    actions = data[:, 5]
    valid = (np.abs(states[:, 2]) <= max_angle)
    consecutive = np.abs(dts - dt) <= tolerance
    rows = np.flatnonzero(valid[:-1] & valid[1:] & consecutive)
    if len(rows) < 100:
        raise ValueError(f"Quedan solo {len(rows)} transiciones en la vecindad de equilibrio")

    x = states[rows]
    u = actions[rows, None]
    y = states[rows + 1]
    # Include a small affine term so sensor offsets/model bias are visible.
    design = np.column_stack((x, u, np.ones(len(rows))))
    beta, _, rank, singular = np.linalg.lstsq(design, y, rcond=None)
    if rank < design.shape[1]:
        raise ValueError("Datos insuficientemente excitados para identificar A, B y el sesgo")
    ad = beta[:4].T
    bd = beta[4].reshape(4, 1)
    bias = beta[5]
    residual = y - design @ beta
    rmse = np.sqrt(np.mean(residual**2, axis=0))
    variance = np.sum((y - np.mean(y, axis=0))**2, axis=0)
    r2 = 1.0 - np.sum(residual**2, axis=0) / np.maximum(variance, 1e-15)
    cond = float(singular[0] / singular[-1])
    return ad, bd, bias, dt, len(rows), rmse, r2, cond


def design_lqr(ad, bd, q, r):
    controllability = np.column_stack([np.linalg.matrix_power(ad, i) @ bd for i in range(4)])
    rank = int(np.linalg.matrix_rank(controllability))
    if rank < 4:
        raise ValueError(f"El sistema identificado no es controlable (rango {rank}/4)")
    p = solve_discrete_are(ad, bd, q, np.array([[r]], dtype=float))
    k = np.linalg.solve(np.array([[r]]) + bd.T @ p @ bd, bd.T @ p @ ad)
    poles = np.linalg.eigvals(ad - bd @ k)
    radius = float(np.max(np.abs(poles)))
    return k.ravel(), poles, radius, rank


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path, help="CSV producido por el modo identify de Webots")
    parser.add_argument("--dt", type=float, default=0.01, help="paso esperado de muestreo en segundos")
    parser.add_argument("--max-angle-deg", type=float, default=12.0,
                        help="descarta muestras fuera de esta inclinación absoluta")
    parser.add_argument("--q", default="1,1,40,2", help="diagonal Q en orden x,v,theta,omega")
    parser.add_argument("--r", type=float, default=0.1, help="peso R para u en newtons")
    parser.add_argument("--u-limit", type=float, default=10.0, help="límite de fuerza ordenada [N]")
    # A candidate must not be auto-loaded by balance_controller. Promote it to
    # lqr_webots.json only after the fitted model passes physical checks.
    parser.add_argument("--output", type=Path,
                        default=Path(__file__).with_name("lqr_webots_candidate.json"))
    args = parser.parse_args()
    qdiag = np.fromstring(args.q, sep=",")
    if qdiag.size != 4 or not np.all(np.isfinite(qdiag)) or np.any(qdiag <= 0):
        parser.error("--q debe contener cuatro pesos positivos separados por comas")
    if args.dt <= 0 or args.r <= 0 or args.u_limit <= 0 or args.max_angle_deg <= 0:
        parser.error("dt, r, u-limit y max-angle-deg deben ser positivos")

    data = read_csv(args.csv)
    ad, bd, bias, dt, count, rmse, r2, cond = identify(data, args.dt, np.deg2rad(args.max_angle_deg))
    k, poles, radius, control_rank = design_lqr(ad, bd, np.diag(qdiag), args.r)
    if radius >= 1.0:
        raise SystemExit(f"LQR no es estable en el modelo ajustado (radio espectral {radius:.5f}); no se guardó")

    result = {
        "validation_status": "candidate; not approved for automatic controller loading",
        "state_order": STATE_ORDER,
        "law": "u_N = clip(-K @ state, -u_limit_N, +u_limit_N)",
        "theta_sign": "positive pitch means top leans toward +z",
        "input_unit": "N (virtual longitudinal force; controller maps to equal wheel torques)",
        "dt_s": dt,
        "u_limit_N": args.u_limit,
        "K": k.tolist(),
        "A_d": ad.tolist(),
        "B_d": bd.ravel().tolist(),
        "identified_affine_bias_per_step": bias.tolist(),
        "Q_diagonal": qdiag.tolist(),
        "R": args.r,
        "closed_loop_poles": [[float(z.real), float(z.imag)] for z in poles],
        "spectral_radius": radius,
        "diagnostics": {
            "samples_used": count,
            "csv_rows": len(data),
            "controllability_rank": control_rank,
            "regressor_condition_number": cond,
            "one_step_rmse_by_state": rmse.tolist(),
            "one_step_r2_by_state": r2.tolist(),
            "max_abs_identified_bias_per_step": float(np.max(np.abs(bias))),
        },
    }
    args.output.write_text(json.dumps(result, indent=2), encoding="utf-8")

    print(f"Muestreo identificado: {dt*1000:.2f} ms; transiciones: {count}/{len(data)-1}")
    print(f"Controlabilidad: {control_rank}/4; radio espectral de A-BK: {radius:.6f}")
    print(f"Condición regresor: {cond:.3g}; sesgo máximo/paso: {np.max(np.abs(bias)):.3g}")
    print("K [N por (m, m/s, rad, rad/s)] =", np.array2string(k, precision=7))
    print("RMSE por estado [m, m/s, rad, rad/s] =", np.array2string(rmse, precision=5))
    print("R² por estado =", np.array2string(r2, precision=5))
    print(f"Candidato LQR guardado en {args.output}; no está aprobado para carga automática.")
    if np.max(np.abs(bias)) > 1e-4:
        print("AVISO: el sesgo affine no es despreciable; revisa equilibrio cero y signos antes de usar K.")
    if cond > 1e8 or np.min(r2) < 0.8:
        print("AVISO: la identificación tiene mala condición o ajuste bajo; recoge una excitación más rica.")


if __name__ == "__main__":
    main()
