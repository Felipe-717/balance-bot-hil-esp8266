"""Mide la aproximación de TinyML a LQR y su comportamiento en lazo cerrado."""
import csv
from pathlib import Path
import sys

import numpy as np

from robot import DT, FALL_ANGLE, MAX_FORCE, MODEL, SCALE, lqr_gain, neural_force, push_base, step


def regression_metrics(reference, prediction):
    error = np.asarray(prediction) - np.asarray(reference)
    return {
        "mae_N": float(np.mean(np.abs(error))),
        "rmse_N": float(np.sqrt(np.mean(error**2))),
        "max_abs_N": float(np.max(np.abs(error))),
        # La salida completa permitida cubre de -10 N a +10 N.
        "mae_pct_span": float(100 * np.mean(np.abs(error)) / (2 * MAX_FORCE)),
        "rmse_pct_span": float(100 * np.sqrt(np.mean(error**2)) / (2 * MAX_FORCE)),
        "max_abs_pct_span": float(100 * np.max(np.abs(error)) / (2 * MAX_FORCE)),
    }


def closed_loop(name, initial_state, impulse, gain, model):
    state = initial_state.copy()
    max_angle = abs(np.rad2deg(state[2]))
    max_position = abs(state[0])
    max_action_error = 0.0
    fell = False
    for k in range(round(10 / DT)):
        if k == round(2 / DT):
            state = push_base(state, impulse)
        lqr_force = float(np.clip(-gain @ state, -MAX_FORCE, MAX_FORCE))
        actual = lqr_force if name == "LQR" else neural_force(state, model)
        max_action_error = max(max_action_error, abs(actual - lqr_force))
        state = step(state, actual)
        max_angle = max(max_angle, abs(np.rad2deg(state[2])))
        max_position = max(max_position, abs(state[0]))
        if not np.all(np.isfinite(state)) or abs(state[2]) >= FALL_ANGLE or abs(state[0]) >= 3.8:
            fell = True
            break
    return {
        "controlador": name,
        "angulo_inicial_deg": float(np.rad2deg(initial_state[2])),
        "velocidad_inicial_mps": float(initial_state[1]),
        "impulso_base_mps": impulse,
        "estable_10_s": not fell,
        "tiempo_s": round((k + 1) * DT, 2),
        "angulo_max_deg": max_angle,
        "posicion_max_m": max_position,
        "error_max_accion_vs_lqr_N": max_action_error,
    }


def main():
    with np.load(MODEL) as model:
        parameter_count = model["w1"].size + model["b1"].size + model["w2"].size + model["b2"].size
        assert model["w1"].shape == (4, 16) and model["b1"].shape == (16,)
        assert model["w2"].shape == (16,) and model["b2"].shape == ()
        assert parameter_count == 97

        gain = lqr_gain()
        rng = np.random.default_rng(20261130)
        for multiplier in (1, 2):
            states = rng.uniform(-multiplier, multiplier, (50000, 4)) * SCALE
            teacher = np.clip(-states @ gain, -MAX_FORCE, MAX_FORCE)
            hidden = np.maximum(0, (states / SCALE) @ model["w1"] + model["b1"])
            prediction = np.clip((hidden @ model["w2"] + model["b2"]) * MAX_FORCE,
                                 -MAX_FORCE, MAX_FORCE)
            metrics = regression_metrics(teacher, prediction)
            bounds = multiplier * SCALE
            print(f"Estados independientes, rango {multiplier}x el rango de entrenamiento "
                  f"(x+/-{bounds[0]:g} m, v+/-{bounds[1]:g} m/s, angulo+/-{np.rad2deg(bounds[2]):.1f} grados, "
                  f"velocidad angular+/-{bounds[3]:g} rad/s), n={len(states)}")
            print("  " + " | ".join(f"{key}={value:.6g}" for key, value in metrics.items()))

        scenarios = []
        for angle_deg in (-20, -12, -6, 0, 6, 12, 20):
            for velocity in (-0.5, 0.0, 0.5):
                for impulse in (-0.5, 0.0, 0.5):
                    initial = np.array([0.0, velocity, np.deg2rad(angle_deg), 0.0])
                    for name in ("LQR", "red"):
                        scenarios.append(closed_loop(name, initial, impulse, gain, model))

    output = Path(__file__).with_name("evaluacion_red.csv")
    with output.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=scenarios[0].keys())
        writer.writeheader()
        writer.writerows(scenarios)

    print(f"Red: 4 entradas, capa oculta 16 ReLU, 1 salida lineal; parámetros aprendidos: {parameter_count}")
    print("Entrenamiento: robot.py --train; sklearn MLPRegressor/Adam; 10.000 estados uniformes "
          "en ±[1 m, 2 m/s, 0.2 rad, 2 rad/s]; maestro LQR limitado a ±10 N.")
    for name in ("LQR", "red"):
        rows = [row for row in scenarios if row["controlador"] == name]
        print(f"Lazo cerrado {name}: {sum(row['estable_10_s'] for row in rows)}/{len(rows)} "
              f"escenarios estables; ángulo máximo observado="
              f"{max(row['angulo_max_deg'] for row in rows):.2f}°; desplazamiento máximo="
              f"{max(row['posicion_max_m'] for row in rows):.3f} m; error máximo de acción en trayectoria="
              f"{max(row['error_max_accion_vs_lqr_N'] for row in rows):.3f} N")
    print(f"Escenarios guardados en {output.name}")


if __name__ == "__main__":
    main()
