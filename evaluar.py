"""Compara LQR y la red con condiciones y perturbaciones idénticas."""
import csv
from pathlib import Path

import numpy as np

from robot import DT, MAX_FORCE, MODEL, lqr_gain, neural_force, push_base, step


def run(name, initial_degrees, push, gain, model):
    state = np.array([0.0, 0.0, np.deg2rad(initial_degrees), 0.0])
    peak_angle = abs(initial_degrees)
    peak_position = 0.0
    for sample in range(round(10 / DT)):
        if sample == round(2 / DT):
            state = push_base(state, push)
        force = np.clip(-gain @ state, -MAX_FORCE, MAX_FORCE) if name == "LQR" else neural_force(state, model)
        state = step(state, force)
        angle = abs(np.rad2deg(state[2]))
        peak_angle = max(peak_angle, angle)
        peak_position = max(peak_position, abs(state[0]))
        if not np.all(np.isfinite(state)) or angle > 35 or abs(state[0]) > 3.8:
            return {"controlador": name, "angulo_inicial_grados": initial_degrees,
                    "empujon_m_s": push, "estable_10_s": False,
                    "angulo_max_grados": peak_angle, "posicion_max_m": peak_position}
    return {"controlador": name, "angulo_inicial_grados": initial_degrees,
            "empujon_m_s": push, "estable_10_s": True,
            "angulo_max_grados": peak_angle, "posicion_max_m": peak_position}


if __name__ == "__main__":
    results = []
    with np.load(MODEL) as model:
        gain = lqr_gain()
        for angle in (-12, -6, 0, 6, 12):
            for push in (-0.5, 0, 0.5):
                for name in ("LQR", "red"):
                    results.append(run(name, angle, push, gain, model))
    output = Path(__file__).with_name("resultados_simulacion.csv")
    with output.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)
    for name in ("LQR", "red"):
        rows = [r for r in results if r["controlador"] == name]
        print(f"{name}: {sum(r['estable_10_s'] for r in rows)}/{len(rows)} sin caída; "
              f"máximo ángulo: {max(r['angulo_max_grados'] for r in rows):.2f}°; "
              f"máximo desplazamiento: {max(r['posicion_max_m'] for r in rows):.2f} m")
    print(f"Resultados guardados en {output.name}")
