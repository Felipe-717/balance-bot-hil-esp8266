"""Prueba HIL por pasos y compara la inferencia del ESP8266 con Python."""
import argparse
import time

import numpy as np

from robot import DT, HILLink, MODEL, neural_force, push_base, step


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    args = parser.parse_args()
    state = np.array([0.0, 0.0, np.deg2rad(6), 0.0])
    latencies, errors = [], []
    link = HILLink(args.port, timeout=0.2)
    try:
        # Abrir el puerto puede reiniciar la placa y emitir mensajes de arranque.
        time.sleep(2)
        link.select_model("2D")
        with np.load(MODEL) as model:
            started = time.perf_counter()
            for sample in range(1000):
                if sample == 200:
                    state = push_base(state, 0.5)
                force, _, latency = link.command(state)
                errors.append(abs(force - neural_force(state, model)))
                latencies.append(latency)
                state = step(state, force)
                if abs(state[2]) > np.deg2rad(35) or abs(state[0]) > 3.8:
                    raise RuntimeError(f"El modelo cayó en el paso {sample + 1}")
            elapsed = time.perf_counter() - started
    finally:
        link.close()
    print(f"Pasos HIL: {len(latencies)}; simulación: {len(latencies) * DT:.1f} s; tiempo real: {elapsed:.2f} s")
    print(f"Ángulo final: {np.rad2deg(state[2]):.4f}°; posición final: {state[0]:.4f} m")
    print(f"Latencia serial media/p95/máxima: {np.mean(latencies):.2f}/{np.percentile(latencies, 95):.2f}/{max(latencies):.2f} ms")
    print(f"Error máximo ESP8266 vs Python: {max(errors):.7f} N")
    if max(errors) > 0.001:
        raise SystemExit("La diferencia entre las inferencias excedió la tolerancia de 0.001 N")


if __name__ == "__main__":
    main()
