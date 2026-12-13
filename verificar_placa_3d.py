"""Compara la red 3D ejecutada en el ESP8266 con la misma red en Python (muestras aleatorias)."""
import argparse
import json

import numpy as np

from robot import HILLink


def python_force(states, path="webots/modelo_tinyml_3d.npz"):
    d = np.load(path)
    hidden = np.maximum(0.0, (states / d["scale"]) @ d["w1"] + d["b1"])
    limit = float(d["output_limit_N"])
    return np.clip((hidden @ d["w2"] + d["b2"]) * limit, -limit, limit)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--muestras", type=int, default=500)
    parser.add_argument("--json", default="webots/verificacion_placa_3d.json")
    args = parser.parse_args()
    rng = np.random.default_rng(20261202)
    scale = np.load("webots/modelo_tinyml_3d.npz")["scale"]
    states = rng.uniform(-1.0, 1.0, (args.muestras, 4)) * scale
    link = HILLink(args.port, timeout=0.5)
    link.select_model("3D")
    board, latencies = [], []
    for state in states:
        force, _, latency = link.command(state)
        board.append(force)
        latencies.append(latency)
    error = np.abs(np.asarray(board) - python_force(states))
    result = {
        "muestras": args.muestras, "semilla": 20261202,
        "error_abs_medio_N": float(error.mean()), "error_abs_max_N": float(error.max()),
        "latencia_media_ms": float(np.mean(latencies)), "latencia_p95_ms": float(np.percentile(latencies, 95)),
        "latencia_max_ms": float(np.max(latencies)),
    }
    print(json.dumps(result, indent=2, ensure_ascii=False))
    with open(args.json, "w", encoding="utf-8") as f:
        json.dump(result, f, indent=2, ensure_ascii=False)
    assert result["error_abs_max_N"] < 1e-3, "la placa difiere de Python más de 1 mN"


if __name__ == "__main__":
    main()
