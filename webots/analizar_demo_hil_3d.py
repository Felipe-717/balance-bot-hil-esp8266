"""Verifica la demostración de avance, giros y retroceso registrada en Webots.

Segmenta el CSV por las referencias v_ref y steer_ref, así que sirve para cualquier
duración, con o sin --demo-loop, con giros de cualquier longitud y con el perfil largo
(que agrega x, force_n y torques: recorrido a lo largo del rumbo, velocidad y saturación).
"""
import argparse
import csv
import math
from pathlib import Path

SETTLE_S = 0.5  # tiempo tras el fin de un giro para medir el yaw alcanzado
SPEED_WINDOW = 10  # muestras (0,1 s) para suavizar la velocidad
SATURATED_NM = 0.499  # torque máximo por motor: 0,50 Nm


def load_rows(path):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        return [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]


def unwrap(angles):
    result, offset, previous = [], 0.0, None
    for angle in angles:
        if previous is not None:
            jump = angle - previous
            offset -= 2.0 * math.pi * round(jump / (2.0 * math.pi))
        previous = angle
        result.append(angle + offset)
    return result


def segments(rows):
    """Tramos contiguos con la misma referencia no nula: (tipo, primera_fila, última_fila)."""
    def kind(row):
        side = "derecha" if row["steer_ref"] > 0 else "izquierda"
        if row["steer_ref"] != 0:
            return f"arco {side}" if row["v_ref"] != 0 else side
        if row["v_ref"] > 0:
            return "avance"
        return "retroceso" if row["v_ref"] < 0 else None

    found, start, current = [], 0, None
    for index, row in enumerate(rows + [None]):
        value = kind(row) if row else None
        if value != current:
            if current is not None:
                found.append((current, start, index - 1))
            start, current = index, value
    return found


def heading_steps(rows, yaw):
    """Avance de cada fila a lo largo del rumbo (m); sin columna x usa solo z."""
    steps = [0.0]
    for k in range(1, len(rows)):
        dz = rows[k]["z"] - rows[k - 1]["z"]
        if "x" in rows[k]:
            steps.append((rows[k]["x"] - rows[k - 1]["x"]) * math.sin(yaw[k]) + dz * math.cos(yaw[k]))
        else:
            steps.append(dz)
    return steps


def longest_saturation_s(rows, first, last):
    """Tramo continuo más largo (s) con algún motor en torque máximo."""
    if "left_torque_nm" not in rows[0]:
        return 0.0
    longest = run_start = None
    best = 0.0
    for k in range(first, last + 1):
        saturated = max(abs(rows[k]["left_torque_nm"]), abs(rows[k]["right_torque_nm"])) >= SATURATED_NM
        if saturated and run_start is None:
            run_start = rows[k]["t"]
        if run_start is not None and (not saturated or k == last):
            best = max(best, rows[k]["t"] - run_start)
            run_start = None
    return best


def analyze_rows(rows, max_pitch_deg=15.0, max_saturation_s=0.5):
    """Devuelve (métricas, errores). Los giros se miden al final y tras SETTLE_S de reposo."""
    if not rows:
        raise ValueError("El CSV de la demostración está vacío")
    yaw = unwrap([row["yaw"] for row in rows])
    times = [row["t"] for row in rows]
    steps = heading_steps(rows, yaw)
    result = {"duration_s": times[-1], "samples": len(rows), "phases": []}
    found = segments(rows)
    for kind, first, last in found:
        phase = {"kind": kind, "t_start": times[first], "t_end": times[last],
                 "path_m": sum(steps[first + 1:last + 1])}
        phase["dz_m"] = phase["path_m"]
        speeds = [abs(sum(steps[k - SPEED_WINDOW + 1:k + 1])) / (times[k] - times[k - SPEED_WINDOW])
                  for k in range(max(first + SPEED_WINDOW, SPEED_WINDOW), last + 1)
                  if times[k] > times[k - SPEED_WINDOW]]
        phase["max_speed_mps"] = max(speeds) if speeds else 0.0
        if kind not in ("avance", "retroceso"):
            settled = min(range(len(rows)), key=lambda i: abs(times[i] - (times[last] + SETTLE_S)))
            phase["yaw_end_deg"] = math.degrees(yaw[last] - yaw[first])
            phase["yaw_settled_deg"] = math.degrees(yaw[settled] - yaw[first])
        phase["max_saturation_s"] = longest_saturation_s(rows, first, last)
        result["phases"].append(phase)
    result["max_pitch_deg"] = math.degrees(max(abs(row["theta"]) for row in rows))
    result["max_saturation_s"] = longest_saturation_s(rows, 0, len(rows) - 1)
    errors = []
    kinds = {phase["kind"] for phase in result["phases"]}
    for needed in ("avance", "retroceso", "derecha", "izquierda"):
        if needed not in kinds:
            errors.append(f"falta la fase {needed}")
    if result["phases"] and found[-1][2] == len(rows) - 1:
        # la última fase quedó cortada por el fin de la simulación: se informa pero no se exige
        result["phases"][-1]["incompleta"] = True
    min_yaw = math.degrees(0.05)
    for phase in result["phases"]:
        if phase.get("incompleta"):
            continue
        kind, at = phase["kind"], f"t={phase['t_start']:.2f}"
        if kind == "avance" and phase["path_m"] < 0.02:
            errors.append(f"avance insuficiente en {at}")
        if kind == "retroceso" and phase["path_m"] > -0.02:
            errors.append(f"retroceso insuficiente en {at}")
        if kind.endswith("derecha") and phase["yaw_settled_deg"] < min_yaw:
            errors.append(f"giro a la derecha insuficiente en {at}")
        if kind.endswith("izquierda") and phase["yaw_settled_deg"] > -min_yaw:
            errors.append(f"giro a la izquierda insuficiente en {at}")
    if result["max_pitch_deg"] > max_pitch_deg:
        errors.append(f"la inclinación superó {max_pitch_deg:g} grados")
    if result["max_saturation_s"] > max_saturation_s:
        errors.append(f"torque saturado {result['max_saturation_s']:.2f} s seguidos")
    return result, errors


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path, default=Path(__file__).with_name("demo_hil_3d_v3.csv"))
    parser.add_argument("--max-pitch-deg", type=float, default=15.0)
    parser.add_argument("--max-saturation-s", type=float, default=0.5)
    args = parser.parse_args(argv)
    result, errors = analyze_rows(load_rows(args.csv), args.max_pitch_deg, args.max_saturation_s)
    for phase in result["phases"]:
        line = (f"{phase['kind']:<16} {phase['t_start']:6.2f}-{phase['t_end']:6.2f} s  "
                f"recorrido {phase['path_m']:+.3f} m  vmax {phase['max_speed_mps']:.3f} m/s")
        if "yaw_end_deg" in phase:
            line += f"  yaw {phase['yaw_end_deg']:+.1f}° al terminar, {phase['yaw_settled_deg']:+.1f}° tras {SETTLE_S:g} s"
        if phase["max_saturation_s"] > 0:
            line += f"  sat {phase['max_saturation_s']:.2f} s"
        print(line + ("  (incompleta, no se evalúa)" if phase.get("incompleta") else ""))
    print(f"Inclinación máxima {result['max_pitch_deg']:.2f}° en {result['samples']} muestras, "
          f"{result['duration_s']:.2f} s; saturación continua máxima {result['max_saturation_s']:.2f} s")
    if errors:
        raise AssertionError("; ".join(errors))


if __name__ == "__main__":
    main()
