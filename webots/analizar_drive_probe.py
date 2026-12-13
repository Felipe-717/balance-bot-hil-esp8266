"""Valida pulsos de torque común y diferencial registrados por Webots."""
import argparse
import csv
import math
from pathlib import Path


REQUIRED = {"t", "z", "theta", "yaw", "left_encoder", "right_encoder",
            "stabilizing_force", "left_probe_torque", "right_probe_torque",
            "left_torque", "right_torque"}


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


def nearest(rows, time_s):
    return min(rows, key=lambda row: abs(row["t"] - time_s))


def analyze_rows(rows, min_motion=1e-4):
    if not rows:
        raise ValueError("CSV vacío")
    expected = (
        ("comun positivo", 0.50, 0.80, "common", 1),
        ("comun negativo", 1.20, 1.50, "common", -1),
        ("diferencial positivo", 2.00, 2.30, "differential", 1),
        ("diferencial inverso", 3.00, 3.30, "differential", -1),
    )
    measurements = {}
    for label, start, end, kind, sign in expected:
        before, after = nearest(rows, start - 0.01), nearest(rows, end)
        middle = nearest(rows, (start + end) / 2)
        if middle["t"] < start or middle["t"] >= end:
            raise ValueError(f"No hay muestras durante el pulso {label}")
        left_torque, right_torque = middle["left_probe_torque"], middle["right_probe_torque"]
        if max(abs(row["left_torque"]) for row in (before, middle, after)) > 0.500001 or \
                max(abs(row["right_torque"]) for row in (before, middle, after)) > 0.500001:
            raise AssertionError(f"{label}: torque total excede el máximo del motor")
        if kind == "common":
            if sign * left_torque <= 0 or sign * right_torque <= 0:
                raise AssertionError(f"{label}: ambas ruedas deben recibir el mismo signo")
            if abs(left_torque - right_torque) > 1e-6:
                raise AssertionError(f"{label}: torques no comunes")
            delta_z = after["z"] - before["z"]
            delta_left = after["left_encoder"] - before["left_encoder"]
            delta_right = after["right_encoder"] - before["right_encoder"]
            if sign * delta_z <= min_motion:
                raise AssertionError(f"{label}: avance z no coincide con el torque (Δz={delta_z:.6g} m)")
            if sign * delta_left <= 0 or sign * delta_right <= 0:
                raise AssertionError(f"{label}: ruedas no giraron en el sentido común")
            measurements[label] = {"delta_z_m": delta_z, "delta_left_rad": delta_left,
                                   "delta_right_rad": delta_right}
        else:
            if sign * left_torque <= 0 or sign * right_torque >= 0:
                raise AssertionError(f"{label}: se requieren torques de signo opuesto")
            # Compare yaw rate before the pulse with the yaw rate over its
            # final 100 ms. Angle is cumulative, so an inverse pulse may brake
            # a previous turn while yaw itself continues in the same direction.
            pre_start, pulse_start = nearest(rows, start - 0.10), nearest(rows, start)
            pulse_end, post_end = nearest(rows, end - 0.10), nearest(rows, end)
            dt_pre = pulse_start["t"] - pre_start["t"]
            dt_post = post_end["t"] - pulse_end["t"]
            if dt_pre <= 0 or dt_post <= 0:
                raise ValueError(f"Muestras insuficientes para medir velocidad angular en {label}")
            yaw_rate_before = wrap(pulse_start["yaw"] - pre_start["yaw"]) / dt_pre
            yaw_rate_after = wrap(post_end["yaw"] - pulse_end["yaw"]) / dt_post
            delta_yaw_rate = yaw_rate_after - yaw_rate_before
            if abs(delta_yaw_rate) <= 0.2:
                raise AssertionError(f"{label}: no se detectó cambio significativo de velocidad de yaw")
            measurements[label] = {"delta_yaw_rad": wrap(after["yaw"] - before["yaw"]),
                                   "yaw_rate_before_rad_s": yaw_rate_before,
                                   "yaw_rate_after_rad_s": yaw_rate_after,
                                   "delta_yaw_rate_rad_s": delta_yaw_rate}

    acceleration_positive = measurements["diferencial positivo"]["delta_yaw_rate_rad_s"]
    acceleration_inverse = measurements["diferencial inverso"]["delta_yaw_rate_rad_s"]
    if acceleration_positive * acceleration_inverse >= 0:
        raise AssertionError("Invertir el torque diferencial no invirtió el cambio de velocidad angular")
    max_pitch = max(abs(row["theta"]) for row in rows)
    if max_pitch >= math.radians(60):
        raise AssertionError("La postura superó el corte de caída de 60 grados")
    return measurements, max_pitch


def read_csv(path):
    with Path(path).open(encoding="utf-8", newline="") as stream:
        reader = csv.DictReader(stream)
        if not REQUIRED.issubset(reader.fieldnames or ()):
            raise ValueError(f"Columnas faltantes: {sorted(REQUIRED - set(reader.fieldnames or ())) }")
        rows = [{key: float(value) for key, value in row.items()} for row in reader]
    if not rows or rows[-1]["t"] < 3.9:
        raise ValueError("El registro debe cubrir los cuatro pulsos hasta al menos 3.9 s")
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path,
                        default=Path(__file__).with_name("drive_probe_stabilized.csv"))
    args = parser.parse_args()
    measurements, max_pitch = analyze_rows(read_csv(args.csv))
    for label, result in measurements.items():
        metrics = ", ".join(f"{name}={value:+.6f}" for name, value in result.items())
        print(f"{label}: {metrics}")
    print(f"Inclinación máxima: {math.degrees(max_pitch):.2f}°")


if __name__ == "__main__":
    main()
