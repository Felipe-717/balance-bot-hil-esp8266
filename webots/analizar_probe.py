"""Comprueba la rodada y los pulsos del ensayo balance_bot_probe.wbt."""
import csv
import math
from pathlib import Path


def main():
    path = Path(__file__).with_name("probe_ruedas.csv")
    with path.open(encoding="utf-8", newline="") as stream:
        rows = [{key: float(value) for key, value in row.items()} for row in csv.DictReader(stream)]
    if not rows or rows[-1]["t"] < 5.9:
        raise RuntimeError("El ensayo está incompleto; ejecuta primero balance_bot_probe.wbt")
    for start, end, sign in ((0.99, 1.30, 1), (2.99, 3.30, -1)):
        before = min(rows, key=lambda row: abs(row["t"] - start))
        after = min(rows, key=lambda row: abs(row["t"] - end))
        left = after["left_encoder"] - before["left_encoder"]
        right = after["right_encoder"] - before["right_encoder"]
        pitch = after["theta"] - before["theta"]
        distance = after["x"] - before["x"]
        # Los encoders miden rotación relativa al chasis, no al suelo.
        roll_distance = 0.10 * ((left + right) / 2 + pitch)
        if sign * left <= 0 or sign * right <= 0 or abs(left - right) > 0.01:
            raise AssertionError("Los encoders no giraron simétricamente en el sentido esperado")
        if sign * distance < 0.001:
            raise AssertionError("El pulso no desplazó el robot al menos 1 mm en el sentido esperado")
        if abs(distance - roll_distance) > 0.001:
            raise AssertionError("El desplazamiento no coincide con la rodadura estimada")
        print(f"Pulso {sign:+d}: encoders {left:.4f}/{right:.4f} rad, "
              f"desplazamiento {distance:.6f} m, rodadura estimada {roll_distance:.6f} m")
    max_angle = max(abs(row["theta"]) for row in rows)
    if max_angle >= math.radians(35):
        raise AssertionError("El robot se inclinó más de 35 grados")
    print(f"Ángulo máximo durante el ensayo: {math.degrees(max_angle):.2f}°")


if __name__ == "__main__":
    main()
