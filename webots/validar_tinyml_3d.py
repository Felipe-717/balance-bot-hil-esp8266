"""Ensaya la red 3D en el motor físico Webots, sin usar la placa."""
import csv
import json
import math
from pathlib import Path
import re
import subprocess

HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
WEBOTS = PROJECT / ".tools/Webots/msys64/mingw64/bin/webots.exe"
TEMPLATE = HERE / "worlds/balance_bot_test.wbt"


def main():
    report_path = HERE / "validacion_tinyml_webots_8s.json"
    if report_path.exists():
        raise FileExistsError(f"No se sobrescribirá {report_path}")
    template = TEMPLATE.read_text(encoding="utf-8")
    results = []
    for name, angle in (("base", 0.02), ("p5", math.radians(5)), ("m5", -math.radians(5)),
                        ("p10", math.radians(10)), ("m10", -math.radians(10))):
        world = HERE / "worlds" / f"validacion_red_8s_temporal_{name}.wbt"
        csv_path = HERE / f"validacion_red_8s_{name}.csv"
        if world.exists() or csv_path.exists():
            raise FileExistsError(f"No se sobrescribirá {world} ni {csv_path}")
        args = f'controllerArgs [ "--mode" "nn3d_probe" "--duration" "8" "--csv" "../../{csv_path.name}" ]'
        text = template.replace("rotation 1 0 0 0.02", f"rotation 1 0 0 {angle:.12f}", 1)
        text, count = re.subn(r"controllerArgs\s*\[[^]]*\]", args, text, count=1)
        if count != 1:
            raise RuntimeError("No se pudo preparar el mundo de prueba")
        world.write_text(text, encoding="utf-8")
        try:
            process = subprocess.run([str(WEBOTS), "--batch", "--mode=fast", "--stdout", "--stderr", str(world)],
                                     cwd=PROJECT, capture_output=True, text=True, timeout=60)
            if process.returncode or not csv_path.is_file():
                raise RuntimeError(f"Falló Webots en {name}: {process.returncode}\n{process.stdout}\n{process.stderr}")
        finally:
            world.unlink(missing_ok=True)
        with csv_path.open(encoding="utf-8", newline="") as stream:
            rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
        if not rows:
            raise RuntimeError(f"Sin mediciones en {name}")
        last = rows[-1]
        max_angle = max(abs(row["theta"]) for row in rows)
        max_force = max(abs(row["u"]) for row in rows)
        passed = (last["t"] >= 7.98 and max_angle < math.radians(35)
                  and abs(last["theta"]) < 0.01 and abs(last["omega"]) < 0.05
                  and abs(last["v"]) < 0.04 and max_force < 9.99)
        result = {"scenario": name, "passed": passed, "time_s": last["t"],
                  "max_angle_deg": math.degrees(max_angle), "max_force_N": max_force,
                  "final_angle_rad": last["theta"], "final_speed_mps": last["v"], "csv": csv_path.name}
        results.append(result)
        print(json.dumps(result, ensure_ascii=False), flush=True)
        if not passed:
            raise RuntimeError(f"La red no cumplió el escenario {name}")
    with report_path.open("x", encoding="utf-8") as stream:
        json.dump({"status": "passed", "scope": "Cinco escenarios Webots ideales con pulsos, 8 s; inferencia en PC",
                   "scenarios": results}, stream, indent=2, ensure_ascii=False)


if __name__ == "__main__":
    main()
