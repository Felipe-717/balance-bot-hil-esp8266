"""Ensaya una ganancia candidata en seis escenarios físicos de Webots."""
import csv
import json
import math
from pathlib import Path
import subprocess


HERE = Path(__file__).resolve().parent
PROJECT = HERE.parent
WEBOTS = PROJECT / ".tools/Webots/msys64/mingw64/bin/webots.exe"
CANDIDATE = HERE / "lqr_webots_candidate_r05.json"
ACTIVE = HERE / "lqr_webots.json"
VALIDATED = HERE / "lqr_webots_validated.json"
WORLD_TEMPLATE = HERE / "worlds/balance_bot_test.wbt"


def main():
    if ACTIVE.exists() or VALIDATED.exists():
        raise FileExistsError("Ya existe una ganancia activa o validada; no se sobrescribirá")
    candidate = json.loads(CANDIDATE.read_text(encoding="utf-8"))
    template = WORLD_TEMPLATE.read_text(encoding="utf-8")
    cases = [("base", 0.02, "identify", 10), ("p5", math.radians(5), "identify", 6),
             ("m5", -math.radians(5), "identify", 6), ("p10", math.radians(10), "identify", 6),
             ("m10", -math.radians(10), "identify", 6), ("impulso", 0.02, "probe", 6)]
    results = []
    worlds = []
    active_created = False
    try:
        # El controlador usa este nombre; existe solo durante el ensayo.
        with ACTIVE.open("x", encoding="utf-8") as stream:
            active_created = True
            json.dump(candidate, stream)
        for name, angle, mode, duration in cases:
            world = HERE / "worlds" / f"validacion_temporal_{name}.wbt"
            csv_path = HERE / f"validacion_r05_{name}.csv"
            if world.exists() or csv_path.exists():
                raise FileExistsError(f"No se sobrescribirá {world} ni {csv_path}")
            args = f'controllerArgs [ "--mode" "{mode}" "--duration" "{duration}" "--excitation" "0" "--csv" "../../{csv_path.name}" ]'
            text = template.replace("rotation 1 0 0 0.02", f"rotation 1 0 0 {angle:.12f}", 1)
            import re
            text, count = re.subn(r"controllerArgs\s*\[[^]]*\]", args, text, count=1)
            if count != 1 or text == template:
                raise RuntimeError("No se pudo configurar el mundo de prueba")
            world.write_text(text, encoding="utf-8")
            worlds.append(world)
            process = subprocess.run([str(WEBOTS), "--batch", "--mode=fast", "--stdout", "--stderr", str(world)],
                                     cwd=PROJECT, capture_output=True, text=True, timeout=60)
            if process.returncode or not csv_path.is_file():
                raise RuntimeError(f"Falló Webots en {name}: {process.returncode}\n{process.stdout}\n{process.stderr}")
            with csv_path.open(encoding="utf-8", newline="") as stream:
                rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(stream)]
            if not rows:
                raise RuntimeError(f"Sin mediciones en {name}")
            last = rows[-1]
            max_angle = max(abs(row["theta"]) for row in rows)
            max_force = max(abs(row["u"]) for row in rows)
            passed = (last["t"] >= duration - 0.02 and max_angle < math.radians(35)
                      and abs(last["theta"]) < 0.01 and abs(last["omega"]) < 0.05
                      and abs(last["v"]) < 0.04 and max_force < 9.99)
            result = {"scenario": name, "passed": passed, "time_s": last["t"],
                      "max_angle_deg": math.degrees(max_angle), "max_force_N": max_force,
                      "final_angle_rad": last["theta"], "final_speed_mps": last["v"], "csv": csv_path.name}
            results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
            if not passed:
                raise RuntimeError(f"El escenario {name} no cumple los criterios definidos")
        candidate["validation_status"] = "validated"
        candidate["validation_scope"] = "Webots, ruedas corregidas, seis escenarios ideales; no garantiza otros casos ni hardware físico"
        candidate["validation_scenarios"] = results
        with VALIDATED.open("x", encoding="utf-8") as stream:
            json.dump(candidate, stream, indent=2, ensure_ascii=False)
        print(f"Ganancia verificada dentro del alcance indicado: {VALIDATED}")
    finally:
        for world in worlds:
            world.unlink(missing_ok=True)
        if active_created:
            ACTIVE.unlink(missing_ok=True)


if __name__ == "__main__":
    main()
