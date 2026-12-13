"""Entrena y evalúa una red 4-16-1 que imita el LQR de Webots.

El modelo exportado queda separado del firmware y de los artefactos 2D.
Un maestro validado no implica que la red esté validada en Webots;
--allow-candidate conserva y muestra el estado no validado del maestro.
"""
import argparse
import ctypes
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np
from sklearn.neural_network import MLPRegressor


HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
STATE_ORDER = ["x_error_m", "velocity_mps", "pitch_rad", "pitch_rate_rad_s"]
THETA_SIGN = "positive pitch means top leans toward +z"
INPUT_UNIT = "N (virtual longitudinal force; controller maps to equal wheel torques)"
SCALE = np.array([1.0, 2.0, 0.2, 2.0], dtype=np.float64)
OUTPUT_LIMIT_N = 10.0
MODEL_ARCHITECTURE = "4-16-1; ReLU hidden, linear output normalized to +/-10 N"


def load_lqr(path, allow_candidate=False, allow_synthetic=False):
    """Lee contrato del maestro; jamás infiere validez por sus ganancias."""
    try:
        spec = json.loads(Path(path).read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"No se pudo leer JSON LQR: {exc}") from exc

    status = spec.get("validation_status")
    if status == "validated":
        pass
    elif status == "synthetic-test-only" and allow_synthetic:
        pass
    elif allow_candidate and isinstance(status, str) and status.startswith("candidate"):
        pass
    else:
        raise ValueError(
            "El maestro debe declarar validation_status='validated'. "
            "Para inspeccionar un candidato use --allow-candidate; el resultado seguirá marcado no validado."
        )

    if spec.get("state_order") != STATE_ORDER:
        raise ValueError(f"state_order debe ser exactamente {STATE_ORDER}")
    if spec.get("theta_sign") != THETA_SIGN:
        raise ValueError("theta_sign no coincide con la convención Webots (+pitch hacia +Z)")
    if spec.get("input_unit") != INPUT_UNIT:
        raise ValueError("input_unit debe declarar fuerza longitudinal virtual en N")
    expected_law = "u_N = clip(-K @ state, -u_limit_N, +u_limit_N)"
    if spec.get("law") != expected_law:
        raise ValueError("law debe ser la ley LQR saturada u=clip(-K·state)")

    try:
        k = np.asarray(spec["K"], dtype=np.float64)
        limit = float(spec["u_limit_N"])
        dt = float(spec["dt_s"])
    except (KeyError, TypeError, ValueError) as exc:
        raise ValueError("El JSON requiere K, u_limit_N y dt_s numéricos") from exc
    if k.shape != (4,) or not np.all(np.isfinite(k)):
        raise ValueError("K debe tener cuatro ganancias finitas en el orden de estados declarado")
    if not np.isfinite(limit) or not np.isclose(limit, OUTPUT_LIMIT_N, atol=1e-9):
        raise ValueError("La salida TinyML compatible con ESP está normalizada a ±10 N")
    if not np.isfinite(dt) or not 0 < dt <= 0.1:
        raise ValueError("dt_s debe ser finito y estar entre 0 y 0.1 s")

    ad = spec.get("A_d")
    bd = spec.get("B_d")
    bias = spec.get("identified_affine_bias_per_step", [0.0] * 4)
    if ad is None or bd is None:
        ad_array = bd_array = None
    else:
        ad_array = np.asarray(ad, dtype=np.float64)
        bd_array = np.asarray(bd, dtype=np.float64).reshape(-1)
        if ad_array.shape != (4, 4) or bd_array.shape != (4,):
            raise ValueError("A_d y B_d deben tener formas 4x4 y 4")
        if not np.all(np.isfinite(ad_array)) or not np.all(np.isfinite(bd_array)):
            raise ValueError("A_d y B_d deben contener solo valores finitos")
    bias_array = np.asarray(bias, dtype=np.float64)
    if bias_array.shape != (4,) or not np.all(np.isfinite(bias_array)):
        raise ValueError("identified_affine_bias_per_step debe tener cuatro valores finitos")
    return {
        "spec": spec,
        "status": status,
        "K": k,
        "limit": limit,
        "dt": dt,
        "A_d": ad_array,
        "B_d": bd_array,
        "bias": bias_array,
    }


def format_array(values):
    return ", ".join(f"{float(value):.9e}f" for value in np.ravel(values))


def header_text(model, validation_status):
    w1, b1, w2, b2 = model
    return (
        "// TinyML de Webots; generado por entrenar_tinyml_3d.py.\n"
        f"// Estado del maestro LQR: {validation_status}\n"
        "// Entradas SI: x_error [m], velocidad [m/s], pitch [rad], pitch_rate [rad/s].\n"
        "// Salida lineal normalizada; tinyml.c escala y limita a +/-10 N.\n"
        "#ifndef MODELO_TINYML_3D_H\n#define MODELO_TINYML_3D_H\n"
        "#pragma once\n"
        f"static const float SCALE[4] = {{{format_array(SCALE)}}};\n"
        "static const float W1[4][16] = {\n"
        + ",\n".join(f"    {{{format_array(row)}}}" for row in w1)
        + "\n};\n"
        + f"static const float B1[16] = {{{format_array(b1)}}};\n"
        + f"static const float W2[16] = {{{format_array(w2)}}};\n"
        + f"static const float B2 = {float(b2):.9e}f;\n"
        + "#endif\n"
    )


def model_predict(states, model):
    w1, b1, w2, b2 = model
    hidden = np.maximum(0.0, (np.asarray(states) / SCALE) @ w1 + b1)
    return np.clip((hidden @ w2 + b2) * OUTPUT_LIMIT_N,
                   -OUTPUT_LIMIT_N, OUTPUT_LIMIT_N)


def regression_metrics(reference, prediction):
    error = np.asarray(prediction) - np.asarray(reference)
    return {
        "mae_N": float(np.mean(np.abs(error))),
        "rmse_N": float(np.sqrt(np.mean(error**2))),
        "max_abs_N": float(np.max(np.abs(error))),
        "mae_percent_of_20N_span": float(100 * np.mean(np.abs(error)) / 20.0),
        "rmse_percent_of_20N_span": float(100 * np.sqrt(np.mean(error**2)) / 20.0),
        "max_abs_percent_of_20N_span": float(100 * np.max(np.abs(error)) / 20.0),
    }


def run_closed_loop(controller, initial, impulse, lqr, model, steps=1000):
    """Prueba en el modelo lineal identificado; no reemplaza Webots real."""
    state = initial.astype(np.float64, copy=True)
    states, actions = [], []
    for index in range(steps):
        if index == steps // 5:
            state[1] += impulse
        states.append(state.copy())
        teacher = float(np.clip(-lqr["K"] @ state, -lqr["limit"], lqr["limit"]))
        action = teacher if controller == "LQR" else float(model_predict(state[None, :], model)[0])
        actions.append(action)
        state = lqr["A_d"] @ state + lqr["B_d"] * action + lqr["bias"]
        if not np.all(np.isfinite(state)) or abs(state[0]) >= 3.8 or abs(state[2]) >= np.deg2rad(35):
            return {
                "stable_10_s": False,
                "steps": index + 1,
                "peak_abs_x_m": float(max(abs(s[0]) for s in states)),
                "peak_abs_pitch_deg": float(max(abs(np.rad2deg(s[2])) for s in states)),
                "max_action_error_vs_lqr_N": None,
            }
    teacher_actions = np.clip(-np.asarray(states) @ lqr["K"], -lqr["limit"], lqr["limit"])
    action_error = np.asarray(actions) - teacher_actions
    return {
        "stable_10_s": True,
        "steps": steps,
        "peak_abs_x_m": float(max(abs(s[0]) for s in states)),
        "peak_abs_pitch_deg": float(max(abs(np.rad2deg(s[2])) for s in states)),
        "max_action_error_vs_lqr_N": float(np.max(np.abs(action_error))),
    }


def closed_loop_eval(lqr, model, seed, synthetic=False):
    if lqr["A_d"] is None or lqr["B_d"] is None:
        return {"available": False, "reason": "JSON LQR no contiene A_d y B_d"}
    closed_poles = np.linalg.eigvals(lqr["A_d"] - np.outer(lqr["B_d"], lqr["K"]))
    radius = float(np.max(np.abs(closed_poles)))
    if not np.isfinite(radius) or radius >= 1:
        return {"available": False, "reason": f"A_d-B_dK no es estable (radio espectral {radius:.5g})"}

    angles = (-10, 0, 10) if synthetic else (-15, 0, 15)
    impulses = (0.0, -0.2, 0.2) if synthetic else (-0.5, 0.0, 0.5)
    initials = [np.array([x, v, np.deg2rad(angle), omega], dtype=float)
                for x in (-0.25, 0.0, 0.25)
                for v in (-0.5, 0.0, 0.5)
                for angle in angles
                for omega in (-0.5, 0.5)]
    results = {name: [] for name in ("LQR", "TinyML")}
    for initial in initials:
        for impulse in impulses:
            for name in results:
                results[name].append(run_closed_loop(name, initial, impulse, lqr, model))
    summary = {"available": True, "model_spectral_radius_A_minus_BK": radius,
               "linear_model_only": True, "controllers": {}}
    for name, rows in results.items():
        summary["controllers"][name] = {
            "stable_scenarios": sum(row["stable_10_s"] for row in rows),
            "total_scenarios": len(rows),
            "max_peak_abs_pitch_deg": max(row["peak_abs_pitch_deg"] for row in rows),
            "max_peak_abs_x_m": max(row["peak_abs_x_m"] for row in rows),
            "max_action_error_vs_lqr_N": max(
                (row["max_action_error_vs_lqr_N"] or 0.0) for row in rows
            ),
        }
    summary["bias_included"] = bool(np.any(lqr["bias"]))
    return summary


def c_float32_check(model, header, seed=9107, count=1000):
    """Compila tinyml.c con el 3D header temporal y compara salida float32."""
    compiler = shutil.which("gcc")
    if not compiler:
        return {"available": False, "reason": "gcc no está en PATH"}
    tinyml_c = ROOT / "tinyml.c"
    if not tinyml_c.is_file():
        return {"available": False, "reason": "tinyml.c no está en la raíz del proyecto"}

    rng = np.random.default_rng(seed)
    states = rng.uniform(-1.0, 1.0, (count, 4)) * SCALE
    expected = model_predict(states, model)
    with tempfile.TemporaryDirectory(prefix="tinyml3d-") as temporary:
        temp = Path(temporary)
        (temp / "modelo_tinyml.h").write_text(header, encoding="utf-8")
        source = temp / "tinyml.c"
        shutil.copy2(tinyml_c, source)
        library = temp / ("tinyml.dll" if os.name == "nt" else "libtinyml.so")
        command = [compiler, "-shared", "-O2", "-o", str(library), str(source)]
        if os.name != "nt":
            command.insert(1, "-fPIC")
        subprocess.run(command, check=True, capture_output=True, text=True)
        c_model = ctypes.CDLL(str(library))
        c_model.tinyml_predict.argtypes = [ctypes.POINTER(ctypes.c_float)]
        c_model.tinyml_predict.restype = ctypes.c_float
        actual = []
        for state in states:
            values = (ctypes.c_float * 4)(*state)
            actual.append(c_model.tinyml_predict(values))
        if os.name == "nt":
            free_library = ctypes.WinDLL("kernel32", use_last_error=True).FreeLibrary
            free_library.argtypes = [ctypes.c_void_p]
            free_library.restype = ctypes.c_int
            if not free_library(ctypes.c_void_p(c_model._handle)):
                raise OSError("No se pudo liberar la DLL de la comprobación C")
        metrics = regression_metrics(expected, actual)
        if metrics["max_abs_N"] >= 0.001:
            raise AssertionError(f"tinyml.c float32 no coincide con Python: {metrics}")
        return {"available": True, "samples": count, **metrics}


def write_exclusive(path, data, force=False):
    """Crea artefactos 3D por nombre exacto; no toca modelo 2D ni firmware."""
    flags = os.O_WRONLY | os.O_CREAT | (os.O_TRUNC if force else os.O_EXCL)
    fd = os.open(path, flags, 0o600)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(data)
    except Exception:
        try:
            os.unlink(path)
        except OSError:
            pass
        raise


def train_and_report(lqr, samples, seed):
    rng = np.random.default_rng(seed)
    states = rng.uniform(-1.0, 1.0, (samples, 4)) * SCALE
    teacher = np.clip(-states @ lqr["K"], -lqr["limit"], lqr["limit"])
    model = MLPRegressor(
        hidden_layer_sizes=(16,), activation="relu", solver="adam", random_state=seed,
        max_iter=500, early_stopping=True, validation_fraction=0.15,
        n_iter_no_change=30, tol=1e-6, learning_rate_init=0.002,
    )
    model.fit(states / SCALE, teacher / OUTPUT_LIMIT_N)
    model_tuple = (model.coefs_[0], model.intercepts_[0],
                   model.coefs_[1].ravel(), float(model.intercepts_[1][0]))

    test_rng = np.random.default_rng(seed + 1)
    test_sets = {}
    for multiplier in (1.0, 2.0):
        test_states = test_rng.uniform(-multiplier, multiplier, (20000, 4)) * SCALE
        expected = np.clip(-test_states @ lqr["K"], -lqr["limit"], lqr["limit"])
        test_sets[f"{multiplier:g}x_training_range"] = {
            "states": test_states,
            "metrics": regression_metrics(expected, model_predict(test_states, model_tuple)),
        }

    header = header_text(model_tuple, lqr["status"])
    report = {
        "model_scope": "Webots 3D imitation; independent of the 2D model and firmware",
        "teacher_validation_status": lqr["status"],
        "model_validation_status": (
            "trained; Webots neural closed-loop validation pending" if lqr["status"] == "validated" else
            "synthetic-test-only; no Webots validation" if lqr["status"] == "synthetic-test-only" else
            f"unvalidated; source status: {lqr['status']}"
        ),
        "state_order": STATE_ORDER,
        "state_units": ["m", "m/s", "rad", "rad/s"],
        "theta_sign": THETA_SIGN,
        "output_unit": "N, clipped to +/-10 N",
        "architecture": MODEL_ARCHITECTURE,
        "learned_parameter_count": 97,
        "normalization_scale": SCALE.tolist(),
        "training": {
            "method": "scikit-learn MLPRegressor; Adam; early stopping",
            "samples": samples,
            "seed": seed,
            "iterations": int(model.n_iter_),
            "max_iterations": 500,
            "training_loss": float(model.loss_),
            "teacher": "clip(-K @ state, -10 N, +10 N)",
            "teacher_K": lqr["K"].tolist(),
            "teacher_dt_s": lqr["dt"],
        },
        "independent_test": {
            key: {"sample_count": len(value["states"]), **value["metrics"]}
            for key, value in test_sets.items()
        },
        "closed_loop": closed_loop_eval(lqr, model_tuple, seed),
    }
    report["c_float32_check"] = c_float32_check(
        model_tuple, header, seed=seed + 2, count=1000)
    return model_tuple, header, report


def synthetic_spec():
    ad = np.diag([0.98, 0.94, 0.97, 0.90])
    bd = np.array([0.01, 0.04, -0.02, -0.03])
    gain = np.array([0.5, 0.4, -1.5, -0.3])
    return {
        "validation_status": "synthetic-test-only",
        "state_order": STATE_ORDER,
        "law": "u_N = clip(-K @ state, -u_limit_N, +u_limit_N)",
        "theta_sign": THETA_SIGN,
        "input_unit": INPUT_UNIT,
        "dt_s": 0.01,
        "u_limit_N": 10.0,
        "K": gain.tolist(),
        "A_d": ad.tolist(),
        "B_d": bd.tolist(),
        "identified_affine_bias_per_step": [0.0, 0.0, 0.0, 0.0],
    }


def self_test(seed=53):
    with tempfile.TemporaryDirectory(prefix="tinyml3d-selftest-") as temporary:
        temp = Path(temporary)
        synthetic_json = temp / "synthetic_lqr_test_only.json"
        synthetic_json.write_text(json.dumps(synthetic_spec(), indent=2), encoding="utf-8")
        lqr = load_lqr(synthetic_json, allow_synthetic=True)
        model, header, report = train_and_report(lqr, samples=5000, seed=seed)
        if report["model_validation_status"] != "synthetic-test-only; no Webots validation":
            raise AssertionError("La prueba sintética no debe etiquetarse como validada")
        if report["learned_parameter_count"] != 97:
            raise AssertionError("La red no es 4-16-1")
        if report["c_float32_check"].get("available"):
            assert report["c_float32_check"]["max_abs_N"] < 0.001
        if not report["closed_loop"].get("available"):
            raise AssertionError("La prueba sintética debía habilitar el modelo lineal cerrado")
        for controller, values in report["closed_loop"]["controllers"].items():
            if values["stable_scenarios"] != values["total_scenarios"]:
                raise AssertionError(f"El controlador {controller} no pasó la planta sintética")
        print("Self-test (PLANTA SINTÉTICA; no valida Webots): OK")
        print(f"Red: 97 parámetros; iteraciones: {report['training']['iterations']}")
        for name, metrics in report["independent_test"].items():
            print(f"Test independiente {name}: MAE={metrics['mae_N']:.6g} N, "
                  f"RMSE={metrics['rmse_N']:.6g} N, max={metrics['max_abs_N']:.6g} N")
        print("C float32:", report["c_float32_check"])
        print("Ciclo cerrado sintético:", report["closed_loop"]["controllers"])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lqr", type=Path,
                        help="JSON LQR con estado validado; candidatos requieren --allow-candidate")
    parser.add_argument("--allow-candidate", action="store_true",
                        help="permite analizar un JSON candidate; artefactos quedan marcados no validados")
    parser.add_argument("--samples", type=int, default=10000,
                        help="estados de entrenamiento del maestro LQR")
    parser.add_argument("--seed", type=int, default=20261201)
    parser.add_argument("--force", action="store_true",
                        help="reemplaza únicamente los tres artefactos TinyML 3D de esta carpeta")
    parser.add_argument("--self-test", action="store_true",
                        help="prueba con una planta matemática sintética; no genera artefactos Webots")
    args = parser.parse_args()
    if args.self_test:
        self_test(args.seed)
        return
    if args.lqr is None:
        parser.error("indique --lqr PATH; --self-test prueba el pipeline con datos sintéticos")
    if args.samples < 100:
        parser.error("--samples debe ser al menos 100")

    try:
        lqr_path = args.lqr.resolve(strict=True)
        lqr = load_lqr(lqr_path, allow_candidate=args.allow_candidate)
        model, header, report = train_and_report(lqr, args.samples, args.seed)
    except (OSError, ValueError, subprocess.CalledProcessError, AssertionError) as exc:
        parser.error(str(exc))

    prefix = "modelo_tinyml_3d"
    outputs = {
        HERE / f"{prefix}.npz": None,
        HERE / f"{prefix}.h": header.encode("utf-8"),
        HERE / "evaluacion_tinyml_3d.json": json.dumps(report, indent=2).encode("utf-8"),
    }
    buffer = __import__("io").BytesIO()
    np.savez(buffer, w1=model[0], b1=model[1], w2=model[2], b2=np.asarray(model[3]),
             scale=SCALE, output_limit_N=np.asarray(OUTPUT_LIMIT_N))
    outputs[HERE / f"{prefix}.npz"] = buffer.getvalue()
    created = []
    try:
        for path, data in outputs.items():
            write_exclusive(path, data, force=args.force)
            created.append(path)
    except OSError as exc:
        if not args.force:
            for path in created:
                try:
                    path.unlink()
                except OSError:
                    pass
        parser.error(f"No se pudieron exportar todos los artefactos: {exc}")

    print(f"Modelo guardado: {HERE / f'{prefix}.npz'}")
    print(f"Header C: {HERE / f'{prefix}.h'}")
    print(f"Informe: {HERE / 'evaluacion_tinyml_3d.json'}")
    print(f"Estado heredado del maestro: {lqr['status']}; estado del modelo: {report['model_validation_status']}")
    print(f"MAE independiente (rango 1x): {report['independent_test']['1x_training_range']['mae_N']:.6g} N")
    print(f"RMSE independiente (rango 1x): {report['independent_test']['1x_training_range']['rmse_N']:.6g} N")
    print("C float32:", report["c_float32_check"])
    print("Ciclo cerrado del modelo lineal identificado:", report["closed_loop"])


if __name__ == "__main__":
    main()
