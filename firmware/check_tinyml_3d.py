import json
from pathlib import Path

Import("env")

if env.subst("$PIOENV") == "nodemcuv2_3d_experimental":
    project = Path(env.subst("$PROJECT_DIR"))
    header = project.parent / "webots" / "modelo_tinyml_3d.h"
    report = project.parent / "webots" / "evaluacion_tinyml_3d.json"
    if not header.is_file() or not report.is_file():
        raise RuntimeError(
            "El build TinyML 3D experimental necesita el header y el informe "
            "exportados juntos por el entrenador Webots."
        )

    try:
        validation = json.loads(report.read_text(encoding="utf-8"))
        model_status = validation.get("model_validation_status", "unknown")
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"No se pudo leer el informe TinyML 3D: {exc}") from exc

    print(f"TinyML 3D habilitada explícitamente como EXPERIMENTAL; informe={model_status}")
else:
    print("TinyML 3D deshabilitada; se compila el modelo 2D predeterminado")
