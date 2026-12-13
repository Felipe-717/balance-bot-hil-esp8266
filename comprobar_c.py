"""Compara la inferencia C compilada en el PC con la implementación Python."""
import ctypes
import _ctypes
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np
from robot import MODEL, SCALE, neural_force

here = Path(__file__).resolve().parent
with tempfile.TemporaryDirectory() as tmp:
    library = Path(tmp) / "tinyml.dll"
    subprocess.run(["gcc", "-shared", "-O2", "-o", str(library), str(here / "tinyml.c")], check=True)
    tinyml = ctypes.CDLL(str(library))
    tinyml.tinyml_predict.argtypes = [ctypes.POINTER(ctypes.c_float)]
    tinyml.tinyml_predict.restype = ctypes.c_float
    errors = []
    with np.load(MODEL) as model:
        for state in np.random.default_rng(7).uniform(-1, 1, (1000, 4)) * SCALE:
            values = (ctypes.c_float * 4)(*state)
            errors.append(abs(tinyml.tinyml_predict(values) - neural_force(state, model)))
    if os.name == "nt":
        _ctypes.FreeLibrary(tinyml._handle)
    print(f"Error máximo C frente a Python: {max(errors):.8f} N")
    assert max(errors) < 0.0001
