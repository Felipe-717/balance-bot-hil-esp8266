"""Prueba anti-trampa: estados fuera del rango de entrenamiento, donde la red y el LQR difieren.
Si la placa coincide con la red (y no con el LQR), la fuerza la calcula la red en la ESP."""
import json, sys
import numpy as np
sys.path.insert(0, ".")
from robot import HILLink

d = np.load("webots/modelo_tinyml_3d.npz")
K = np.array(json.load(open("webots/lqr_webots.json", encoding="utf-8"))["K"])

def red(s):
    h = np.maximum(0.0, (s / d["scale"]) @ d["w1"] + d["b1"])
    return np.clip((h @ d["w2"] + d["b2"]) * 10.0, -10, 10)

def lqr(s):
    return np.clip(-s @ K, -10, 10)

rng = np.random.default_rng(7)
s = rng.uniform(-2, 2, (3000, 4)) * d["scale"]
gap = np.abs(red(s) - lqr(s))
s = s[np.argsort(gap)[-40:]]  # los 40 estados donde red y LQR mas difieren

link = HILLink("COM5", timeout=0.5)
link.select_model("3D")
placa3d = np.array([link.command(x)[0] for x in s])
link.select_model("2D")
placa2d = np.array([link.command(x)[0] for x in s[:10]])
link.select_model("3D")

print(f"|placa - red 3D|  max = {np.abs(placa3d - red(s)).max():.2e} N")
print(f"|placa - LQR|     min = {np.abs(placa3d - lqr(s)).min():.3f} N, max = {np.abs(placa3d - lqr(s)).max():.3f} N")
print(f"|placa 2D - placa 3D| medio = {np.abs(placa2d - placa3d[:10]).mean():.3f} N")
print("ejemplos (estado -> placa | red | LQR):")
for x, p, r, q in list(zip(s, placa3d, red(s), lqr(s)))[-5:]:
    print(f"  {np.round(x, 3)} -> {p:+.4f} | {r:+.4f} | {q:+.4f}")
