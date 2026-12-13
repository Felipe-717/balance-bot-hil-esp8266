"""Péndulo invertido 2D y controladores LQR/TinyML de demostración."""
import argparse
import time
from pathlib import Path
import tkinter as tk

import numpy as np
from scipy.linalg import expm, solve_discrete_are
from hil_worker import HILWorker

DT = 0.01
MAX_FORCE = 10.0
MODEL = Path(__file__).with_name("modelo_tinyml.npz")
SCALE = np.array([1.0, 2.0, 0.2, 2.0])
FALL_ANGLE = np.deg2rad(35)
PIVOT_HEIGHT = 0.263
POLE_LENGTH = 1.0
TIP_RADIUS = 0.073
GROUND_ANGLE = np.arccos(-(PIVOT_HEIGHT - TIP_RADIUS) / POLE_LENGTH)


class HILCommunicationError(RuntimeError):
    """El intercambio serial con el microcontrolador no fue válido."""


class HILLink:
    """Protocolo serial de un estado enviado y un comando recibido por paso."""

    def __init__(self, port, baud=115200, timeout=0.1, serial_port=None):
        if timeout <= 0:
            raise ValueError("El timeout debe ser positivo")
        if serial_port is None:
            try:
                import serial
            except ImportError as exc:
                raise HILCommunicationError("Falta pyserial; instálelo desde environment.yml") from exc
            try:
                serial_port = serial.Serial(port, baudrate=baud, timeout=timeout, write_timeout=timeout)
            except serial.SerialException as exc:
                raise HILCommunicationError(f"No se pudo abrir {port}: {exc}") from exc
        self.serial = serial_port
        self.timeout = timeout
        self.sequence = 0

    def command(self, state):
        """Envía S, recibe A y devuelve (fuerza_N, secuencia, latencia_ms)."""
        values = np.asarray(state, dtype=float)
        if values.shape != (4,) or not np.all(np.isfinite(values)):
            raise ValueError("El estado debe tener cuatro valores finitos")
        self.sequence += 1
        seq = self.sequence
        line = "S," + str(seq) + "," + ",".join(f"{v:.9g}" for v in values) + "\n"
        started = time.perf_counter()
        deadline = started + self.timeout
        try:
            self.serial.write(line.encode("ascii"))
            self.serial.flush()
            while True:
                if hasattr(self.serial, "timeout"):
                    self.serial.timeout = max(0.0, deadline - time.perf_counter())
                response = self.serial.readline()
                if not response or response.lstrip().startswith(b"A,"):
                    break
        except Exception as exc:
            raise HILCommunicationError(f"Fallo de comunicación: {exc}") from exc
        latency_ms = (time.perf_counter() - started) * 1000
        if not response:
            raise HILCommunicationError(f"Timeout esperando respuesta al paso {seq}")
        try:
            fields = response.decode("ascii").strip().split(",")
            if len(fields) != 4 or fields[0] != "A":
                raise ValueError("formato esperado A,seq,fuerza,status")
            response_seq, force, status = int(fields[1]), float(fields[2]), int(fields[3])
            if response_seq != seq:
                raise ValueError(f"secuencia esperada {seq}, recibida {response_seq}")
            if not np.isfinite(force) or abs(force) > MAX_FORCE:
                raise ValueError("fuerza no finita o fuera del límite ±10 N")
            if status != 0:
                raise ValueError(f"el firmware reportó status {status}")
        except (UnicodeDecodeError, ValueError) as exc:
            raise HILCommunicationError(f"Respuesta HIL inválida: {exc}") from exc
        return force, seq, latency_ms

    def select_model(self, model):
        """Selecciona explícitamente un modelo en firmware compatible."""
        if model not in ("2D", "3D"):
            raise ValueError("El modelo debe ser 2D o 3D")
        self.sequence += 1
        seq = self.sequence
        deadline = time.perf_counter() + self.timeout
        try:
            self.serial.write(f"M,{seq},{model}\n".encode("ascii"))
            self.serial.flush()
            while True:
                if hasattr(self.serial, "timeout"):
                    self.serial.timeout = max(0.0, deadline - time.perf_counter())
                response = self.serial.readline()
                if not response or response.lstrip().startswith((b"R,", b"A,")):
                    break
        except Exception as exc:
            raise HILCommunicationError(f"Fallo al seleccionar modelo: {exc}") from exc
        if not response:
            raise HILCommunicationError(f"Timeout seleccionando el modelo {model}")
        try:
            fields = response.decode("ascii").strip().split(",")
            # El firmware original respondía A,0,0,1 a todo comando M;
            # solo contiene el modelo 2D y no puede haber seleccionado otro.
            if model == "2D" and fields == ["A", "0", "0.000000", "1"]:
                return "legacy"
            if len(fields) != 5 or fields[0] != "R" or int(fields[1]) != seq:
                raise ValueError("respuesta o secuencia inválida")
            if fields[2] != model or int(fields[3]) != 0:
                raise ValueError(f"modelo no seleccionado: {fields[2:]}")
            if fields[4] not in ("baseline", "experimental"):
                raise ValueError("estado de modelo desconocido")
        except (UnicodeDecodeError, ValueError) as exc:
            raise HILCommunicationError(f"Selección de modelo inválida: {exc}") from exc
        return fields[4]

    def close(self):
        self.serial.close()


def dynamics(state, force):
    x, velocity, angle, angular_velocity = state
    del x, velocity
    sin, cos = np.sin(angle), np.cos(angle)
    temp = (force + 0.05 * angular_velocity**2 * sin) / 1.1
    angular_acc = (9.81 * sin - cos * temp) / (0.5 * (4.0 / 3.0 - 0.1 * cos**2 / 1.1))
    acceleration = temp - 0.05 * angular_acc * cos / 1.1
    return np.array([state[1], acceleration, angular_velocity, angular_acc])


def step(state, force):
    # RK4 y fuerza constante durante cada periodo de control.
    k1 = dynamics(state, force)
    k2 = dynamics(state + DT * k1 / 2, force)
    k3 = dynamics(state + DT * k2 / 2, force)
    k4 = dynamics(state + DT * k3, force)
    return state + DT * (k1 + 2 * k2 + 2 * k3 + k4) / 6


def push_base(state, velocity_change):
    """Impulso horizontal en la base y su reacción sobre el péndulo."""
    response = dynamics(state, 1.0) - dynamics(state, 0.0)
    result = state.copy()
    result[1] += velocity_change
    result[3] += velocity_change * response[3] / response[1]
    return result


def fall_step(state):
    """Continúa sin motor hasta el contacto ideal de la punta con el suelo."""
    next_state = step(state, 0.0)
    if abs(next_state[0]) > 3.8:
        next_state[0] = np.clip(next_state[0], -3.8, 3.8)
        next_state[1] = 0.0
    grounded = abs(next_state[2]) >= GROUND_ANGLE
    if grounded:
        next_state[2] = np.copysign(GROUND_ANGLE, next_state[2])
        next_state[1] = next_state[3] = 0.0
    return next_state, grounded


def lqr_gain():
    eps = 1e-6
    zero = np.zeros(4)
    a = np.column_stack([(dynamics(zero + np.eye(4)[i] * eps, 0) - dynamics(zero - np.eye(4)[i] * eps, 0)) / (2 * eps) for i in range(4)])
    b = ((dynamics(zero, eps) - dynamics(zero, -eps)) / (2 * eps)).reshape(4, 1)
    block = np.zeros((5, 5))
    block[:4, :4], block[:4, 4:] = a, b
    discrete = expm(block * DT)
    ad, bd = discrete[:4, :4], discrete[:4, 4:]
    q, r = np.diag([1.0, 1.0, 40.0, 2.0]), np.array([[0.1]])
    p = solve_discrete_are(ad, bd, q, r)
    return np.linalg.solve(r + bd.T @ p @ bd, bd.T @ p @ ad).ravel()


def train():
    from sklearn.neural_network import MLPRegressor

    rng = np.random.default_rng(2026)
    states = rng.uniform(-1, 1, (10000, 4)) * SCALE
    targets = np.clip(-states @ lqr_gain(), -MAX_FORCE, MAX_FORCE) / MAX_FORCE
    net = MLPRegressor(hidden_layer_sizes=(16,), activation="relu", solver="adam", random_state=42,
                       max_iter=500, early_stopping=True, validation_fraction=0.15, n_iter_no_change=30,
                       tol=1e-6, learning_rate_init=0.002)
    net.fit(states / SCALE, targets)
    w1, w2 = net.coefs_
    b1, b2 = net.intercepts_
    np.savez(MODEL, w1=w1, b1=b1, w2=w2.ravel(), b2=b2[0])
    def array(values):
        return ", ".join(f"{float(v):.9e}f" for v in np.ravel(values))
    header = ("// Generado por python robot.py --train. Entradas: x, velocidad, ángulo, velocidad angular.\n"
              "#pragma once\n"
              f"static const float SCALE[4] = {{{array(SCALE)}}};\n"
              f"static const float W1[4][16] = {{\n" + ",\n".join("    {" + array(row) + "}" for row in w1) + "\n};\n"
              f"static const float B1[16] = {{{array(b1)}}};\n"
              f"static const float W2[16] = {{{array(w2)}}};\n"
              f"static const float B2 = {float(b2[0]):.9e}f;\n")
    Path(__file__).with_name("modelo_tinyml.h").write_text(header, encoding="utf-8")
    test = rng.uniform(-1, 1, (2000, 4)) * SCALE
    expected = np.clip(-test @ lqr_gain(), -MAX_FORCE, MAX_FORCE)
    actual = np.clip(net.predict(test / SCALE) * MAX_FORCE, -MAX_FORCE, MAX_FORCE)
    print(f"Modelo guardado. Error medio absoluto frente a LQR: {np.mean(np.abs(expected - actual)):.3f} N")


def neural_force(state, model):
    hidden = np.maximum(0, (state / SCALE) @ model["w1"] + model["b1"])
    return float(np.clip((hidden @ model["w2"] + model["b2"]) * MAX_FORCE, -MAX_FORCE, MAX_FORCE))


def self_test():
    gain = lqr_gain()
    assert np.all(np.isfinite(gain))
    if not MODEL.exists():
        raise SystemExit("Primero ejecute: python robot.py --train")
    with np.load(MODEL) as model:
        for name in ("LQR", "red"):
            for degrees in (-6, 6):
                state = np.array([0.0, 0.0, np.deg2rad(degrees), 0.0])
                for _ in range(1000):
                    force = np.clip(-gain @ state, -MAX_FORCE, MAX_FORCE) if name == "LQR" else neural_force(state, model)
                    state = step(state, force)
                    assert np.all(np.isfinite(state)) and abs(state[2]) < 0.5, f"{name}: caída"
                assert abs(state[2]) < 0.04 and abs(state[0]) < 0.15, f"{name}: no convergió: {state}"
            print(f"{name}: estable durante 10 s con inclinaciones iniciales de ±6°")


def launch(hil=None):
    if not MODEL.exists():
        raise SystemExit("Modelo no encontrado. Ejecute primero: python robot.py --train")
    model, gain = np.load(MODEL), lqr_gain()
    worker = HILWorker(hil) if hil is not None else None
    root = tk.Tk()
    root.title("Robot de equilibrio 2D · LQR y TinyML")
    screen_width, screen_height = root.winfo_screenwidth(), root.winfo_screenheight()
    window_width = min(1180, max(920, screen_width - 40))
    window_height = min(820, max(620, screen_height - 70))
    canvas_width, canvas_height = window_width - 36, window_height - 340
    root.geometry(f"{window_width}x{window_height}+{max(0, (screen_width-window_width)//2)}+{max(0, (screen_height-window_height)//2)}")
    root.resizable(False, False)
    root.configure(bg="#edf2f5")

    header = tk.Frame(root, bg="#edf2f5", height=66, padx=20, pady=8)
    header.pack(fill="x")
    header.pack_propagate(False)
    tk.Label(header, text="Robot de equilibrio 2D", font=("Segoe UI", 18, "bold"),
             bg="#edf2f5", fg="#193845").pack(anchor="w")
    tk.Label(header, text="Simulación física · control LQR / red TinyML / ESP8266",
             font=("Segoe UI", 10), bg="#edf2f5", fg="#536873").pack(anchor="w")

    panel = tk.Frame(root, bg="#ffffff", height=135, padx=14, pady=8)
    panel.pack(fill="x", padx=18, pady=(0, 10))
    panel.pack_propagate(False)
    modes = tk.Frame(panel, bg="#ffffff")
    modes.pack(fill="x")
    mode = tk.StringVar(value="LQR")
    link_error = ""
    last_force, last_latency = 0.0, 0.0
    controller_status = tk.StringVar(value="HIL desconectado" if hil is None else "ESP8266 listo")
    tk.Label(modes, text="CONTROL", font=("Segoe UI", 9, "bold"), bg="#ffffff", fg="#536873").pack(side="left", padx=(2, 10))
    for text, value in (("LQR", "LQR"), ("Red neuronal", "red"), ("ESP8266", "ESP8266"), ("Sin control", "sin control")):
        tk.Radiobutton(modes, text=text, variable=mode, value=value,
                       state=tk.NORMAL if value != "ESP8266" or hil is not None else tk.DISABLED,
                       font=("Segoe UI", 10), bg="#ffffff", activebackground="#ffffff",
                       selectcolor="#e8f0f2", padx=7, pady=2).pack(side="left")

    state = np.array([0., 0., np.deg2rad(6), 0.])
    running, fallen, grounded, elapsed = True, False, False, 0.0
    generation = 0
    target = tk.DoubleVar(value=0.0)
    target_text = tk.StringVar(value="+0.0 m")

    def invalidate(*_):
        nonlocal generation
        generation += 1

    mode.trace_add("write", invalidate)

    target_row = tk.Frame(panel, bg="#ffffff")
    target_row.pack(fill="x", pady=(1, 3))
    tk.Label(target_row, text="OBJETIVO DE LA BASE", font=("Segoe UI", 9, "bold"),
             bg="#ffffff", fg="#536873").pack(side="left", padx=(2, 12))
    tk.Label(target_row, textvariable=target_text, width=7, anchor="e", font=("Consolas", 10, "bold"),
             bg="#ffffff", fg="#285c65").pack(side="right", padx=(8, 2))

    def target_changed(*_):
        invalidate()
        target_text.set(f"{target.get():+.1f} m")

    target.trace_add("write", target_changed)

    target_scale = tk.Scale(target_row, from_=-1.0, to=1.0, resolution=0.1,
                            orient="horizontal", variable=target,
                            showvalue=False, length=min(690, window_width-430), sliderlength=22, width=12,
                            bg="#ffffff", fg="#193845", troughcolor="#dce6e9",
                            highlightthickness=0, activebackground="#285c65")
    target_scale.pack(side="left", fill="x", expand=True)

    actions = tk.Frame(panel, bg="#ffffff")
    actions.pack(fill="x", pady=(3, 0))
    buttons = {"normal": ("#e4edf0", "#193845"), "accent": ("#285c65", "#ffffff")}

    def button(parent, text, command, kind="normal"):
        bg, fg = buttons[kind]
        return tk.Button(parent, text=text, command=command, font=("Segoe UI", 9, "bold"),
                         bg=bg, fg=fg, activebackground=bg, activeforeground=fg,
                         relief="flat", padx=13, pady=6, cursor="hand2")

    info_width = max(80, (window_width - 54) // 8)
    status_row = tk.Frame(root, bg="#edf2f5", padx=22, height=48)
    status_row.pack(fill="x", pady=(0, 5))
    status_row.pack_propagate(False)
    info = tk.StringVar(value="Preparando simulación…")
    tk.Label(status_row, textvariable=info, width=info_width, anchor="w",
             font=("Consolas", 10), bg="#edf2f5", fg="#193845").pack(side="left", fill="y")
    tk.Label(root, textvariable=controller_status, width=info_width, anchor="w", wraplength=window_width-60,
             font=("Segoe UI", 9), bg="#edf2f5", fg="#536873").pack(fill="x", padx=22)
    tk.Label(root, text="El deslizador cambia el objetivo de posición. Los pulsos empujan la base por un instante.",
             font=("Segoe UI", 9), bg="#edf2f5", fg="#536873", anchor="w").pack(fill="x", padx=22, pady=(3, 2))

    canvas_frame = tk.Frame(root, bg="#edf2f5", height=canvas_height)
    canvas_frame.pack(fill="x", padx=18, pady=(0, 8))
    canvas_frame.pack_propagate(False)
    canvas = tk.Canvas(canvas_frame, width=canvas_width, height=canvas_height, bg="#f8fafb", highlightthickness=1,
                       highlightbackground="#d9e2e5")
    canvas.pack(fill="both", expand=True)

    center = canvas_width / 2
    pixels_per_meter = min(96, (canvas_width - 100) / 10)
    ground_y, pole_pixels = canvas_height - 43, min(205, canvas_height * 0.47)
    pivot_y = ground_y - pole_pixels * PIVOT_HEIGHT / POLE_LENGTH
    tip_radius_pixels = pole_pixels * TIP_RADIUS / POLE_LENGTH
    canvas.create_text(24, 22, text="VISTA LATERAL · METROS", anchor="w",
                       font=("Segoe UI", 9, "bold"), fill="#627680")
    canvas.create_line(center - 5*pixels_per_meter, ground_y, center + 5*pixels_per_meter, ground_y, fill="#9eafb6", width=2)
    for tick in range(-5, 6):
        tick_x = center + tick * pixels_per_meter
        canvas.create_line(tick_x, ground_y - 5, tick_x, ground_y + 5, fill="#9eafb6")
        canvas.create_text(tick_x, ground_y + 15, text=f"{tick} m", font=("Segoe UI", 8), fill="#71828a")
    target_line = canvas.create_line(center, 90, center, ground_y, fill="#c08135", width=2, dash=(5, 5))
    target_tag = canvas.create_text(center, ground_y - 80, text="OBJETIVO", font=("Segoe UI", 8, "bold"), fill="#a3671e")
    rod = canvas.create_line(center, pivot_y, center, pivot_y - pole_pixels, width=15,
                             fill="#2b597a", capstyle=tk.ROUND)
    tip = canvas.create_oval(center-tip_radius_pixels, pivot_y-pole_pixels-tip_radius_pixels,
                             center+tip_radius_pixels, pivot_y-pole_pixels+tip_radius_pixels,
                             fill="#e9ac52", outline="")
    base = canvas.create_rectangle(center-42, pivot_y-16, center+42, ground_y-22,
                                   fill="#285c65", outline="")
    wheels = [canvas.create_oval(center+d-13, ground_y-26, center+d+13, ground_y,
                                 fill="#26343b", outline="") for d in (-28, 28)]

    def reset():
        nonlocal state, fallen, grounded, elapsed, link_error, running
        invalidate()
        state = np.array([0., 0., np.deg2rad(6), 0.])
        fallen, grounded, running, elapsed = False, False, True, 0.0
        link_error = ""
        controller_status.set("HIL desconectado" if hil is None else "ESP8266 listo")

    def push(direction):
        nonlocal state
        if not fallen:
            invalidate()
            state = push_base(state, direction * 1.0)

    def pause():
        nonlocal running
        invalidate()
        running = not running

    button(actions, "Reiniciar", reset).pack(side="left", padx=(1, 6))
    button(actions, "Pulso izquierda", lambda: push(-1)).pack(side="left", padx=3)
    button(actions, "Pulso derecha", lambda: push(1)).pack(side="left", padx=3)
    button(actions, "Pausar / continuar", pause).pack(side="left", padx=3)
    button(actions, "Centrar objetivo", lambda: target.set(0.0), "accent").pack(side="right", padx=2)

    def update():
        nonlocal state, fallen, grounded, elapsed, link_error, last_force, last_latency, running
        result = worker.poll() if worker is not None else None
        if running and fallen and not grounded:
            last_force = 0.0
            state, grounded = fall_step(state)
            elapsed += DT
        elif running and not fallen:
            command_ok = True
            control_state = state.copy()
            control_state[0] -= target.get()
            if mode.get() == "LQR":
                last_force = float(np.clip(-gain @ control_state, -MAX_FORCE, MAX_FORCE))
            elif mode.get() == "red":
                last_force = neural_force(control_state, model)
            elif mode.get() == "sin control":
                last_force = 0.0
            else:
                command_ok = False
                if result is not None and result[0] == generation:
                    _, force, _, latency, error = result
                    if error is None:
                        last_force, last_latency = force, latency
                        command_ok = True
                    else:
                        link_error = error
                        last_force = 0.0
                        running = False
                        mode.set("LQR")
                        controller_status.set(f"HIL pausado: {link_error}")
                if worker is None:
                    link_error = "No hay ESP8266 conectado"
                    last_force = 0.0
                    running = False
                    mode.set("LQR")
                    controller_status.set(f"HIL pausado: {link_error}")
            if command_ok:
                state = step(state, last_force)
                elapsed += DT
                fallen = abs(state[2]) > FALL_ANGLE or abs(state[0]) > 3.8

        x = center + state[0] * pixels_per_meter
        tip_x = x + pole_pixels * np.sin(state[2])
        tip_y = pivot_y - pole_pixels * np.cos(state[2])
        canvas.coords(target_line, center + target.get() * pixels_per_meter, 90,
                      center + target.get() * pixels_per_meter, ground_y)
        canvas.coords(target_tag, center + target.get() * pixels_per_meter, ground_y - 80)
        canvas.coords(rod, x, pivot_y, tip_x, tip_y)
        canvas.coords(tip, tip_x-tip_radius_pixels, tip_y-tip_radius_pixels,
                      tip_x+tip_radius_pixels, tip_y+tip_radius_pixels)
        canvas.coords(base, x-42, pivot_y-16, x+42, ground_y-22)
        for wheel, offset in zip(wheels, (-28, 28)):
            canvas.coords(wheel, x+offset-13, ground_y-26, x+offset+13, ground_y)
        fallen_status = ("EN EL SUELO - reinicia" if grounded else "CAYENDO") if fallen else ("EN PAUSA" if not running else "EN MARCHA")
        active = mode.get()
        details = f" | ida/vuelta {last_latency:5.1f} ms" if active == "ESP8266" else ""
        info.set(f"{fallen_status:20s}  {active:12s}  t {elapsed:6.2f} s  ángulo {np.rad2deg(state[2]):7.2f}°\nBase {state[0]:+6.2f} m  objetivo {target.get():+5.1f} m  fuerza {last_force:+6.2f} N{details}")
        if active == "ESP8266" and running and worker is not None and not fallen:
            hil_state = state.copy()
            hil_state[0] -= target.get()
            worker.submit(generation, hil_state)
        root.after(10, update)

    def close():
        if worker is not None:
            worker.close(timeout=0.15)
        model.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    update()
    root.mainloop()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--train", action="store_true", help="entrenar y exportar el modelo")
    parser.add_argument("--test", action="store_true", help="comprobar estabilidad")
    parser.add_argument("--port", help="puerto serial del ESP8266, por ejemplo COM5")
    parser.add_argument("--baud", type=int, default=115200, help="velocidad serial")
    parser.add_argument("--timeout", type=float, default=0.1, help="timeout de cada intercambio HIL en segundos")
    args = parser.parse_args()
    if args.train:
        train()
    elif args.test:
        self_test()
    else:
        if args.timeout <= 0:
            parser.error("--timeout debe ser mayor que cero")
        try:
            link = HILLink(args.port, args.baud, args.timeout) if args.port else None
            if link is not None:
                try:
                    link.select_model("2D")
                except Exception:
                    link.close()
                    raise
            launch(link)
        except HILCommunicationError as exc:
            parser.error(str(exc))
