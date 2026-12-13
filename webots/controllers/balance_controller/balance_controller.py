"""LQR de prototipo e identificacion por registro de estados Webots.

Convencion del mundo NUE: x es el eje del axle, y vertical, z hacia delante.
theta positiva significa que la parte superior del cuerpo se inclina hacia +z.
"""
import argparse
import csv
from collections import deque
import importlib.util
import json
import math
from pathlib import Path
import sys

from controller import Keyboard, Supervisor


ROOT = Path(__file__).resolve().parents[2]
PROJECT_ROOT = ROOT.parent
# Auditor?a f?sica: aproximaciones de salida filtrada de MPU6050, no calibraci?n real.
PITCH_BIAS_RAD = math.radians(0.2)
PITCH_NOISE_RAD = math.radians(0.1)
GYRO_BIAS_RAD_S = math.radians(0.1)
GYRO_NOISE_RAD_S = math.radians(0.05)
ENCODER_STEP_RAD = 2 * math.pi / 1024
MOTOR_DEADZONE_NM = 0.02
MOTOR_SLEW_NM = 0.02
REALISM_CSV_EXTRA = ("pitch_medido", "pitch_real", "yaw_rate_medido", "torque_aplicado_izq", "torque_aplicado_der", "push_N", "gyro_y_real", "yaw_rate_real")
WHEEL_RADIUS_M = 0.10  # estimado
MAX_TORQUE_NM = 0.50  # estimado; fuerza virtual maxima = 2*tau/r = 10 N
# Ganancia inicial solo para arranque; reemplazar por lqr_webots.json calibrado.
FALLBACK_K = [-2.7516, -13.7858, -35.9260, -8.5393]
INTERACTIVE_MAX_SPEED_MPS = 0.12
INTERACTIVE_STEER_TORQUE_NM = 0.20
INTERACTIVE_TURN_RATE_RAD_S = 1.0
INTERACTIVE_MAX_TARGET_M = 2.0
DEMO_LARGO_DISTANCE_M = 7.0  # tramo largo del perfil "largo"
DEMO_LARGO_ARC_RAD = 1.5 * math.pi  # arco "avanzar mientras gira"
DEMO_TURN_LAG_S = 0.015  # el yaw alcanzado tras soltar el giro es turn_rate*(T-0,015)
DEMO_LARGO_CSV_EXTRA = ("x", "force_n", "left_torque_nm", "right_torque_nm")
DEMO_PERIOD_S = 10.0  # duracion de la secuencia --demo; --demo-loop la repite
RTOS_TASK_NAMES = ("uart_rx", "tinyml_infer", "safety_watch")
RTOS_TASK_LETTERS = "UNS"
RTOS_TIMELINE_COLUMNS = 40
RTOS_QUERY_TIMEOUT_S = 0.3
RTOS_STATE_NAMES = {"R": "ejecutando", "Y": "lista", "B": "bloqueada",
                    "S": "suspendida", "D": "eliminada", "?": "no disponible"}
RTOS_TITLE = "FreeRTOS · NodeMCU ESP8266 · red TinyML 3D en la placa"
RTOS_LABEL_FONT = "Lucida Console"
RTOS_LABEL_SIZE = 0.07
RTOS_LABEL_COLOR = 0xFFFF00
RTOS_LABEL_X, RTOS_LABEL_Y = 0.01, 0.01
RTOS_BG_TRANSPARENCY = 0.35  # bloques negros detras del texto
RTOS_LINE_PITCH = 0.6  # la altura del glifo es ~0,55 del tamaño
RTOS_BLOCK_WIDTH = 1.0  # ancho de "█" respecto a un carácter (fuente monoespaciada)
RTOS_MAX_LABELS = 12
RTOS_TRACE_HEADER = ("t_sim", "query_seq", "now_us", "task", "name", "start_us", "dur_us")
RTOS_CSV_HEADER = (("t", "uptime_ms", "free_heap_bytes")
                   + tuple(f"{n}_{c}" for n in RTOS_TASK_NAMES for c in ("count", "stack_free_words"))
                   + ("infer_last_us", "infer_max_us", "dropped_frames")
                   + tuple(f"{n}_cpu_pct" for n in RTOS_TASK_NAMES))


def parse_args(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument("--realismo", action="store_true", help="activa sensores y motores no ideales")
    parser.add_argument("--semilla", type=int, default=20261202, help="semilla del ruido")
    parser.add_argument("--empujes", action="store_true", help="perturbaciones horizontales; requiere --realismo")
    parser.add_argument("--mode", choices=("lqr", "identify", "esp8266", "probe", "drive_probe", "nn3d", "nn3d_probe"), default="lqr")
    parser.add_argument("--interactive", action="store_true",
                        help="teclado: flechas/WASD para avanzar y girar; espacio para frenar")
    parser.add_argument("--demo", action="store_true", help="secuencia reproducible de mando para pruebas")
    parser.add_argument("--demo-loop", action="store_true",
                        help="repite la secuencia --demo cada 10 s hasta --duration")
    parser.add_argument("--rtos-overlay", type=float, default=0.0, metavar="SEGUNDOS",
                        help="cada N s simulados muestra en la vista 3D el estado de las tareas FreeRTOS "
                             "de la placa (solo --mode esp8266); 0 lo desactiva")
    parser.add_argument("--demo-profile", choices=("corto", "largo"), default="corto",
                        help="secuencia de --demo: corto (10 s, original) o largo (avance, giros de 180 y 360 grados, arco)")
    parser.add_argument("--drive-speed", type=float, default=INTERACTIVE_MAX_SPEED_MPS, metavar="M/S",
                        help="velocidad de referencia de avance y retroceso (demo e interactivo)")
    parser.add_argument("--turn-rate", type=float, default=INTERACTIVE_TURN_RATE_RAD_S, metavar="RAD/S",
                        help="velocidad de giro de referencia (demo e interactivo)")
    parser.add_argument("--steer-torque", type=float, default=INTERACTIVE_STEER_TORQUE_NM, metavar="NM",
                        help="torque diferencial máximo por rueda para girar")
    parser.add_argument("--max-target", type=float, default=INTERACTIVE_MAX_TARGET_M, metavar="M",
                        help="recorrido máximo acumulado de la referencia de posición (demo e interactivo)")
    parser.add_argument("--demo-turn-seconds", type=float, default=0.3, metavar="S",
                        help="duración de cada giro de --demo; el período de --demo-loop se ajusta (0,3 = original)")
    parser.add_argument("--rtos-csv", type=Path,
                        help="CSV con cada diagnóstico FreeRTOS (requiere --rtos-overlay)")
    parser.add_argument("--rtos-trace-csv", type=Path,
                        help="CSV con cada evento de cada traza G de la placa (requiere --rtos-overlay)")
    parser.add_argument("--snapshots", type=Path, metavar="DIR",
                        help="guarda capturas PNG de la vista 3D (con las etiquetas) en este directorio")
    parser.add_argument("--snapshot-every", type=float, default=1.0, metavar="SEGUNDOS",
                        help="intervalo simulado entre capturas de --snapshots")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="segundos; 0 mantiene la simulacion abierta")
    parser.add_argument("--target", type=float, default=0.0,
                        help="posicion longitudinal deseada en metros (+z)")
    parser.add_argument("--excitation", type=float, default=0.8,
                        help="amplitud de excitación periódica para identify, en newtons")
    parser.add_argument("--probe-torque", type=float, default=0.20,
                        help="torque de prueba directo por rueda, en Nm")
    parser.add_argument("--csv", type=Path, default=ROOT / "identify.csv")
    parser.add_argument("--port", help="puerto serial ESP8266, por ejemplo COM5")
    parser.add_argument("--model", choices=("2D", "3D"), default="2D",
                        help="modelo a seleccionar en la placa; 3D requiere firmware compatible")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.05,
                        help="timeout de intercambio serial en segundos")
    args = parser.parse_args(argv)
    if args.empujes and not args.realismo:
        parser.error("--empujes requiere --realismo")
    if args.semilla < 0:
        parser.error("--semilla debe ser no negativa")
    if args.demo and (args.interactive or args.mode not in ("lqr", "esp8266", "nn3d")):
        parser.error("--demo requiere lqr, nn3d o esp8266 sin --interactive")
    if args.demo and args.csv == ROOT / "identify.csv":
        parser.error("--demo requiere una ruta --csv explícita")
    if args.demo_profile == "largo" and not args.demo:
        parser.error("--demo-profile largo requiere --demo")
    for name, value, upper in (("--drive-speed", args.drive_speed, 0.8), ("--turn-rate", args.turn_rate, 4.0),
                               ("--steer-torque", args.steer_torque, MAX_TORQUE_NM), ("--max-target", args.max_target, 20.0)):
        if not math.isfinite(value) or not 0 < value <= upper:
            parser.error(f"{name} debe estar entre 0 y {upper:g}")
    if args.demo_loop and not args.demo:
        parser.error("--demo-loop requiere --demo")
    if not math.isfinite(args.rtos_overlay) or args.rtos_overlay < 0:
        parser.error("--rtos-overlay debe ser un número finito mayor o igual que cero")
    if args.rtos_overlay > 0 and args.mode != "esp8266":
        parser.error("--rtos-overlay solo se admite con --mode esp8266")
    if (args.rtos_csv or args.rtos_trace_csv) and args.rtos_overlay <= 0:
        parser.error("--rtos-csv y --rtos-trace-csv requieren --rtos-overlay mayor que cero")
    if not math.isfinite(args.demo_turn_seconds) or not 0 < args.demo_turn_seconds <= 3.0:
        parser.error("--demo-turn-seconds debe estar entre 0 y 3 s")
    if not math.isfinite(args.snapshot_every) or args.snapshot_every <= 0:
        parser.error("--snapshot-every debe ser un número finito positivo")
    if args.interactive and args.mode not in ("lqr", "esp8266", "nn3d"):
        parser.error("--interactive solo se admite con --mode lqr, nn3d o esp8266")
    if args.mode == "esp8266" and not args.port:
        parser.error("--mode esp8266 requiere --port COMx")
    if args.timeout <= 0 or args.baud <= 0:
        parser.error("--timeout y --baud deben ser positivos")
    if not math.isfinite(args.probe_torque) or not 0 < args.probe_torque <= MAX_TORQUE_NM:
        parser.error("--probe-torque debe estar entre 0 y 0.50 Nm")
    return args


def drive_references_from_keys(keys, up=315, down=317, left=314, right=316, max_speed=INTERACTIVE_MAX_SPEED_MPS):
    """Velocity/steer references from currently held Webots keys; ASCII WASD also works."""
    keys = set(keys)
    if ord(" ") in keys:
        return 0.0, 0
    forward = up in keys or ord("W") in keys or ord("w") in keys
    reverse = down in keys or ord("S") in keys or ord("s") in keys
    turn_left = left in keys or ord("A") in keys or ord("a") in keys
    turn_right = right in keys or ord("D") in keys or ord("d") in keys
    speed = max_speed * (int(forward) - int(reverse))
    steer = int(turn_right) - int(turn_left)
    return speed, steer


def demo_largo_phases(speed, turn_rate, distance=DEMO_LARGO_DISTANCE_M):
    """Tabla del perfil largo: [(nombre, inicio_s, duración_s, v_ref, steer)]."""
    leg = distance / speed
    half_turn = math.pi / turn_rate + DEMO_TURN_LAG_S
    steps = (("quieto", 1.0, 0.0, 0), ("avanzar", leg, speed, 0), ("quieto", 1.0, 0.0, 0),
             ("giro derecha 180", half_turn, 0.0, 1), ("quieto", 1.0, 0.0, 0),
             ("avanzar de regreso", leg, speed, 0), ("quieto", 1.0, 0.0, 0),
             ("giro izquierda 180", half_turn, 0.0, -1), ("quieto", 1.0, 0.0, 0),
             ("retroceder", leg, -speed, 0), ("quieto", 1.0, 0.0, 0),
             ("giro derecha 360", 2.0 * math.pi / turn_rate + DEMO_TURN_LAG_S, 0.0, 1),
             ("quieto", 1.0, 0.0, 0),
             ("arco derecha", DEMO_LARGO_ARC_RAD / turn_rate, speed, 1), ("quieto", 1.5, 0.0, 0))
    phases, start = [], 0.0
    for name, duration, velocity, steer in steps:
        phases.append((name, round(start, 9), round(duration, 9), velocity, steer))
        start += duration
    return phases


def demo_period(turn_s=0.3, profile="corto", speed=INTERACTIVE_MAX_SPEED_MPS, turn_rate=INTERACTIVE_TURN_RATE_RAD_S):
    """Duración de la secuencia: 10 s con giros de 0,3 s (cada giro más largo la alarga) o la del perfil largo."""
    if profile == "largo":
        name, start, duration, _, _ = demo_largo_phases(speed, turn_rate)[-1]
        return round(start + duration, 9)
    return round(DEMO_PERIOD_S + 2.0 * (turn_s - 0.3), 9)


def demo_references(t, loop=False, turn_s=0.3, profile="corto", speed=INTERACTIVE_MAX_SPEED_MPS,
                    turn_rate=INTERACTIVE_TURN_RATE_RAD_S):
    """Velocidad y giro de la secuencia --demo; con loop se repite cada demo_period().

    Perfil corto: avanzar 1-3 s, giro derecha desde 3,5 s, giro izquierda 1,2 s después,
    retroceder 0,7 s después del segundo giro (2 s) y 2 s de reposo.
    """
    if loop:
        t %= demo_period(turn_s, profile, speed, turn_rate)
    if profile == "largo":
        for _, start, duration, velocity, steer in demo_largo_phases(speed, turn_rate):
            if start <= t < start + duration:
                return velocity, steer
        return 0.0, 0
    left_start = round(3.5 + turn_s + 1.2, 9)
    reverse_start = round(left_start + turn_s + 0.7, 9)
    velocity = speed if 1.0 <= t < 3.0 else (-speed if reverse_start <= t < reverse_start + 2.0 else 0.0)
    steer = 1 if 3.5 <= t < 3.5 + turn_s else (-1 if left_start <= t < left_start + turn_s else 0)
    return velocity, steer


def command_text(velocity_reference, steer_reference):
    parts = []
    if velocity_reference > 0:
        parts.append("avanzar")
    elif velocity_reference < 0:
        parts.append("retroceder")
    if steer_reference:
        parts.append("girar derecha" if steer_reference > 0 else "girar izquierda")
    return " + ".join(parts) or "quieto"


def rtos_cpu_usage(trace, columns=RTOS_TIMELINE_COLUMNS):
    """(% CPU por tarea, barra de linea de tiempo, ventana_us) de una traza G de la placa.

    La ventana va del primer start_us a now_us; los relojes de 32 bits se restan con
    modulo 2**32 para tolerar el desbordamiento.
    """
    cpu = [0.0] * len(RTOS_TASK_NAMES)
    bar = "." * columns
    events = (trace or {}).get("events") or []
    if not events:
        return cpu, bar, 0
    mask = 0xFFFFFFFF
    first = events[0]["start_us"]
    window = (trace["now_us"] - first) & mask
    if window <= 0:
        return cpu, bar, 0
    spans = []
    for event in events:
        task, offset = event["task"], (event["start_us"] - first) & mask
        if 0 <= task < len(cpu) and offset < window:
            spans.append((task, offset, min(offset + event["dur_us"], window)))
    for task, begin, end in spans:
        cpu[task] += 100.0 * (end - begin) / window
    cpu = [min(100.0, value) for value in cpu]
    chars = []
    for column in range(columns):
        low, high = window * column / columns, window * (column + 1) / columns
        busy = [0.0] * len(cpu)
        for task, begin, end in spans:
            busy[task] += max(0.0, min(end, high) - max(begin, low))
        best = max(range(len(busy)), key=busy.__getitem__)
        chars.append(RTOS_TASK_LETTERS[best] if busy[best] > 0 else ".")
    return cpu, "".join(chars), window


def format_rtos_labels(snapshot, trace, extra, state_names=None):
    """Lineas de texto del overlay FreeRTOS. snapshot/trace pueden ser None si fallo la consulta."""
    state_names = state_names or RTOS_STATE_NAMES
    extra = extra or {}
    lines = [RTOS_TITLE]
    if snapshot is None or trace is None:
        reason = extra.get("error")
        lines.append("diagnostico no disponible" + (f": {reason}" if reason else ""))
    else:
        cpu, bar, window = rtos_cpu_usage(trace)
        runs = [0] * len(RTOS_TASK_NAMES)
        for event in trace.get("events") or []:
            if 0 <= event["task"] < len(runs):
                runs[event["task"]] += 1
        for position, task in enumerate(snapshot["tasks"]):
            index = RTOS_TASK_NAMES.index(task["name"]) if task["name"] in RTOS_TASK_NAMES else position
            usage = cpu[index] if index < len(cpu) else 0.0
            activations = runs[index] if index < len(runs) else 0
            lines.append(f"{task['name']:<13}P{task['priority']} act {activations:>3} CPU {usage:5.1f}% "
                         f"pila {task['stack_free_words']:>4} n {task['count']:>6}")
        # El estado es instantaneo: quien responde la consulta D siempre aparece ejecutando.
        states = ", ".join(
            f"{RTOS_TASK_LETTERS[RTOS_TASK_NAMES.index(t['name'])] if t['name'] in RTOS_TASK_NAMES else '?'}"
            f"={state_names.get(t['state'], t['state'])[:4]}" for t in snapshot["tasks"])
        lines.append(f"Estado al consultar: {states}")
        lines.append(f"[{bar}] {window / 1000:.1f} ms")
        lines.append("U=uart_rx N=tinyml_infer S=safety_watch .=libre")
        lines.append(f"Inferencia ult/max {snapshot['infer_last_us']}/{snapshot['infer_max_us']} us"
                     f"  ida-vuelta {extra.get('latency_ms', 0.0):.1f} ms")
        lines.append(f"Heap {snapshot['free_heap_bytes']} B  activo {snapshot['uptime_ms'] / 1000:.1f} s"
                     f"  perdidas {snapshot['dropped_frames']}")
    lines.append(f"Fuerza {extra.get('force_n', 0.0):+.2f} N  incl. {extra.get('tilt_deg', 0.0):+.1f} grados"
                 f"  {extra.get('command', 'quieto')}")
    return lines


def rtos_csv_row(sim_time, snapshot, trace):
    by_name = {task["name"]: task for task in snapshot["tasks"]}
    row = [f"{sim_time:.6f}", snapshot["uptime_ms"], snapshot["free_heap_bytes"]]
    for name in RTOS_TASK_NAMES:
        task = by_name.get(name, {})
        row += [task.get("count", ""), task.get("stack_free_words", "")]
    row += [snapshot["infer_last_us"], snapshot["infer_max_us"], snapshot["dropped_frames"]]
    row += [f"{value:.2f}" for value in rtos_cpu_usage(trace)[0]]
    return row


def query_rtos(hil_link, timeout=RTOS_QUERY_TIMEOUT_S):
    """Pide D y G por el mismo serial del HIL; llamar solo con la respuesta A del paso ya recibida."""
    from diagnostico_rtos import STATE_NAMES, request_snapshot, request_trace
    hil_link.sequence += 1
    snapshot = request_snapshot(hil_link.serial, hil_link.sequence, timeout)
    hil_link.sequence += 1
    trace = dict(request_trace(hil_link.serial, hil_link.sequence, timeout), query_seq=hil_link.sequence)
    return snapshot, trace, STATE_NAMES


def rtos_trace_rows(sim_time, trace):
    return [[f"{sim_time:.6f}", trace.get("query_seq", ""), trace["now_us"], event["task"],
             event.get("name", ""), event["start_us"], event["dur_us"]] for event in trace["events"]]


def draw_rtos_labels(robot, lines):
    """Una etiqueta por línea (las multilínea de Webots desplazan caracteres) sobre otra de bloques negros."""
    width = int(max(map(len, lines)) * RTOS_BLOCK_WIDTH) + 1
    for index in range(RTOS_MAX_LABELS):
        text = lines[index] if index < len(lines) else ""
        y = RTOS_LABEL_Y + index * RTOS_LABEL_SIZE * RTOS_LINE_PITCH
        robot.setLabel(index, "█" * width if text else "", RTOS_LABEL_X, y, RTOS_LABEL_SIZE,
                       0x000000, RTOS_BG_TRANSPARENCY, RTOS_LABEL_FONT)
        robot.setLabel(RTOS_MAX_LABELS + index, text, RTOS_LABEL_X, y, RTOS_LABEL_SIZE,
                       RTOS_LABEL_COLOR, 0.0, RTOS_LABEL_FONT)


def update_rtos_overlay(robot, hil_link, csv_writer, sim_time, extra, query=query_rtos, trace_writer=None):
    """Consulta la placa y actualiza las etiquetas; un fallo nunca detiene el control."""
    snapshot = trace = state_names = None
    try:
        snapshot, trace, state_names = query(hil_link)
        if csv_writer is not None:
            csv_writer.writerow(rtos_csv_row(sim_time, snapshot, trace))
        if trace_writer is not None:
            trace_writer.writerows(rtos_trace_rows(sim_time, trace))
    except Exception as exc:  # diagnostico opcional: ValueError, TimeoutError, ImportError, serial...
        snapshot = trace = None
        extra = dict(extra, error=str(exc) or type(exc).__name__)
    lines = format_rtos_labels(snapshot, trace, extra, state_names)
    draw_rtos_labels(robot, lines)
    return lines


def snapshot_path(directory, sim_time):
    return Path(directory) / f"frame_{sim_time:06.2f}.png"


def clamp(value, lower, upper):
    return max(lower, min(upper, value))


def quantize_encoder(value, enabled):
    return math.floor(value / ENCODER_STEP_RAD) * ENCODER_STEP_RAD if enabled else value


def measure(value, bias, sigma, rng, enabled):
    return value + bias + rng.normal(0.0, sigma) if enabled else value


def delay_state(current, previous, enabled):
    return (previous if previous is not None else current) if enabled else current


def motor_response(target, previous, enabled):
    if not enabled:
        return target
    target = 0.0 if abs(target) < MOTOR_DEADZONE_NM else target
    return clamp(clamp(target, previous - MOTOR_SLEW_NM, previous + MOTOR_SLEW_NM),
                 -MAX_TORQUE_NM, MAX_TORQUE_NM)


def lqr_force(state, gain):
    return -sum(float(k) * x for k, x in zip(gain, state))


def wheel_torques(force, steer=0, yaw_rate=0.0, turn_rate=INTERACTIVE_TURN_RATE_RAD_S,
                  steer_torque=INTERACTIVE_STEER_TORQUE_NM):
    """Mix balance force and differential steering, with each motor torque limited."""
    base = clamp(force * WHEEL_RADIUS_M / 2.0, -MAX_TORQUE_NM, MAX_TORQUE_NM)
    differential = clamp(steer_torque * (steer * turn_rate - yaw_rate), -steer_torque, steer_torque)
    return (clamp(base - differential, -MAX_TORQUE_NM, MAX_TORQUE_NM),
            clamp(base + differential, -MAX_TORQUE_NM, MAX_TORQUE_NM))


def advance_interactive_target(target, velocity_reference, dt, max_target=INTERACTIVE_MAX_TARGET_M):
    requested = target + velocity_reference * dt
    bounded = clamp(requested, -max_target, max_target)
    if bounded != requested:
        return bounded, 0.0
    return bounded, velocity_reference


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_orientation(matrix):
    """Yaw en NUE a partir de la dirección global del eje local +Z."""
    if len(matrix) != 9 or not all(math.isfinite(float(value)) for value in matrix):
        raise ValueError("La orientación de Webots debe contener 9 valores finitos")
    return math.atan2(float(matrix[2]), float(matrix[8]))


def load_hil_api(project_root=PROJECT_ROOT):
    """Carga robot.py del proyecto por ruta absoluta, sin depender del cwd."""
    project_root = Path(project_root).resolve()
    module_path = project_root / "robot.py"
    if not module_path.is_file():
        raise ModuleNotFoundError(f"No existe el módulo HIL del proyecto: {module_path}")

    # robot.py importa hil_worker; agrega la raíz explícitamente porque Webots
    # inicia cada controlador con un sys.path propio y un cwd variable.
    project_path = str(project_root)
    if project_path not in sys.path:
        sys.path.insert(0, project_path)

    module_name = "_balance_project_hil_api"
    spec = importlib.util.spec_from_file_location(module_name, module_path)
    if spec is None or spec.loader is None:
        raise ImportError(f"No se pudo preparar la importación de {module_path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    try:
        spec.loader.exec_module(module)
    except Exception:
        sys.modules.pop(module_name, None)
        raise

    required = ("HILLink", "HILCommunicationError")
    if any(not hasattr(module, name) for name in required):
        sys.modules.pop(module_name, None)
        raise ImportError(f"{module_path} no expone la API HIL requerida: {required}")
    return module.HILLink, module.HILCommunicationError


def main():
    args = parse_args()
    rng = None
    if args.realismo:
        import numpy as np
        rng = np.random.default_rng(args.semilla)
        print(f"Realismo: semilla={args.semilla}")
    robot = Supervisor()
    robot_node = robot.getSelf()
    timestep = int(robot.getBasicTimeStep())
    dt = timestep / 1000.0

    imu = robot.getDevice("imu")
    gyro = robot.getDevice("gyro")
    gps = robot.getDevice("gps")
    left = robot.getDevice("left_motor")
    right = robot.getDevice("right_motor")
    imu.enable(timestep)
    gyro.enable(timestep)
    gps.enable(timestep)
    encoders = [robot.getDevice(name) for name in ("left_encoder", "right_encoder")]
    for encoder in encoders:
        encoder.enable(timestep)
    for motor in (left, right):
        motor.setPosition(float("inf"))
        motor.setVelocity(60.0)

    keyboard = None
    if args.interactive:
        keyboard = robot.getKeyboard()
        keyboard.enable(timestep)
        print("Mando interactivo: flechas o WASD; espacio suelta las teclas y frena.")

    hil_link = None
    neural_model = None
    if args.mode in ("nn3d", "nn3d_probe"):
        import numpy as np
        neural_model = np.load(ROOT / "modelo_tinyml_3d.npz")
        if (neural_model["w1"].shape != (4, 16) or neural_model["b1"].shape != (16,)
                or neural_model["w2"].shape != (16,)):
            raise ValueError("Dimensiones del modelo TinyML 3D inválidas")
    hil_error_type = None
    if args.mode == "esp8266":
        # Use the project's tested S/A sequence and timeout validation.
        try:
            HILLink, HILCommunicationError = load_hil_api()
            hil_error_type = HILCommunicationError
            hil_link = HILLink(args.port, args.baud, args.timeout)
            stage = hil_link.select_model(args.model)
            print(f"Modelo TinyML {args.model} seleccionado en la placa: {stage}")
        except Exception as exc:
            if hil_link is not None:
                hil_link.close()
            for motor in (left, right):
                motor.setTorque(0.0)
            robot.simulationSetMode(robot.SIMULATION_MODE_PAUSE)
            print(f"HIL no disponible; simulacion pausada antes de usar motores: {exc}")
            return
        if args.model == "2D":
            print("MODO EXPERIMENTAL ESP8266: TinyML 2D antigua, sin recalibrar para esta planta 3D.")

    gain_file = ROOT / "lqr_webots.json"
    gain = FALLBACK_K
    if gain_file.is_file() and args.mode in ("lqr", "identify", "probe", "drive_probe"):
        try:
            candidate = json.loads(gain_file.read_text(encoding="utf-8"))["K"]
            if len(candidate) == 4 and all(math.isfinite(float(v)) for v in candidate):
                gain = [float(v) for v in candidate]
                print(f"Ganancia LQR cargada: {gain_file}")
        except (OSError, ValueError, KeyError, TypeError) as exc:
            print(f"No se pudo leer {gain_file}: {exc}; se usa la ganancia inicial.")
    elif args.mode in ("lqr", "identify", "probe", "drive_probe"):
        print("AVISO: usando K inicial estimada, pendiente de identificacion/calibracion.")

    # El LQR candidato identificado pertenece a una geometría de rueda anterior.
    # Hasta recalibrar con la geometría corregida, drive_probe usa la K provisional.
    if args.mode == "drive_probe":
        gain = FALLBACK_K
        print(f"drive_probe usa K provisional para balance: {gain}")

    # La postura vertical del robot es theta=0 en coordenadas NUE.
    if robot.step(timestep) == -1:
        return
    x_initial, _, z_initial = gps.getValues()
    yaw_initial = yaw_from_orientation(robot_node.getOrientation())
    initial_pitch = wrap_angle(imu.getRollPitchYaw()[0])
    initial_odometry = WHEEL_RADIUS_M * (sum(quantize_encoder(encoder.getValue(), args.realismo) for encoder in encoders) / 2 + initial_pitch)
    previous_odometry = 0.0
    print(f"Webots listo: dt={dt:.3f}s, z0={z_initial:.4f} m, modo={args.mode}")

    stream = None
    writer = None
    # El modo interactivo solo registra si se pidió un --csv explícito.
    drive_log = args.demo or (args.interactive and args.csv != ROOT / "identify.csv")
    drive_extra = args.demo_profile == "largo" or args.interactive
    if args.mode in ("identify", "probe", "drive_probe", "nn3d_probe") or drive_log:
        args.csv.parent.mkdir(parents=True, exist_ok=True)
        stream = args.csv.open("w", newline="", encoding="utf-8")
        writer = csv.writer(stream)
        if drive_log:
            writer.writerow(("t", "z", "theta", "yaw", "v_ref", "steer_ref")
                            + (DEMO_LARGO_CSV_EXTRA if drive_extra else ())
                            + (REALISM_CSV_EXTRA if args.realismo else ()))
        elif args.mode == "drive_probe":
            writer.writerow(("t", "z", "theta", "yaw", "left_encoder", "right_encoder",
                             "stabilizing_force", "left_probe_torque", "right_probe_torque",
                             "left_torque", "right_torque"))
        else:
            columns = ("t", "x", "v", "theta", "omega", "u")
            writer.writerow(columns + (("left_encoder", "right_encoder") if args.mode in ("probe", "nn3d_probe") else ()))
        print(f"Registro de prueba: {args.csv}")

    rtos_stream = rtos_writer = None
    if args.rtos_csv:
        args.rtos_csv.parent.mkdir(parents=True, exist_ok=True)
        rtos_stream = args.rtos_csv.open("w", newline="", encoding="utf-8")
        rtos_writer = csv.writer(rtos_stream)
        rtos_writer.writerow(RTOS_CSV_HEADER)
        print(f"Registro FreeRTOS: {args.rtos_csv}")
    trace_stream = trace_writer = None
    if args.rtos_trace_csv:
        args.rtos_trace_csv.parent.mkdir(parents=True, exist_ok=True)
        trace_stream = args.rtos_trace_csv.open("w", newline="", encoding="utf-8")
        trace_writer = csv.writer(trace_stream)
        trace_writer.writerow(RTOS_TRACE_HEADER)
        print(f"Traza cruda FreeRTOS: {args.rtos_trace_csv}")
    next_rtos = next_snapshot = 0.0
    if args.snapshots:
        args.snapshots.mkdir(parents=True, exist_ok=True)
        print(f"Capturas de la vista 3D: {args.snapshots}")

    sample = 0
    aborted = False
    communication_failed = False
    state = None
    target_offset = 0.0
    velocity_reference = 0.0
    steer_reference = 0
    previous_command = (0.0, 0)
    previous_yaw = 0.0
    previous_state = None
    previous_torques = (0.0, 0.0)
    velocity_samples = deque(maxlen=5)
    if args.realismo:
        robot.setLabel(2 * RTOS_MAX_LABELS, "Realismo: ruido IMU/encoder, retardo 10 ms, zona muerta motor",
                       0.01, 0.94, 0.05, RTOS_LABEL_COLOR, 0.0, RTOS_LABEL_FONT)
    try:
        while robot.step(timestep) != -1:
            if keyboard is not None:
                pressed = set()
                # Webots returns currently held keys. Drain the bounded queue
                # without blocking the synchronized physics/control loop.
                for _ in range(7):
                    key = keyboard.getKey()
                    if key < 0:
                        break
                    pressed.add(key)
                velocity_reference, steer_reference = drive_references_from_keys(
                    pressed, up=Keyboard.UP, down=Keyboard.DOWN,
                    left=Keyboard.LEFT, right=Keyboard.RIGHT, max_speed=args.drive_speed)
                command = (velocity_reference, steer_reference)
                if command != previous_command:
                    print(f"Mando: velocidad={velocity_reference:+.2f} m/s, giro={steer_reference:+d}", flush=True)
                    previous_command = command
                target_offset, velocity_reference = advance_interactive_target(
                    target_offset, velocity_reference, dt, args.max_target)
            elif args.demo:
                velocity_reference, steer_reference = demo_references(
                    robot.getTime(), args.demo_loop, args.demo_turn_seconds, args.demo_profile,
                    args.drive_speed, args.turn_rate)
                target_offset, velocity_reference = advance_interactive_target(
                    target_offset, velocity_reference, dt, args.max_target)

            values = gps.getValues()
            velocity = gps.getSpeedVector()
            attitude = imu.getRollPitchYaw()
            rates = gyro.getValues()
            pitch_real = wrap_angle(attitude[0])
            pitch = measure(pitch_real, PITCH_BIAS_RAD, PITCH_NOISE_RAD, rng, args.realismo)
            pitch_rate = measure(rates[0], GYRO_BIAS_RAD_S, GYRO_NOISE_RAD_S, rng, args.realismo)
            if args.interactive or args.demo:
                # Los encoders son relativos al chasis: sumar pitch da el
                # recorrido longitudinal incluso tras un giro de dirección.
                odometry = WHEEL_RADIUS_M * (sum(quantize_encoder(encoder.getValue(), args.realismo) for encoder in encoders) / 2 + pitch) - initial_odometry
                forward_velocity = (odometry - previous_odometry) / dt
                previous_odometry = odometry
                if args.realismo:
                    velocity_samples.append(forward_velocity)
                    forward_velocity = sum(velocity_samples) / len(velocity_samples)
                state = (odometry - args.target - target_offset,
                         forward_velocity - velocity_reference, pitch, pitch_rate)
            else:
                state = (values[2] - z_initial - args.target, velocity[2], pitch, pitch_rate)
            yaw = wrap_angle(yaw_from_orientation(robot_node.getOrientation()) - yaw_initial)
            yaw_rate_real = wrap_angle(yaw - previous_yaw) / dt
            previous_yaw = yaw
            yaw_rate = measure(rates[1], GYRO_BIAS_RAD_S, GYRO_NOISE_RAD_S, rng, True) if args.realismo else yaw_rate_real
            measured_state = state
            state = delay_state(measured_state, previous_state, args.realismo)
            previous_state = measured_state
            push = 0.0
            if args.empujes:
                tick = round(robot.getTime() / dt)
                period = round(8.0 / dt)
                if tick >= period and tick % period < round(0.1 / dt):
                    push = 1.0 if (tick // period) % 2 else -1.0
                    robot_node.addForce([0.0, 0.0, push], False)
            if args.mode == "esp8266":
                try:
                    force, sequence, latency_ms = hil_link.command(state)
                except hil_error_type as exc:
                    print(f"HIL detenido en muestra {sample}; no se avanza otro paso: {exc}")
                    for motor in (left, right):
                        motor.setTorque(0.0)
                    robot.simulationSetMode(robot.SIMULATION_MODE_PAUSE)
                    communication_failed = True
                    break
                if sample % 100 == 0:
                    print(f"HIL seq={sequence}, latencia={latency_ms:.2f} ms, "
                          f"u={force:.3f} N, x={state[0]:.3f} m, "
                          f"inclinacion={math.degrees(state[2]):.3f} grados", flush=True)
            elif args.mode == "drive_probe":
                # Mantener LQR activo evita que la planta vertical caiga antes
                # de la primera medición. Se superponen pulsos pequeños.
                t = robot.getTime()
                probe = args.probe_torque
                stabilizing_force = -sum(float(k) * x for k, x in zip(gain, state))
                stabilizing_force = max(-2.0 * MAX_TORQUE_NM / WHEEL_RADIUS_M,
                                        min(2.0 * MAX_TORQUE_NM / WHEEL_RADIUS_M,
                                            stabilizing_force))
                base_torque = stabilizing_force * WHEEL_RADIUS_M / 2.0
                left_probe_torque = right_probe_torque = 0.0
                if 0.50 <= t < 0.80:
                    left_probe_torque = right_probe_torque = probe
                elif 1.20 <= t < 1.50:
                    left_probe_torque = right_probe_torque = -probe
                elif 2.00 <= t < 2.30:
                    left_probe_torque, right_probe_torque = probe, -probe
                elif 3.00 <= t < 3.30:
                    left_probe_torque, right_probe_torque = -probe, probe
                left_torque = max(-MAX_TORQUE_NM, min(MAX_TORQUE_NM,
                                                       base_torque + left_probe_torque))
                right_torque = max(-MAX_TORQUE_NM, min(MAX_TORQUE_NM,
                                                        base_torque + right_probe_torque))
                force = stabilizing_force
            elif neural_model is not None:
                hidden = np.maximum(0, (np.asarray(state) / np.array([1.0, 2.0, 0.2, 2.0])) @ neural_model["w1"] + neural_model["b1"])
                force = float((hidden @ neural_model["w2"] + neural_model["b2"]) * 10.0)
                if args.mode == "nn3d_probe":
                    t = robot.getTime()
                    force += 2.0 if 1.0 <= t < 1.3 else (-2.0 if 3.0 <= t < 3.3 else 0.0)
            else:
                force = lqr_force(state, gain)
                if args.mode == "identify":
                    # Señal alternada cada 100 ms alrededor del equilibrio.
                    prbs = args.excitation if (sample // 10) % 2 == 0 else -args.excitation
                    force += prbs
                elif args.mode == "probe":
                    # Pulsos simétricos sobre el control para comprobar rodadura.
                    t = robot.getTime()
                    force += 2.0 if 1.0 <= t < 1.3 else (-2.0 if 3.0 <= t < 3.3 else 0.0)
            if args.mode != "drive_probe":
                force = max(-2.0 * MAX_TORQUE_NM / WHEEL_RADIUS_M,
                            min(2.0 * MAX_TORQUE_NM / WHEEL_RADIUS_M, force))
                if args.interactive or args.demo:
                    left_torque, right_torque = wheel_torques(
                        force, steer_reference, yaw_rate, args.turn_rate, args.steer_torque)
                else:
                    torque = force * WHEEL_RADIUS_M / 2.0
                    left_torque = right_torque = torque
            left_torque = motor_response(left_torque, previous_torques[0], args.realismo)
            right_torque = motor_response(right_torque, previous_torques[1], args.realismo)
            previous_torques = (left_torque, right_torque)
            left.setTorque(left_torque)
            right.setTorque(right_torque)

            if writer and drive_log:
                writer.writerow((f"{robot.getTime():.6f}", f"{values[2]-z_initial:.9g}",
                                 f"{pitch_real if args.realismo else state[2]:.9g}", f"{yaw:.9g}",
                                 f"{velocity_reference:.9g}", str(steer_reference),
                                 *((f"{values[0]-x_initial:.9g}", f"{force:.9g}", f"{left_torque:.9g}",
                                    f"{right_torque:.9g}") if drive_extra else ()),
                                 *((f"{pitch:.9g}", f"{pitch_real:.9g}", f"{yaw_rate:.9g}",
                                    f"{left_torque:.9g}", f"{right_torque:.9g}", f"{push:.9g}",
                                    f"{rates[1]:.9g}", f"{yaw_rate_real:.9g}") if args.realismo else ())))
                if sample % 100 == 0:
                    stream.flush()
            elif writer and args.mode != "drive_probe":
                row = (f"{robot.getTime():.6f}", *(f"{v:.9g}" for v in state), f"{force:.9g}")
                if args.mode in ("probe", "nn3d_probe"):
                    row += tuple(f"{encoder.getValue():.9g}" for encoder in encoders)
                writer.writerow(row)
                if sample % 100 == 0:
                    stream.flush()
            elif writer:
                writer.writerow((f"{robot.getTime():.6f}", f"{values[2]-z_initial:.9g}",
                                 f"{state[2]:.9g}", f"{yaw:.9g}",
                                 *(f"{encoder.getValue():.9g}" for encoder in encoders),
                                 f"{stabilizing_force:.9g}", f"{left_probe_torque:.9g}",
                                 f"{right_probe_torque:.9g}",
                                 f"{left_torque:.9g}", f"{right_torque:.9g}"))
                if sample % 100 == 0:
                    stream.flush()

            if args.rtos_overlay > 0 and robot.getTime() >= next_rtos:
                next_rtos = robot.getTime() + args.rtos_overlay
                update_rtos_overlay(robot, hil_link, rtos_writer, robot.getTime(), {
                    "latency_ms": latency_ms, "force_n": force, "tilt_deg": math.degrees(state[2]),
                    "command": command_text(velocity_reference, steer_reference)},
                    trace_writer=trace_writer)
                for open_stream in (rtos_stream, trace_stream):
                    if open_stream:
                        open_stream.flush()
            if args.snapshots and robot.getTime() >= next_snapshot:
                next_snapshot = robot.getTime() + args.snapshot_every
                robot.exportImage(str(snapshot_path(args.snapshots, robot.getTime())), 90)

            if abs(state[2]) > math.radians(60):
                print(f"Corte por caida: theta={math.degrees(state[2]):.1f} grados")
                aborted = True
                robot.simulationSetMode(robot.SIMULATION_MODE_PAUSE)
                break
            if args.duration > 0 and robot.getTime() >= args.duration:
                break
            sample += 1
    finally:
        for motor in (left, right):
            motor.setTorque(0.0)
        if stream:
            stream.close()
        for open_stream in (rtos_stream, trace_stream):
            if open_stream:
                open_stream.close()
        if hil_link:
            hil_link.close()
        if neural_model is not None:
            neural_model.close()
    if args.mode == "identify":
        print(f"Filas guardadas: {sample}; archivo: {args.csv}")
    if state is not None:
        print(f"Resultado: modo={args.mode}, muestras={sample}, "
              f"tiempo={robot.getTime():.2f} s, desplazamiento={state[0]:.4f} m, "
              f"inclinacion={math.degrees(state[2]):.3f} grados, caida={aborted}")
    if aborted and args.mode == "identify":
        print("La identificacion termino antes de la duracion solicitada; revisar estabilidad de K.")
    if args.duration > 0 and not communication_failed:
        robot.simulationQuit(1 if aborted else 0)


if __name__ == "__main__":
    main()
