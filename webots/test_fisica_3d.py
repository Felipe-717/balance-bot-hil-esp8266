"""Comprueba invariantes geométricas del BalanceBot, sin lanzar Webots."""
import math
import re
from pathlib import Path

WEBOTS = Path(__file__).resolve().parent
NUM = r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?"


def block(text, pattern):
    match = re.search(pattern, text)
    if not match:
        return None
    start = text.find("{", match.start())
    depth = 0
    for end in range(start, len(text)):
        if text[end] == "{":
            depth += 1
        elif text[end] == "}":
            depth -= 1
            if depth == 0:
                return text[start + 1:end]
    return None


def blocks(text, name):
    result, pos = [], 0
    pattern = rf"\b{re.escape(name)}\s*\{{"
    while match := re.search(pattern, text[pos:]):
        start = pos + match.start()
        opening = text.find("{", start)
        depth = 0
        for end in range(opening, len(text)):
            if text[end] == "{":
                depth += 1
            elif text[end] == "}":
                depth -= 1
                if depth == 0:
                    result.append(text[opening + 1:end])
                    pos = end + 1
                    break
        else:
            break
    return result


def vector(text, field, length=3):
    match = re.search(rf"\b{re.escape(field)}\s+({NUM}(?:\s+{NUM}){{{length - 1}}})", text)
    return tuple(map(float, match.group(1).split())) if match else None


def scalar(text, field):
    match = re.search(rf"\b{re.escape(field)}\s+({NUM})", text)
    return float(match.group(1)) if match else None


def cylinder_axis(transform):
    rotation = vector(transform, "rotation", 4)
    if not rotation:
        return (0.0, 0.0, 1.0)
    x, y, z, angle = rotation
    norm = math.sqrt(x*x + y*y + z*z)
    if norm == 0:
        return (0.0, 0.0, 1.0)
    x, y, z = x/norm, y/norm, z/norm
    dot = z
    # Webots Cylinder axis is local +Z; rotate it with axis-angle.
    return (y*math.sin(angle) + x*dot*(1-math.cos(angle)),
            -x*math.sin(angle) + y*dot*(1-math.cos(angle)),
            math.cos(angle) + z*dot*(1-math.cos(angle)))


class Audit:
    def __init__(self):
        self.ok = 0
        self.errors = []

    def check(self, label, condition, detail=""):
        if condition:
            self.ok += 1
        else:
            self.errors.append(f"FAIL: {label}" + (f" ({detail})" if detail else ""))


def inspect(path, audit):
    text = re.sub(r"(?m)#.*$", "", path.read_text(encoding="utf-8"))
    info = block(text, r"\bWorldInfo\s*\{") or ""
    audit.check(f"{path.name}: paso 10 ms", scalar(info, "basicTimeStep") == 10)
    audit.check(f"{path.name}: coordenadas NUE", 'coordinateSystem "NUE"' in info)

    floor = next((item for item in blocks(text, "Solid") if 'name "floor"' in item), "")
    floor_position, floor_size = vector(floor, "translation"), vector(floor, "size")
    floor_top = floor_position[1] + floor_size[1]/2 if floor_position and floor_size else None
    audit.check(f"{path.name}: piso arriba en Y=0", floor_top is not None and abs(floor_top) < 1e-6)

    robot = block(text, r"DEF\s+BALANCE_BOT\s+Robot\s*\{")
    if robot is None:
        audit.check(f"{path.name}: existe BALANCE_BOT", False)
        return None
    root = vector(robot, "translation")
    rotation = vector(robot, "rotation", 4)
    audit.check(f"{path.name}: origen inicial Y=0.10 m", root is not None and abs(root[1]-0.10) < 1e-6)
    audit.check(f"{path.name}: tilt inicial +X", rotation is not None and rotation[:3] == (1.0, 0.0, 0.0)
                and 0.005 <= rotation[3] <= 0.05)
    audit.check(f"{path.name}: IMU, gyro y GPS presentes",
                all(re.search(rf"\b{name}\s*\{{", robot) for name in ("InertialUnit", "Gyro", "GPS")))

    hinges = blocks(robot, "HingeJoint")
    audit.check(f"{path.name}: dos ruedas", len(hinges) == 2, str(len(hinges)))
    wheel_x, radii, clearances, motors, encoders = [], [], [], [], []
    body_block = block(robot, r"(?m)^ {2}boundingObject\s+Transform\s*\{") or ""
    box = re.search(r"Box\s*\{\s*size\s+(" + NUM + r")\s+(" + NUM + r")\s+(" + NUM + r")", body_block)
    body_size = tuple(map(float, box.groups())) if box else None
    audit.check("chasis ancho en X y estrecho en Z", body_size is not None and body_size[0] > body_size[2], str(body_size))

    for index, hinge in enumerate(hinges):
        params = block(hinge, r"HingeJointParameters\s*\{") or ""
        anchor, axis = vector(params, "anchor"), vector(params, "axis")
        if anchor:
            wheel_x.append(anchor[0])
        audit.check(f"rueda {index}: bisagra +X", axis == (1.0, 0.0, 0.0), str(axis))
        motor = re.search(r'RotationalMotor\s*\{[^}]*name\s+"([^"]+)"[^}]*maxTorque\s+(' + NUM + r')', hinge)
        encoder = re.search(r'PositionSensor\s*\{[^}]*name\s+"([^"]+)"', hinge)
        if motor:
            motors.append(motor.group(1))
        if encoder:
            encoders.append(encoder.group(1))
        audit.check(f"rueda {index}: motor y encoder", motor is not None and encoder is not None)

        endpoint = block(hinge, r"endPoint\s+Solid\s*\{") or ""
        wheel = re.search(r"geometry\s+Cylinder\s*\{\s*radius\s+(" + NUM + r")\s+height\s+(" + NUM + r")", endpoint)
        radius, thickness = tuple(map(float, wheel.groups())) if wheel else (None, None)
        bounding = block(endpoint, r"boundingObject\s+Transform\s*\{") or ""
        bound_radius = scalar(bounding, "radius")
        radii.append(radius)
        audit.check(f"rueda {index}: radio visual/colisión igual",
                    radius is not None and bound_radius is not None and abs(radius-bound_radius) < 1e-6,
                    f"{radius}/{bound_radius}")

        visual_axes = []
        for transform in blocks(endpoint, "Transform"):
            candidate = re.search(r"geometry\s+Cylinder\s*\{\s*radius\s+(" + NUM + r")", transform)
            if candidate and radius is not None and abs(float(candidate.group(1))-radius) < 1e-6:
                visual_axes.append(cylinder_axis(transform))
        axes_ok = bool(visual_axes) and all(a and abs(abs(a[0])-1) < 1e-6 and abs(a[1]) < 1e-6
                                           and abs(a[2]) < 1e-6 for a in visual_axes)
        bound_axis = cylinder_axis(bounding)
        bound_ok = bound_axis and abs(abs(bound_axis[0])-1) < 1e-6 and abs(bound_axis[1]) < 1e-6 and abs(bound_axis[2]) < 1e-6
        audit.check(f"rueda {index}: cilindro y colisión paralelos al eje", axes_ok and bound_ok)
        if thickness is not None and body_size is not None and anchor:
            clearances.append(abs(anchor[0]) - thickness/2 - body_size[0]/2)

    audit.check("ruedas simétricas y separadas", len(wheel_x) == 2 and abs(wheel_x[0]+wheel_x[1]) < 1e-6
                and abs(wheel_x[0]) > 0.1, str(wheel_x))
    audit.check("encoders izquierdo y derecho presentes", set(encoders) == {"left_encoder", "right_encoder"}, str(encoders))
    audit.check("motores tienen torques iguales", set(motors) == {"left_motor", "right_motor"})
    audit.check("ruedas quedan fuera del chasis", len(clearances) == 2 and min(clearances) > 0, str(clearances))

    physics = block(robot, r"(?m)^ {2}physics\s+Physics\s*\{") or ""
    mass, com = scalar(physics, "mass"), vector(physics, "centerOfMass")
    audit.check("masa y COM del cuerpo positivos", mass is not None and mass > 0 and com is not None and com[1] > 0)
    anchor = vector(block(hinges[0], r"HingeJointParameters\s*\{") or "", "anchor") if hinges else None
    contact_error = root[1] + anchor[1] - floor_top - radii[0] if root and anchor and floor_top is not None and radii and radii[0] else None
    audit.check("rueda apoya en el piso", contact_error is not None and abs(contact_error) <= 0.002,
                f"error vertical={contact_error} m")

    normalized = re.sub(r'controller\s+"[^"]*"', 'controller ""', robot)
    normalized = re.sub(r"controllerArgs\s*\[[^]]*\]", "controllerArgs []", normalized)
    return re.sub(r"\s+", " ", normalized).strip()


def main():
    audit = Audit()
    test = inspect(WEBOTS / "worlds" / "balance_bot_test.wbt", audit)
    main_world = inspect(WEBOTS / "worlds" / "balance_bot.wbt", audit)
    audit.check("mundo de prueba y principal comparten geometría", test is not None and test == main_world)
    for error in audit.errors:
        print(error)
    print(f"Auditoría estática: {audit.ok} invariantes correctos, {len(audit.errors)} fallidos")
    print("Nota: no comprueba rodadura, signo de encoder ni estabilidad en tiempo de simulación.")
    return 1 if audit.errors else 0


if __name__ == "__main__":
    raise SystemExit(main())
