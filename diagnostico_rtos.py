"""Consulta m?tricas reales de las tareas de la NodeMCU ESP8266 por UART0."""
import argparse
import time

TASK_NAMES = ("uart_rx", "tinyml_infer", "safety_watch")
STATE_NAMES = {"R": "ejecutando", "B": "bloqueada"}


def _fields(line):
    try:
        return (line.decode("ascii") if isinstance(line, bytes) else line).strip().split(",")
    except UnicodeDecodeError as exc:
        raise ValueError("La respuesta no es ASCII") from exc


def _number(value):
    if not value.isascii() or not value.isdigit():
        raise ValueError("Valor num?rico inv?lido o negativo")
    return int(value)


def _header(fields, kind, expected_sequence, count):
    if len(fields) != count or fields[0] != kind:
        raise ValueError("Formato de respuesta inv?lido")
    if _number(fields[1]) != expected_sequence:
        raise ValueError("Secuencia de respuesta incorrecta")


def parse_snapshot(line, expected_sequence):
    fields = _fields(line)
    _header(fields, "T", expected_sequence, 11)
    tasks = []
    for index, value in enumerate(fields[5:8]):
        parts = value.split(":")
        if len(parts) != 5 or parts[0] != TASK_NAMES[index]:
            raise ValueError("Tarea o formato de tarea inv?lido")
        if parts[1] not in STATE_NAMES:
            raise ValueError("Estado de tarea desconocido")
        tasks.append(dict(name=parts[0], state=parts[1], stack_free_words=_number(parts[2]),
                          count=_number(parts[3]), priority=_number(parts[4])))
    return dict(uptime_ms=_number(fields[2]), free_heap_bytes=_number(fields[3]),
                total_tasks=_number(fields[4]), tasks=tasks, infer_last_us=_number(fields[8]),
                infer_max_us=_number(fields[9]), dropped_frames=_number(fields[10]))


def parse_trace(line, expected_sequence):
    fields = _fields(line)
    _header(fields, "G", expected_sequence, 5)
    now, count = _number(fields[2]), _number(fields[3])
    if now > 0xffffffff or count > 48:
        raise ValueError("Tiempo o cantidad de eventos fuera de rango")
    entries = fields[4].split(";") if fields[4] else []
    if len(entries) != count:
        raise ValueError("Cantidad de eventos incorrecta")
    events = []
    for entry in entries:
        parts = entry.split(":")
        if len(parts) != 3:
            raise ValueError("Formato de evento inv?lido")
        task, start, duration = map(_number, parts)
        if task >= len(TASK_NAMES) or start > 0xffffffff or duration > 0xffffffff:
            raise ValueError("Evento fuera de rango")
        events.append(dict(task=task, name=TASK_NAMES[task], start_us=start, dur_us=duration,
                           age_us=(now - start) % (2**32)))
    return dict(now_us=now, events=events)


def _request(serial_port, sequence, timeout, command, parser):
    serial_port.write(f"{command},{sequence}\n".encode("ascii"))
    serial_port.flush()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        serial_port.timeout = max(0.01, deadline - time.monotonic())
        response = serial_port.readline()
        if response.startswith(("T," if command == "D" else f"{command},").encode("ascii")):
            return parser(response, sequence)
    raise TimeoutError(f"No lleg? diagn?stico para la solicitud {sequence}")


TIMING_FIELDS = ("isr_count", "isr_last_us", "isr_max_us", "isr_sum_us",
                 "period_count", "period_min_us", "period_max_us", "period_sum_us")


def parse_timing(line, expected_sequence):
    """Respuesta L: ventana desde el L anterior (la placa reinicia los acumulados al responder)."""
    fields = _fields(line)
    _header(fields, "L", expected_sequence, 2 + len(TIMING_FIELDS))
    return dict(zip(TIMING_FIELDS, map(_number, fields[2:])))


def request_timing(serial_port, sequence, timeout):
    return _request(serial_port, sequence, timeout, "L", parse_timing)


def request_snapshot(serial_port, sequence, timeout):
    return _request(serial_port, sequence, timeout, "D", parse_snapshot)


def request_trace(serial_port, sequence, timeout):
    return _request(serial_port, sequence, timeout, "G", parse_trace)


def print_snapshot(sample):
    print(f"Tiempo: {sample['uptime_ms'] / 1000:.2f} s; heap libre: {sample['free_heap_bytes']} bytes; tareas: {sample['total_tasks']}")
    print("Tarea             Estado       Prioridad  Pila libre  Contador")
    for task in sample["tasks"]:
        print(f"{task['name']:<17} {STATE_NAMES[task['state']]:<12} {task['priority']:>9} {task['stack_free_words']:>11} {task['count']:>9}")
    print(f"Inferencia: ?ltima {sample['infer_last_us']} ?s, m?xima {sample['infer_max_us']} ?s; descartadas: {sample['dropped_frames']}")
    print("El estado es autoinformado por cada tarea; no es el estado del kernel.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=2.0)
    parser.add_argument("--watch", type=float, help="actualizar cada N segundos para observar contadores")
    args = parser.parse_args()
    if args.timeout <= 0 or (args.watch is not None and args.watch <= 0):
        parser.error("timeout e intervalo deben ser positivos")
    try:
        import serial
    except ImportError as exc:
        parser.error(f"falta pyserial en el entorno Conda: {exc}")
    with serial.Serial(args.port, baudrate=args.baud, timeout=args.timeout, write_timeout=args.timeout) as port:
        time.sleep(1.5)  # Permite que termine el texto de arranque ROM si abrir el puerto reinició la placa.
        sequence = 0
        try:
            while True:
                sequence = (sequence + 1) & 0xFFFFFFFF
                sample = request_snapshot(port, sequence, args.timeout)
                if args.watch is None:
                    print_snapshot(sample)
                    return
                print("\033[2J\033[H", end="")
                print_snapshot(sample)
                time.sleep(args.watch)
        except KeyboardInterrupt:
            return


if __name__ == "__main__":
    main()
