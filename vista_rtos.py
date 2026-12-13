"""Muestra una captura viva de datos reales de FreeRTOS en el ESP8266."""
import argparse
import math
import queue
import threading
import time
import tkinter as tk
from tkinter import ttk

import serial

from diagnostico_rtos import STATE_NAMES, TASK_NAMES, request_snapshot, request_trace
from robot import HILLink


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    args = parser.parse_args()
    root = tk.Tk()
    root.title("Diagnóstico FreeRTOS - NodeMCU ESP8266")
    root.geometry("860x600")
    root.resizable(False, False)
    frame = ttk.Frame(root, padding=20)
    frame.pack(fill="both", expand=True)
    ttk.Label(frame, text="FreeRTOS · NodeMCU ESP8266", font=("Segoe UI", 18, "bold")).pack(anchor="w")
    status = tk.StringVar(value=f"Conectando a {args.port}…")
    ttk.Label(frame, textvariable=status, font=("Segoe UI", 10)).pack(anchor="w", pady=(4, 14))
    info = tk.StringVar(value="Esperando datos de la placa…")
    ttk.Label(frame, textvariable=info, font=("Consolas", 11), justify="left").pack(anchor="w")
    ttk.Label(frame, text="El estado es autoinformado por cada tarea, no es el estado del kernel; pila en palabras.").pack(anchor="w")
    canvas = tk.Canvas(frame, height=225, background="white", highlightthickness=1, highlightbackground="#ccd5da")
    canvas.pack(fill="x", pady=10)

    def draw_trace(trace):
        canvas.delete("all")
        events = trace["events"]
        left, right = 145, max(150, canvas.winfo_width() - 25)
        span = max(1000, max((event["age_us"] for event in events), default=0))
        colors = ("#287c8e", "#d58936", "#6879a8")
        for i, name in enumerate(TASK_NAMES):
            y = 35 + i * 48
            canvas.create_text(left - 10, y, text=name, anchor="e")
            canvas.create_line(left, y + 16, right, y + 16, fill="#e0e5e8")
        for event in events:
            y = 35 + event["task"] * 48
            x0 = right - event["age_us"] / span * (right - left)
            x1 = min(right, x0 + event["dur_us"] / span * (right - left))
            canvas.create_rectangle(x0, y - 9, max(x0 + 2, x1), y + 9,
                                    fill=colors[event["task"]], outline="")
        canvas.create_line(left, 185, right, 185, fill="#455a64")
        for i in range(5):
            x = left + (right - left) * i / 4
            canvas.create_line(x, 185, x, 190)
            canvas.create_text(x, 203, text=f"{-span * (4-i) / 4000:.1f} ms")
        canvas.create_text(right, 220, text="Tiempo relativo a la consulta", anchor="e")
    stopped = threading.Event()
    messages = queue.Queue()

    def work():
        try:
            with serial.Serial(args.port, baudrate=115200, timeout=0.5, write_timeout=0.5) as port:
                time.sleep(1.5)
                link = HILLink(args.port, timeout=0.5, serial_port=port)
                link.select_model("3D")
                sequence = 0
                while not stopped.is_set():
                    # Ráfaga de 30 pasos a ~100 Hz para que la traza muestre carga de control real.
                    for k in range(30):
                        angle = 0.05 * math.sin(0.2 * (sequence * 30 + k))
                        force, _, latency = link.command([0., 0., angle, 0.])
                        time.sleep(0.01)
                    sequence += 1
                    sample = request_snapshot(port, sequence, 0.5)
                    trace = request_trace(port, sequence, 0.5)
                    messages.put((sample, trace, force, latency))
                    stopped.wait(0.5)
        except Exception as exc:
            messages.put(exc)

    def update():
        try:
            while True:
                item = messages.get_nowait()
                if isinstance(item, Exception):
                    status.set(f"Error de conexión: {item}")
                    continue
                sample, trace, force, latency = item
                status.set(f"{args.port} conectado · Datos reales leídos de la placa")
                rows = "\n".join(
                    f"{task['name']:<16} {STATE_NAMES[task['state']]:<12} {task['priority']:>9} {task['stack_free_words']:>11} {task['count']:>9}"
                    for task in sample["tasks"])
                info.set(
                    f"Tiempo: {sample['uptime_ms'] / 1000:.2f} s   Heap: {sample['free_heap_bytes']} bytes   Tareas: {sample['total_tasks']}\n"
                    f"{'Tarea':<16} {'Estado':<12} {'Prioridad':>9} {'Pila libre':>11} {'Contador':>9}\n"
                    f"{rows}\n"
                    f"Inferencia: {sample['infer_last_us']} µs (máx. {sample['infer_max_us']} µs)  Descartadas: {sample['dropped_frames']}\n"
                    f"Prueba: {force:.4f} N  Ida/vuelta: {latency:.1f} ms"
                )
                draw_trace(trace)
        except queue.Empty:
            pass
        root.after(100, update)

    def close():
        stopped.set()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", close)
    threading.Thread(target=work, daemon=True).start()
    update()
    root.mainloop()


if __name__ == "__main__":
    main()
