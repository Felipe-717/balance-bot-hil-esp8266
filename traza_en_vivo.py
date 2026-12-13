"""Traza FreeRTOS en tiempo real mientras corre Webots, leyendo los CSV que el controlador va escribiendo.

No abre COM5 (lo usa Webots): sigue <prefijo>_rtos.csv y <prefijo>_trace.csv, que el controlador
vacía a disco en cada consulta a la placa (cada 0,5 s de simulación).
Uso: .\\.conda\\python.exe traza_en_vivo.py [--prefijo webots/interactivo_esp8266]
"""
import argparse
import csv
import tkinter as tk
from pathlib import Path
from tkinter import ttk

TAREAS = ("uart_rx", "tinyml_infer", "safety_watch")
COLORES = ("#2468a2", "#b04b28", "#39774b")
MODULO = 2**32


class Seguidor:
    """Lee solo las líneas completas nuevas de un CSV que otro proceso está escribiendo."""

    def __init__(self, ruta):
        self.ruta, self.pos, self.cabecera, self.resto = Path(ruta), 0, None, ""

    def nuevas(self):
        if not self.ruta.exists():
            return []
        if self.ruta.stat().st_size < self.pos:  # Webots reinició y truncó el archivo
            self.pos, self.cabecera, self.resto = 0, None, ""
        with self.ruta.open(encoding="utf-8", newline="") as archivo:
            archivo.seek(self.pos)
            texto = self.resto + archivo.read()
            self.pos = archivo.tell()
        lineas = texto.split("\n")
        self.resto = lineas.pop()  # línea incompleta: se completa en la próxima lectura
        filas = list(csv.reader([l for l in lineas if l.strip()]))
        if self.cabecera is None and filas:
            self.cabecera = filas.pop(0)
        return [dict(zip(self.cabecera, f)) for f in filas]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--prefijo", default="webots/interactivo_esp8266")
    args = parser.parse_args()
    rtos, traza = Seguidor(f"{args.prefijo}_rtos.csv"), Seguidor(f"{args.prefijo}_trace.csv")

    root = tk.Tk()
    root.title("Traza FreeRTOS en vivo · ESP8266 (desde Webots)")
    root.geometry("980x720")
    marco = ttk.Frame(root, padding=12)
    marco.pack(fill="both", expand=True)
    estado = tk.StringVar(value=f"Esperando {args.prefijo}_trace.csv… (lanza la simulación)")
    ttk.Label(marco, textvariable=estado, font=("Segoe UI", 11, "bold")).pack(anchor="w")
    lienzo = tk.Canvas(marco, height=200, background="white", highlightthickness=1)
    lienzo.pack(fill="x", pady=8)
    ttk.Label(marco, text="Historial (una fila por consulta a la placa; act = ejecuciones en la ventana)",
              font=("Segoe UI", 10)).pack(anchor="w")
    historial = tk.Text(marco, height=14, font=("Consolas", 10))
    historial.pack(fill="both", expand=True)
    ttk.Label(marco, text="Eventos crudos de la última consulta (tarea, inicio µs, duración µs)",
              font=("Segoe UI", 10)).pack(anchor="w", pady=(8, 0))
    eventos = tk.Text(marco, height=8, font=("Consolas", 9))
    eventos.pack(fill="x")
    historial.insert("end", f"{'t_sim':>8} {'act U/N/S':>12} {'CPU U/N/S %':>20} {'infer us':>9} "
                            f"{'max':>6} {'heap':>6} {'perd':>4}\n")
    pendientes = {}  # (t_sim, query_seq) -> eventos de esa consulta
    en_espera = []  # filas rtos cuya traza aún no llegó

    def dibujar(lista, ahora):
        lienzo.delete("all")
        izq, der = 120, lienzo.winfo_width() - 20
        primero = min(e["start_us"] for e in lista)
        ventana = max(1, (ahora - primero) % MODULO)
        for i, nombre in enumerate(TAREAS):
            y = 30 + i * 50
            lienzo.create_text(izq - 8, y, text=nombre, anchor="e")
            lienzo.create_line(izq, y + 14, der, y + 14, fill="#e0e5e8")
        for e in lista:
            x0 = izq + ((e["start_us"] - primero) % MODULO) / ventana * (der - izq)
            x1 = x0 + e["dur_us"] / ventana * (der - izq)
            y = 30 + e["task"] * 50
            lienzo.create_rectangle(x0, y - 10, max(x0 + 2, x1), y + 10, fill=COLORES[e["task"]], outline="")
        lienzo.create_text(der, 185, anchor="e", text=f"ventana {ventana / 1000:.1f} ms antes de la consulta")

    def actualizar():
        for fila in traza.nuevas():
            clave = (fila["t_sim"], fila["query_seq"])
            pendientes.setdefault(clave, {"now": int(fila["now_us"]), "ev": []})["ev"].append(
                {"task": int(fila["task"]), "start_us": int(fila["start_us"]), "dur_us": int(fila["dur_us"])})
        en_espera.extend((fila, 0) for fila in rtos.nuevas())
        listas = []
        for fila, vueltas in en_espera:
            # Su traza puede llegar un ciclo después (se vacían por separado): esperar hasta ~1 s.
            if any(k[0] == fila["t"] for k in pendientes) or vueltas >= 4:
                listas.append(fila)
        en_espera[:] = [(f, v + 1) for f, v in en_espera if f not in listas]
        for fila in listas:
            # La fila rtos se escribe junto con su traza: la consulta más reciente pendiente es la suya.
            clave = max((k for k in pendientes if k[0] == fila["t"]), default=None, key=lambda k: int(k[1]))
            act = [0, 0, 0]
            if clave:
                datos = pendientes.pop(clave)
                for e in datos["ev"]:
                    act[e["task"]] += 1
                dibujar(datos["ev"], datos["now"])
                eventos.delete("1.0", "end")
                eventos.insert("end", "\n".join(f"{TAREAS[e['task']]:<13} {e['start_us']:>11} {e['dur_us']:>6}"
                                                for e in datos["ev"][-60:]))
            cpu = "/".join(f"{float(fila[f'{n}_cpu_pct']):.1f}" for n in TAREAS)
            historial.insert("end", f"{float(fila['t']):8.2f} {'/'.join(map(str, act)):>12} {cpu:>20} "
                                    f"{fila['infer_last_us']:>9} {fila['infer_max_us']:>6} "
                                    f"{fila['free_heap_bytes']:>6} {fila['dropped_frames']:>4}\n")
            historial.see("end")
            estado.set(f"En vivo · t_sim {float(fila['t']):.1f} s · placa activa {int(fila['uptime_ms']) / 1000:.1f} s")
        while len(pendientes) > 20:  # no crecer sin límite si faltara el CSV rtos
            pendientes.pop(next(iter(pendientes)))
        root.after(250, actualizar)

    actualizar()
    root.mainloop()


if __name__ == "__main__":
    main()
