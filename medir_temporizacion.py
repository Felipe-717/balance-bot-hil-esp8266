"""Mide en la placa el periodo de muestreo y la latencia ISR -> tarea (comando L del firmware).

Envía tramas S a un periodo fijo (como el lazo HIL) y cada segundo pide L. Los tiempos
los toma la ESP8266 con system_get_time() (us): la ISR de UART marca el '\\n' y uart_rx
calcula la diferencia al sacarlo de la cola; tinyml_infer mide el tiempo entre tramas.
Uso (Webots cerrado, COM5 libre):
  .\\.conda\\python.exe medir_temporizacion.py --periodo-ms 20 --segundos 30
"""
import argparse
import csv
import math
import statistics
import time

import serial

from diagnostico_rtos import request_timing
from robot import HILLink


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", default="COM5")
    parser.add_argument("--periodo-ms", type=float, default=20.0)
    parser.add_argument("--segundos", type=float, default=30.0)
    parser.add_argument("--csv", default="temporizacion_placa.csv")
    args = parser.parse_args()
    if args.periodo_ms <= 0 or args.segundos <= 0:
        parser.error("periodo y duración deben ser positivos")

    with serial.Serial(args.port, baudrate=115200, timeout=0.5, write_timeout=0.5) as port:
        time.sleep(1.5)  # la placa se reinicia al abrir el puerto
        port.reset_input_buffer()
        link = HILLink(args.port, timeout=0.5, serial_port=port)
        link.select_model("3D")
        request_timing(port, 1, 1.0)  # descarta la ventana previa
        filas, rtt, consulta = [], [], 1
        periodo = args.periodo_ms / 1000
        inicio = proximo = time.perf_counter()
        siguiente_l = inicio + 1.0
        while time.perf_counter() - inicio < args.segundos:
            k = len(rtt)
            estado = [0.0, 0.0, 0.05 * math.sin(0.05 * k), 0.1 * math.cos(0.05 * k)]
            rtt.append(link.command(estado)[2])
            if time.perf_counter() >= siguiente_l:
                consulta += 1
                t = request_timing(port, consulta, 1.0)
                filas.append(dict(t_s=round(time.perf_counter() - inicio, 3), **t))
                siguiente_l += 1.0
            proximo += periodo
            espera = proximo - time.perf_counter()
            if espera > 0:
                time.sleep(espera)
            else:
                proximo = time.perf_counter()  # atrasado: no acumular deuda

    with open(args.csv, "w", newline="", encoding="utf-8") as archivo:
        escritor = csv.DictWriter(archivo, fieldnames=list(filas[0]))
        escritor.writeheader()
        escritor.writerows(filas)

    n_isr = sum(f["isr_count"] for f in filas)
    n_per = sum(f["period_count"] for f in filas)
    assert n_isr > 0 and n_per > 0, "la placa no informó muestras"
    print(f"Tramas enviadas: {len(rtt)}  ventanas L: {len(filas)}  -> {args.csv}")
    print(f"Latencia ISR->uart_rx: media {sum(f['isr_sum_us'] for f in filas) / n_isr:.1f} us, "
          f"máx {max(f['isr_max_us'] for f in filas)} us ({n_isr} líneas)")
    print(f"Periodo de muestreo en la placa (objetivo {args.periodo_ms:.1f} ms): "
          f"media {sum(f['period_sum_us'] for f in filas) / n_per / 1000:.3f} ms, "
          f"mín {min(f['period_min_us'] for f in filas if f['period_count']) / 1000:.3f} ms, "
          f"máx {max(f['period_max_us'] for f in filas) / 1000:.3f} ms")
    rtt.sort()
    print(f"Ida y vuelta en el PC: mediana {statistics.median(rtt):.2f} ms, "
          f"p99 {rtt[int(0.99 * (len(rtt) - 1))]:.2f} ms, máx {rtt[-1]:.2f} ms")


if __name__ == "__main__":
    main()
