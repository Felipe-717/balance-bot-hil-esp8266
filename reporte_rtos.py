"""Genera un informe HTML autocontenido de capturas FreeRTOS."""
import argparse
import csv
import html
import math
import statistics
from collections import defaultdict
from datetime import datetime
from pathlib import Path

TAREAS = (("uart_rx", 4, "Recibe bytes y procesa tramas", "#2468a2"),
          ("tinyml_infer", 3, "Ejecuta el modelo y responde", "#b04b28"),
          ("safety_watch", 5, "Supervisa el vencimiento", "#39774b"))
MODULO = 2**32


def leer_csv(ruta, obligatorio=True):
    ruta = Path(ruta)
    if not ruta.exists() and not obligatorio:
        return []
    with ruta.open(encoding="utf-8-sig", newline="") as archivo:
        return list(csv.DictReader(archivo))


def numero(valor):
    resultado = float(valor)
    if not math.isfinite(resultado):
        raise ValueError("El CSV contiene un número no finito")
    return resultado


def consultas_de_traza(filas):
    consultas = defaultdict(list)
    for fila in filas:
        tarea = int(fila["task"])
        inicio, ahora, duracion = (int(fila[c]) for c in ("start_us", "now_us", "dur_us"))
        if tarea not in range(3) or not all(0 <= v < MODULO for v in (inicio, ahora, duracion)):
            raise ValueError("Evento de traza fuera de rango")
        clave = (fila["t_sim"], fila["query_seq"], ahora)
        consultas[clave].append(dict(task=tarea, start_us=inicio, dur_us=duracion,
                                     edad=(ahora - inicio) % MODULO))
    return consultas


def periodos(consultas, tarea):
    # Las consultas pueden repetir eventos; cada pareja de inicios se cuenta una sola vez.
    parejas = set()
    for eventos in consultas.values():
        ordenados = sorted((e for e in eventos if e["task"] == tarea),
                           key=lambda e: e["edad"], reverse=True)
        for anterior, siguiente in zip(ordenados, ordenados[1:]):
            diferencia = anterior["edad"] - siguiente["edad"]
            if diferencia > 0:
                parejas.add((anterior["start_us"], siguiente["start_us"], diferencia))
    valores = [p[2] / 1000 for p in parejas]
    return (statistics.mean(valores), statistics.pstdev(valores), len(valores)) if valores else None


def grafica(titulo, filas, tiempo, series, unidad):
    datos = [(numero(f[tiempo]), [numero(f[c]) for c, _, _ in series]) for f in filas]
    if not datos:
        return f"<p>Sin datos para {html.escape(titulo)}.</p>"
    xs = [p[0] for p in datos]
    ys = [y for _, valores in datos for y in valores]
    xmin, xmax, ymin, ymax = min(xs), max(xs), min(ys), max(ys)
    if xmax == xmin:
        xmax = xmin + 1
    if ymax == ymin:
        margen = max(abs(ymin) * 0.05, 1)
        ymin, ymax = ymin - margen, ymax + margen
    partes = [f'<h3>{html.escape(titulo)}</h3><p>Eje horizontal: tiempo simulado (s). Eje vertical: {html.escape(unidad)}.</p>',
              f'<svg viewBox="0 0 900 250" role="img" aria-label="{html.escape(titulo, quote=True)}">',
              '<path d="M75 15 V205 H880" fill="none" stroke="#555"/>']
    for i in range(5):
        x, y = 75 + i * 805 / 4, 205 - i * 190 / 4
        partes.append(f'<text x="{x:.1f}" y="225" text-anchor="middle">{xmin + i * (xmax-xmin)/4:.2f}</text>')
        partes.append(f'<text x="68" y="{y+4:.1f}" text-anchor="end">{ymin + i * (ymax-ymin)/4:.2f}</text>')
    for indice, (_, nombre, color) in enumerate(series):
        puntos = " ".join(f"{75+(x-xmin)/(xmax-xmin)*805:.2f},{205-(v[indice]-ymin)/(ymax-ymin)*190:.2f}" for x, v in datos)
        partes.append(f'<polyline points="{puntos}" fill="none" stroke="{color}" stroke-width="2"/>')
        partes.append(f'<text x="{90 + indice*250}" y="245" fill="{color}">{html.escape(nombre)}</text>')
    return "".join(partes) + '</svg>'


def gantt(clave, eventos):
    edad_max = max(e["edad"] for e in eventos)
    fin = max(edad_max - e["edad"] + e["dur_us"] for e in eventos)
    escala = 700 / max(fin, 1)
    partes = [f'<h3>Consulta {html.escape(str(clave[1]))} (t = {html.escape(str(clave[0]))} s)</h3>',
              '<svg viewBox="0 0 900 205" role="img" aria-label="Eventos por tarea en la consulta G">']
    for tarea, (nombre, _, _, color) in enumerate(TAREAS):
        y = 25 + tarea * 45
        partes.append(f'<text x="155" y="{y+15}" text-anchor="end">{nombre}</text>')
        for evento in eventos:
            if evento["task"] == tarea:
                x = 165 + (edad_max - evento["edad"]) * escala
                ancho = max(2, evento["dur_us"] * escala)
                partes.append(f'<rect x="{x:.2f}" y="{y}" width="{ancho:.2f}" height="22" fill="{color}"><title>{nombre}: {evento["dur_us"]} µs</title></rect>')
    partes.append('<path d="M165 165 H865" stroke="#555"/>')
    for i in range(5):
        partes.append(f'<text x="{165+i*175}" y="184" text-anchor="middle">{fin*i/4000:.2f}</text>')
    partes.append('</svg><p>Tiempo relativo al primer inicio de la ventana (ms). Colores: ' +
                  ', '.join(f'<span style="color:{t[3]}">{t[0]}</span>' for t in TAREAS) + '.</p>')
    return "".join(partes)


def generar(rtos, traza, demo, rutas):
    if not rtos:
        raise ValueError("El CSV RTOS no contiene muestras")
    consultas = consultas_de_traza(traza)
    origen = []
    for nombre, ruta, filas in zip(("Diagnóstico RTOS", "Traza G", "Demostración"), rutas, (rtos, traza, demo)):
        origen.append(f'<li>{nombre}: <code>{html.escape(str(ruta))}</code>, {len(filas)} muestras' +
                      (' (sin traza)' if nombre == 'Traza G' and not filas else '') + '.</li>')
    partes = ['<!DOCTYPE html><html lang="es"><head><meta charset="utf-8"><title>Reporte del scheduler FreeRTOS</title>',
              '<style>body{font:15px/1.5 system-ui,sans-serif;color:#20272b;max-width:1000px;margin:2rem auto;padding:0 1.5rem}h1,h2,h3{line-height:1.2}h2{border-bottom:1px solid #aeb7bb;padding-bottom:.3em;margin-top:2em}table{border-collapse:collapse;width:100%;font-size:.92em}th,td{border:1px solid #b8c0c4;padding:.4em;text-align:left}th{background:#edf1f2}svg{width:100%;height:auto}svg text{font:12px system-ui,sans-serif}code{overflow-wrap:anywhere}details{margin:1em 0}@media print{body{margin:0;max-width:none}svg{break-inside:avoid}h2,h3{break-after:avoid}}</style></head><body>',
              '<h1>Reporte del scheduler FreeRTOS</h1>',
              f'<p>Generado: {datetime.now():%Y-%m-%d %H:%M:%S}.</p><h2>Origen de los datos</h2><ul>{"".join(origen)}</ul>',
              '<p>estado R/B autoinformado por cada tarea; la duración de evento es tiempo transcurrido y puede incluir preempción. Los eventos no representan tiempo exclusivo de CPU.</p>',
              '<h2>Tareas</h2><table><thead><tr><th>Nombre</th><th>Prioridad</th><th>Función</th><th>Pila libre mínima (palabras)</th><th>Contador final</th><th>CPU media (%)</th><th>CPU máxima (%)</th></tr></thead><tbody>']
    for nombre, prioridad, funcion, _ in TAREAS:
        cpu = [numero(f[nombre + '_cpu_pct']) for f in rtos]
        pila = min(int(f[nombre + '_stack_free_words']) for f in rtos)
        partes.append(f'<tr><td>{nombre}</td><td>{prioridad}</td><td>{funcion}</td><td>{pila}</td><td>{int(rtos[-1][nombre+"_count"])}</td><td>{statistics.mean(cpu):.2f}</td><td>{max(cpu):.2f}</td></tr>')
    partes.append('</tbody></table><h2>Eventos de la traza G</h2>')
    if consultas:
        orden = sorted(consultas, key=lambda k: sum(e['task'] == 1 for e in consultas[k]), reverse=True)
        partes.append(gantt(orden[0], consultas[orden[0]]))
        for clave in orden[1:5]:
            partes.append('<details><summary>Otra consulta G</summary>' + gantt(clave, consultas[clave]) + '</details>')
    else:
        partes.append('<p>sin traza: no hay eventos G disponibles.</p>')
    partes.append('<h2>Series temporales</h2>')
    partes.append(grafica('Uso de CPU por tarea', rtos, 't', [(n+'_cpu_pct', n, c) for n, _, _, c in TAREAS], '%'))
    partes.append(grafica('Duración de inferencia', rtos, 't', [('infer_last_us', 'última', '#2468a2'), ('infer_max_us', 'Máxima acumulada', '#b04b28')], 'µs'))
    partes.append(grafica('Heap libre', rtos, 't', [('free_heap_bytes', 'Heap libre', '#39774b')], 'bytes'))
    partes.append(grafica('Inferencias acumuladas', rtos, 't', [('tinyml_infer_count', 'Inferencias', '#b04b28')], 'inferencias'))
    if demo and 't' in demo[0] and 'theta' in demo[0]:
        partes.append(grafica('Inclinación', demo, 't', [('theta', 'Inclinación', '#2468a2')], 'rad'))
        fuerza = next((c for c in ('force_N', 'force', 'fuerza', 'command', 'comando') if c in demo[0]), None)
        if fuerza:
            partes.append(grafica('Fuerza o comando', demo, 't', [(fuerza, fuerza, '#b04b28')], fuerza))
        else:
            partes.append('<p>El CSV de demostración no contiene una columna de fuerza o comando reconocida.</p>')
    else:
        partes.append('<p>Sin datos de inclinación de la demostración.</p>')
    ultimas = [numero(f['infer_last_us']) for f in rtos]
    partes.append(f'<h2>Resumen numérico</h2><ul><li>Inferencias acumuladas al final: {int(rtos[-1]["tinyml_infer_count"])}.</li><li>Tramas descartadas al final: {int(rtos[-1]["dropped_frames"])}.</li><li>Inferencia: media de las últimas duraciones muestreadas {statistics.mean(ultimas):.2f} µs; máximo acumulado observado {max(numero(f["infer_max_us"]) for f in rtos):.0f} µs.</li>')
    for tarea in (2, 1):
        resultado = periodos(consultas, tarea)
        texto = (f'{resultado[0]:.3f} ms; jitter (desviación estándar poblacional): {resultado[1]:.3f} ms; {resultado[2]} intervalos' if resultado else 'no disponible: sin intervalos de traza')
        partes.append(f'<li>Período observado de {TAREAS[tarea][0]}: {texto}.</li>')
    partes.append('</ul><p>Los períodos usan inicios consecutivos dentro de cada consulta; se eliminan parejas repetidas entre ventanas. La media de duración utiliza muestras de la última inferencia, no todas las inferencias.</p></body></html>')
    return ''.join(partes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--rtos-csv', default='webots/demo_rtos_esp8266_rtos.csv')
    parser.add_argument('--trace-csv', default='webots/demo_rtos_esp8266_trace.csv')
    parser.add_argument('--demo-csv', default='webots/demo_rtos_esp8266.csv')
    parser.add_argument('--salida', default='reporte_rtos.html')
    args = parser.parse_args()
    rutas = (args.rtos_csv, args.trace_csv, args.demo_csv)
    contenido = generar(leer_csv(rutas[0]), leer_csv(rutas[1], False), leer_csv(rutas[2], False), rutas)
    Path(args.salida).write_text(contenido, encoding='utf-8')
    print(f'Reporte generado: {args.salida}')


if __name__ == '__main__':
    main()
