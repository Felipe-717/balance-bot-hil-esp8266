# Evidencia: la red neuronal corre en la ESP8266

## 1. Entrenamiento (en el PC, una sola vez)

- [webots/entrenar_tinyml_3d.py](webots/entrenar_tinyml_3d.py) entrena una red 4-16-1 (ReLU) por imitación del LQR de Webots (`webots/lqr_webots.json`).
- Entradas: error de posición, velocidad, inclinación y velocidad angular. Salida: fuerza en N, limitada a ±10 N.
- Antes de exportar, la red se valida en lazo cerrado frente al LQR (`run_closed_loop`, `closed_loop_eval`).
- El script exporta los pesos como constantes C en [webots/modelo_tinyml_3d.h](webots/modelo_tinyml_3d.h) (`W1[4][16]`, `B1[16]`, `W2[16]`, `B2`, `SCALE[4]`).

## 2. Código que se compila dentro del firmware

| Qué | Dónde |
| --- | --- |
| Inferencia en C puro: 64 MAC + ReLU + 16 MAC | [tinyml.c:11](tinyml.c:11) |
| Los pesos 3D se incluyen como `W1_3D`, `B1_3D`, etc. | [firmware/src/tinyml_3d.cpp](firmware/src/tinyml_3d.cpp) |
| Las tareas FreeRTOS se crean en `main.cpp` | [firmware/src/main.cpp:355](firmware/src/main.cpp:355) |
| `uart_rx` recibe la trama del simulador | [firmware/src/main.cpp:235](firmware/src/main.cpp:235) |
| `tinyml_infer` llama a `tinyml_predict_3d` y cronometra la inferencia | [firmware/src/main.cpp:282](firmware/src/main.cpp:282) |
| Selección del modelo (comando `M`) | [firmware/src/main.cpp:196](firmware/src/main.cpp:196) |

Las tareas se crean así:

- `uart_rx` con prioridad 4;
- `tinyml_infer` con prioridad 3;
- `safety_watch` con prioridad 5.

## 3. Los pesos están en el binario flasheado

Símbolos del ELF que se flashea, obtenidos con `xtensa-esp-elf-gcc-nm -S -C firmware/.pio/build/nodemcuv2_3d_experimental/firmware.elf`:

```
4024aa20 000000c5 T tinyml_predict_3d(float const*)   <- código en la flash (IROM)
3ffe8c14 00000100 r W1_3D      <- 64 floats = 256 B en la RAM de la placa
3ffe8bd4 00000040 r B1_3D      <- 16 floats
3ffe8b94 00000040 r W2_3D      <- 16 floats
3ffe8d14 00000010 r SCALE_3D   <- 4 floats
```

El firmware no contiene la matriz K del LQR.

## 4. Prueba anti-trampa con la placa conectada

[verificar_antitrampa.py](verificar_antitrampa.py) busca 40 estados fuera del rango de entrenamiento, donde la red y el LQR dan fuerzas distintas. Luego le pide la fuerza a la placa por COM5. Con Webots cerrado se ejecuta así:

```powershell
.\.conda\python.exe verificar_antitrampa.py
```

| Comparación | Resultado medido |
| --- | --- |
| Placa frente a la red 3D | error máximo 2.5e-06 N (redondeo de float32) |
| Placa frente al LQR | diferencia de 1.41 a 2.45 N |
| Modelo 2D frente al 3D en la misma placa | diferencia media de 3.41 N |

La placa reproduce la red bit a bit y no el LQR. Además, cambia de respuesta según el modelo que tenga cargado. Por eso la fuerza que mueve el robot sale de la red que se ejecuta en la ESP8266.

## 5. Trazas del scheduler (historial)

- **Informes HTML:** `reporte_rtos.py` los genera a partir de los CSV de `webots/` (demo de 38 s y demo larga). Incluyen el Gantt por tarea, el porcentaje de CPU, la latencia de inferencia y el heap a lo largo de toda la corrida.
- **CSV crudos:** `webots/demo_*_trace.csv`, con una fila por ejecución de tarea y las columnas `t_sim`, `task`, `start_us` y `dur_us`.
- **Mundo interactivo:** ahora también guarda su historial en `webots/interactivo_esp8266_trace.csv`. Para generar su informe:

```powershell
.\.conda\python.exe reporte_rtos.py --rtos-csv webots/interactivo_esp8266_rtos.csv --trace-csv webots/interactivo_esp8266_trace.csv --demo-csv webots/interactivo_esp8266.csv --salida reporte_rtos_interactivo.html
```

### Por qué el panel mostraba siempre «bloqueada»

El estado de cada tarea es una foto del instante de la consulta. Quien responde esa consulta es `uart_rx`, así que en la foto siempre aparece ejecutando y las otras dos esperando: `tinyml_infer` espera su cola y `safety_watch` su `vTaskDelay`.

La barra `[NSN.SNS...]` sí muestra que las tres tareas se alternan. Ahora el panel indica, para cada tarea, cuántas veces se activó (`act`) y su porcentaje de CPU en esa ventana. La foto queda aparte, en la línea «Estado al consultar».
