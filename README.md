# Robot autoequilibrado en Webots con lazo cerrado en ESP8266 (FreeRTOS + TinyML, HIL)

Simulación 3D de un robot de dos ruedas que se equilibra con una red neuronal pequeña (4-16-1, ReLU) ejecutada en una NodeMCU ESP8266 real. Webots simula la física y los sensores; en cada paso de control envía el estado por UART a la placa y aplica la fuerza que esta devuelve. Es una prueba hardware-in-the-loop (HIL): el lazo de control se cierra a través del microcontrolador, no en el PC.

La red imita a un LQR calculado a partir de la identificación del robot en Webots. Su inferencia corre dentro de un firmware FreeRTOS de tres tareas, y el repositorio incluye herramientas para medir latencias, ver el scheduler en vivo y comprobar que la placa ejecuta la red y no el LQR.

El robot es un modelo académico con parámetros supuestos. No está validado contra un robot físico y no se garantiza estabilidad fuera de los casos probados.

![Webots con el panel FreeRTOS superpuesto](docs/img/webots_teclado_overlay.png)

## Arquitectura

```text
Webots (balance_controller.py)                    NodeMCU ESP8266 (FreeRTOS)
 sensores imu/gyro/gps/encoders                    
 estado (x, v, theta, omega)  --- S,seq,... --->   ISR UART0 --> rxQueue (256 B)
                                  115200 8N1                          |
                                                                      v
                                                     uart_rx (P4): arma la línea, valida
                                                                      |
                                                              frameQueue (4 tramas)
                                                                      v
 fuerza (N) -> torque de ruedas  <-- A,seq,F,0 ---  tinyml_infer (P3): red 4-16-1, responde
                                                    safety_watch (P5): vencimiento de 100 ms
                                                    txMutex: una línea completa por vez en UART0
```

- **ISR de UART0**: lee bytes y los pasa a una cola FreeRTOS de 256 bytes.
- **`uart_rx` (prioridad 4, pila 2048 palabras)**: arma líneas, procesa los comandos de diagnóstico y encola las tramas `S` válidas en una cola de profundidad 4. Si la cola está llena descarta la muestra, incrementa `dropped_frames` y responde `A,seq,0.000000,3`.
- **`tinyml_infer` (prioridad 3, pila 1024)**: toma la trama, ejecuta el modelo activo (2D o 3D) y responde la fuerza, limitada a ±10 N.
- **`safety_watch` (prioridad 5, pila 512)**: comprueba el vencimiento de 100 ms y espera 10 ms por ciclo.
- **Mutex de transmisión**: protege cada línea completa enviada por UART0 para que las respuestas de las tareas no se mezclen. El firmware no escribe logs en UART0.

Si la placa no responde en 200 ms (configurable), el controlador de Webots pone los motores en cero y pausa la simulación.

La red se entrena en el PC por imitación del LQR (`webots/entrenar_tinyml_3d.py`) y sus pesos se exportan como constantes C (`webots/modelo_tinyml_3d.h`). El firmware no contiene la matriz K del LQR.

## Estructura de carpetas

```text
firmware/                    Proyecto PlatformIO (ESP8266 RTOS SDK 1.5.0-beta.5)
  platformio.ini               entornos nodemcuv2 (solo 2D) y nodemcuv2_3d_experimental
  src/main.cpp                 ISR, tareas, colas, mutex y protocolo
  src/model_selection.h        selección de modelo 2D/3D
  src/tinyml_3d.cpp            incluye los pesos 3D
  tests/                       prueba de la selección de modelo
  check_tinyml_3d.py           verificación previa a la compilación
tinyml.c, modelo_tinyml.h      inferencia en C y pesos del modelo 2D
webots/
  controllers/balance_controller/   controlador Webots (HIL, overlay, demos, modo realista) y sus pruebas
  worlds/                           mundos .wbt y textura del suelo
  modelo_tinyml_3d.h/.npz           pesos de la red 3D (C y NumPy)
  lqr_webots*.json                  ganancias LQR identificadas y su validación
  entrenar_tinyml_3d.py, ajustar_lqr.py, validar_*.py, analizar_*.py   entrenamiento, identificación y análisis
  demo_*.csv                        corridas de ejemplo (demo corta, demo larga y HIL 3D)
robot.py                     simulador 2D, LQR, red en Python y enlace HIL (HILLink)
diagnostico_rtos.py          cliente de los comandos D, G y L
medir_temporizacion.py       medición de latencia ISR -> tarea y periodo de inferencia
verificar_placa_3d.py        compara la inferencia de la placa con Python
verificar_antitrampa.py      comprueba que la placa ejecuta la red y no el LQR
traza_en_vivo.py, vista_rtos.py, reporte_rtos.py   scheduler en vivo y reportes HTML
test_*.py                    pruebas sin hardware
GUIA_SIMULACION.md           guía paso a paso de la simulación con la placa
EVIDENCIA_RED_EN_PLACA.md    evidencia de que la red corre en la ESP8266
docs/img/                    capturas
```

## Requisitos

- Webots R2025a.
- PlatformIO (`pio`) con la plataforma `espressif8266` y el framework `esp8266-rtos-sdk`.
- Python 3.11 o superior con `numpy`, `scipy`, `scikit-learn` y `pyserial` (receta en `environment.yml`). El controlador de Webots usa el Python que Webots tenga configurado; necesita `numpy` y `pyserial`.
- Una NodeMCU ESP8266 por USB. Los mundos usan `COM5`; si la placa aparece en otro puerto, cambia `"COM5"` en `controllerArgs` del `.wbt`.
- Solo una aplicación puede abrir el puerto serie a la vez: cierra monitores serie, `vista_rtos.py` y otras instancias de Webots antes de simular.

Los comandos de esta guía asumen PowerShell en la raíz del repositorio. Los ejemplos usan `.\.conda\python.exe`; reemplázalo por tu intérprete de Python. Las rutas a `webots.exe` son las de una instalación local de Webots; ajústalas a la tuya.

```powershell
conda env create --prefix .\.conda --file environment.yml
```

## Compilar y flashear el firmware

```powershell
pio run -d firmware -e nodemcuv2_3d_experimental
pio run -d firmware -e nodemcuv2_3d_experimental -t upload --upload-port COM5
```

El entorno `nodemcuv2_3d_experimental` incluye los modelos 2D y 3D y arranca con el 2D; el simulador pide el 3D con el comando `M`. El entorno `nodemcuv2` compila solo el 2D. El SDK es la API RTOS antigua (`user_init()` y UART por registros e ISR).

Comprobación de que la placa responde y de que corren las tres tareas:

```powershell
.\.conda\python.exe diagnostico_rtos.py --port COM5
```

Debe listar `uart_rx`, `tinyml_infer` y `safety_watch`.

## Ejecutar la simulación

Con la placa cargada y el puerto libre, abre un mundo en Webots:

```powershell
webots .\webots\worlds\balance_bot_interactive_esp8266_3d.wbt
```

| Qué se ve | Mundo | Duración |
|---|---|---|
| Manejo con teclado (W/A/S/D o flechas, espacio detiene) | `balance_bot_interactive_esp8266_3d.wbt` | libre |
| Demo corta: avanzar, girar 90° a cada lado, retroceder | `balance_bot_demo_rtos_esp8266.wbt` | 38 s |
| Recorrido largo: 7 m, giros de 180° y 360°, arco | `balance_bot_demo_largo_esp8266.wbt` | 48 s |
| Recorrido largo con ruido, retardo, zona muerta y empujes | `balance_bot_demo_largo_realista_esp8266.wbt` | 48 s |
| Recorrido largo realista sin placa (red en el PC) | `balance_bot_demo_largo_realista_nn3d.wbt` | 48 s |

Haz clic una vez en la vista 3D para que reciba el teclado. Si la simulación aparece en pausa, pulsa Play. El overlay de la vista 3D muestra por tarea estado, prioridad, pila libre, activaciones y porcentaje de CPU, una línea de tiempo (`U` = uart_rx, `N` = tinyml_infer, `S` = safety_watch), el tiempo de inferencia y la latencia de ida y vuelta.

### Trazas en vivo

En otra terminal, con la simulación en marcha (no abre `COM5`, lee los CSV que escribe Webots):

```powershell
.\.conda\python.exe traza_en_vivo.py
.\.conda\python.exe traza_en_vivo.py --prefijo webots/demo_rtos_esp8266
.\.conda\python.exe traza_en_vivo.py --prefijo webots/demo_largo_esp8266
```

Muestra cada 0,5 s el Gantt real de las tres tareas, un historial por consulta y los eventos crudos.

### Sin Webots

```powershell
.\.conda\python.exe vista_rtos.py --port COM5          # tabla de tareas y Gantt de la placa
.\.conda\python.exe verificar_placa_3d.py --port COM5  # placa frente a Python
.\.conda\python.exe verificar_antitrampa.py            # la placa ejecuta la red, no el LQR
.\.conda\python.exe medir_temporizacion.py --periodo-ms 20 --segundos 30
.\.conda\python.exe reporte_rtos.py                    # reporte HTML del scheduler
.\.conda\python.exe webots\analizar_demo_hil_3d.py webots\demo_largo_esp8266.csv --max-pitch-deg 12
```

Pruebas que no necesitan hardware:

```powershell
python -m unittest test_hil test_hil_worker test_reporte_rtos test_diagnostico_rtos test_fisica
python -m unittest discover -s webots -p "test_*.py"
python -m unittest discover -s webots/controllers/balance_controller -p "test_*.py"
```

Más detalle y solución de problemas en [GUIA_SIMULACION.md](GUIA_SIMULACION.md), [webots/README.md](webots/README.md) y [firmware/README.md](firmware/README.md).

## Protocolo serie

UART0 a 115200 baudios, 8N1, una línea de texto terminada en `\n` por mensaje. Cada petición lleva un número de secuencia `seq` que la respuesta repite.

| Petición | Respuesta | Uso |
|---|---|---|
| `S,seq,x_m,v_mps,theta_rad,omega_rps` | `A,seq,force_N,status` | Muestra de control. `status=0` es válida, `3` indica cola llena o trama inválida. Fuerza limitada a ±10 N. |
| `M,seq,2D` o `M,seq,3D` | `R,seq,modelo_activo,status,etapa` | Selecciona el modelo. `status=3` indica que 3D no está incluido. |
| `D,seq` | `T,seq,uptime_ms,heap_libre,tareas,t0,t1,t2,infer_ult_us,infer_max_us,descartadas` | Diagnóstico. Cada tarea llega como `nombre:estado:pila_libre:contador:prioridad`. |
| `G,seq` | `G,seq,now_us,n,tarea:inicio_us:duracion_us;...` | Traza: hasta 48 de los 64 eventos más recientes. |
| `L,seq` | `L,seq,n_isr,isr_ult_us,isr_max_us,isr_suma_us,n_periodo,periodo_min_us,periodo_max_us,periodo_suma_us` | Temporización medida en la placa desde el `L` anterior; los acumulados se reinician al responder. |

El estado `R`/`B` de cada tarea en `D` es autoinformado por la tarea, no una consulta al kernel. Los tiempos de `G` y `L` salen de `system_get_time()` (32 bits, se desbordan) y la duración incluye espera e interrupciones.

## Resultados medidos

Mediciones con la placa real y el lazo a 20 ms (`medir_temporizacion.py`, 29 ventanas de 1 s, datos en `temporizacion_placa.csv`):

| Magnitud | Valor |
|---|---|
| Latencia ISR -> `uart_rx`, media | 40.2 us |
| Latencia ISR -> `uart_rx`, máxima | 2385 us |
| Periodo de inferencia (`tinyml_infer`), media | 20.002 ms |

Verificación de que la placa ejecuta la red (`verificar_antitrampa.py`, 40 estados fuera del rango de entrenamiento, ver [EVIDENCIA_RED_EN_PLACA.md](EVIDENCIA_RED_EN_PLACA.md)):

| Comparación | Resultado |
|---|---|
| Placa frente a la red 3D en Python | error máximo <= 2.51e-06 N (redondeo de float32) |
| Placa frente al LQR | diferencia de 1.41 a 2.45 N |
| Modelo 2D frente al 3D en la misma placa | diferencia media de 3.41 N |

Los tiempos medidos no garantizan una frecuencia en tiempo real: la cadencia del lazo depende del PC, del cable USB y del puerto serie.

## Capturas

Panel de diagnóstico FreeRTOS con datos reales de la placa: prioridad, pila libre, contadores, inferencia y Gantt de las tres tareas.

![Panel FreeRTOS con Gantt](docs/img/panel_rtos_gantt.png)

Giro a la derecha con el overlay del scheduler en la vista 3D.

![Giro a la derecha en Webots](docs/img/giro_derecha.jpg)

Modelo del robot en Webots (cuerpo rígido con dos ruedas).

![Robot en Webots](docs/img/robot_webots.jpg)

## Qué no incluye este repositorio

El informe del curso, los binarios del firmware y la copia de la memoria de la placa, los entornos de Python y de PlatformIO, y las capturas y CSV grandes de las corridas. Los CSV de `webots/` y de la raíz que sí se incluyen son ejemplos pequeños que usan la guía, las pruebas y los scripts de análisis.
