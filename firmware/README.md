# Firmware NodeMCU ESP8266

Firmware en C++ para el entorno HIL. Usa PlatformIO con `framework = esp8266-rtos-sdk` y el paquete disponible `framework-esp8266-rtos-sdk@1.5.0-beta.5`; esta versión es la API RTOS antigua, con entrada `user_init()` y UART por registros/ISR, no la API moderna `app_main()`/`driver/uart.h`.

Desde PowerShell, en la carpeta raíz del proyecto:

```powershell
$env:PLATFORMIO_CORE_DIR = "$PWD\.pio-home"
pio run -d firmware -e nodemcuv2_3d_experimental
```

El build requiere que Windows pueda ejecutar el toolchain Xtensa. En este equipo se ejecutó con elevación por la restricción del sandbox. Para volver a cargar el firmware dual: `pio run -d firmware -e nodemcuv2_3d_experimental -t upload --upload-port COM5`. El entorno `nodemcuv2` compila solamente el modelo 2D.

## Selección de modelo

El firmware dual arranca con el modelo 2D. El computador solicita `M,<seq>,2D` o `M,<seq>,3D` y comprueba la respuesta `R,<seq>,<modelo_activo>,<status>,<etapa>`. El estado `0` confirma la selección; `3` indica que 3D no está incluido y conserva el modelo activo. La etapa de 3D se identifica como `experimental`. El modelo 2D anterior sigue disponible y cada simulador solicita explícitamente el suyo.

## Protocolo serial

Configuración UART0: 115200 baudios, 8N1. El computador manda una línea por ciclo:

```text
S,<seq>,<x_m>,<v_mps>,<theta_rad>,<omega_rps>\n
```

El ESP8266 contesta:

```text
A,<seq>,<force_N>,<status>\n
```

`status=0` indica una muestra válida; los demás valores indican trama inválida o valor no finito. La fuerza se limita a ±10 N. El firmware usa una ISR para pasar bytes a una cola FreeRTOS; tres tareas reciben y procesan el protocolo y vigilan el vencimiento de 100 ms. No se registran logs en UART0 para no mezclar texto con el protocolo.

## Tareas y diagnóstico FreeRTOS

| Tarea | Prioridad | Pila (palabras) | Trabajo |
|---|---:|---:|---|
| `uart_rx` | 4 | 2048 | Recibe bytes de la cola de ISR, arma y procesa líneas y encola tramas válidas. |
| `tinyml_infer` | 3 | 1024 | Recibe tramas, ejecuta el modelo activo y responde. |
| `safety_watch` | 5 | 512 | Comprueba el vencimiento y solicita una espera de 10 ms. |

La cola de tramas tiene profundidad 4. Si está llena, se descarta la muestra, se incrementa `dropped_frames` y se responde `A,<seq>,0.000000,3`. Un mutex protege cada línea completa transmitida por UART0.

La petición `D,<seq>` devuelve:

```text
T,<seq>,<uptime_ms>,<free_heap_bytes>,<total_tasks>,<t0>,<t1>,<t2>,<infer_last_us>,<infer_max_us>,<dropped_frames>
```

Cada tarea se representa como `nombre:estado:pila_libre_palabras:contador:prioridad`, en el orden de la tabla. Los contadores son líneas procesadas, inferencias y ciclos respectivamente. `R` y `B` son estados autoinformados por la tarea antes del trabajo o de bloquearse; no son estados consultados al kernel y no prueban que se está ejecutando en ese instante. La pila libre es el mínimo histórico obtenido del handle real mediante `uxTaskGetStackHighWaterMark`; `total_tasks` incluye tareas del SDK. Las duraciones de inferencia están en microsegundos.

La petición `G,<seq>` devuelve hasta 48 de los 64 eventos más recientes, del más antiguo al más reciente:

```text
G,<seq>,<now_us>,<n>,<tarea>:<inicio_us>:<duracion_us>;... 
```

Sin eventos, la respuesta termina en `,0,`. Los Índices 0, 1 y 2 corresponden al orden de la tabla. Los tiempos son valores absolutos de `system_get_time()` de 32 bits y se desbordan; la duración es tiempo transcurrido, por lo que puede incluir espera o interrupciones, y no mide tiempo de CPU exclusivo. La respuesta de traza se transmite completa bajo el mutex y puede tardar en un enlace de 115200 baudios.

La peticion `L,<seq>` devuelve la temporizacion medida en la placa desde el `L` anterior (los acumulados se reinician al responder):

```text
L,<seq>,<n_isr>,<isr_ult_us>,<isr_max_us>,<isr_suma_us>,<n_periodo>,<periodo_min_us>,<periodo_max_us>,<periodo_suma_us>
```

`isr` es la latencia desde que la ISR de UART lee el `\n` hasta que `uart_rx` lo saca de la cola; `periodo` es el tiempo entre activaciones de `tinyml_infer`. Se mide con `medir_temporizacion.py`.

Desde la raíz, con la placa ya cargada y su puerto disponible:

```powershell
python diagnostico_rtos.py --port COM5 --watch 1
python vista_rtos.py --port COM5
```

La vista envía una muestra de prueba y consulta diagnóstico y traza aproximadamente cada medio segundo. El puerto serial solo puede estar abierto por una aplicación a la vez.

La inferencia comparte `../../tinyml.c`; el firmware dual incluye los pesos `modelo_tinyml.h` para 2D y `webots/modelo_tinyml_3d.h` para 3D.

Este firmware solo devuelve un comando simulado por serial: no tiene motores ni salida física conectados. El vencimiento local cambia el estado de supervisión, y el computador debe aplicar su propio timeout y detener la simulación cuando falte la respuesta. La consola de arranque ROM puede emitir texto breve en UART0 al abrir/resetear el puerto; la app del computador descarta esas líneas al esperar una respuesta.
