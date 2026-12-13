# Guía paso a paso: ejecutar la simulación con la NodeMCU

Todos los comandos se ejecutan en PowerShell desde la carpeta raíz del proyecto (`Proyecto Final`).

## 1. Conectar la placa

1. Conecta la NodeMCU ESP8266 por USB.
2. Comprueba el puerto:
   ```powershell
   [System.IO.Ports.SerialPort]::GetPortNames()
   ```
   Los mundos usan `COM5`. Si la placa aparece en otro puerto, cambia `"COM5"` en el `controllerArgs` del mundo `.wbt` que vayas a abrir.
3. Cierra cualquier programa que use el puerto (monitor serial, `vista_rtos.py`, otro Webots). Solo una aplicación puede abrirlo a la vez.

## 2. Cargar el firmware (solo si la placa no lo tiene)

```powershell
$env:PLATFORMIO_CORE_DIR = "$PWD\.pio-home"
pio run -d firmware -e nodemcuv2_3d_experimental -t upload --upload-port COM5
```

Comprueba que responde y que corren las tres tareas FreeRTOS:

```powershell
.\.conda\python.exe diagnostico_rtos.py --port COM5
```

Debe listar `uart_rx`, `tinyml_infer` y `safety_watch`.

## 3. Elegir qué ejecutar

| Qué quieres ver | Mundo | Duración |
|---|---|---|
| Manejar el robot con el teclado | `balance_bot_interactive_esp8266_3d.wbt` | libre |
| Demo corta: avanzar, girar 90° a cada lado, retroceder (3 ciclos) | `balance_bot_demo_rtos_esp8266.wbt` | 38 s |
| Recorrido largo: 7 m, giros de 180° y 360°, arco | `balance_bot_demo_largo_esp8266.wbt` | 48 s |
| Recorrido largo con ruido, retardo, zona muerta y empujes | `balance_bot_demo_largo_realista_esp8266.wbt` | 48 s |

Abrir un mundo:

```powershell
& '.\.tools\Webots\msys64\mingw64\bin\webots.exe' '.\webots\worlds\balance_bot_interactive_esp8266_3d.wbt'
```

Cambia el nombre del archivo por el mundo elegido. Los mundos de demo arrancan solos y Webots se cierra al terminar. Si la simulación aparece en pausa, pulsa ▶ en la barra de Webots.

## 4. Manejar con el teclado (mundo interactivo)

1. Haz clic una vez dentro de la vista 3D para que reciba el teclado.
2. Mantén pulsadas las teclas:
   - **W** o **↑**: avanzar
   - **S** o **↓**: retroceder
   - **A** o **←**: girar a la izquierda
   - **D** o **→**: girar a la derecha
   - **↑ + →** (o W + D) a la vez: avanzar en curva
   - **Espacio**: referencias a cero (detener)
3. Al soltar las teclas el robot se detiene y sigue equilibrándose.

Arriba a la izquierda se ve, en vivo, el scheduler de la placa: estado, prioridad, pila libre y uso de CPU de cada tarea, una línea de tiempo (`U` = uart_rx, `N` = tinyml_infer, `S` = safety_watch), tiempo de inferencia y latencia.

Para un giro manual más suave, baja `"--turn-rate" "4.0"` a `"2.0"` en el `.wbt`.

## 5a. Trazas en tiempo real mientras corre Webots

En otra terminal PowerShell, desde la carpeta del proyecto, con la simulación ya lanzada:

```powershell
.\.conda\python.exe traza_en_vivo.py
```

No abre COM5. Lee los CSV que Webots va escribiendo y muestra, cada 0,5 s, tres cosas:

- el Gantt real de las tres tareas;
- un historial con una fila por consulta (activaciones y CPU de cada tarea, inferencia en µs, heap y tramas perdidas);
- los eventos crudos.

Por defecto sigue el mundo interactivo. Para los demos:

- `--prefijo webots/demo_rtos_esp8266`
- `--prefijo webots/demo_largo_esp8266`

## 5. Ver el scheduler en una ventana aparte (sin Webots)

Cierra Webots primero (el puerto debe estar libre):

```powershell
.\.conda\python.exe vista_rtos.py --port COM5
```

Muestra la tabla de tareas y un diagrama de Gantt con la traza real de la placa.

## 6. Resultados y reportes

- Análisis de un recorrido (avance, giros, inclinación):
  ```powershell
  .\.conda\python.exe webots\analizar_demo_hil_3d.py webots\demo_largo_esp8266.csv --max-pitch-deg 12
  ```
- Reporte HTML del scheduler (Gantt, CPU, inferencia):
  ```powershell
  .\.conda\python.exe reporte_rtos.py
  ```
  Genera `reporte_rtos.html`; ábrelo en el navegador.
- Comparar la red de la placa con Python:
  ```powershell
  .\.conda\python.exe verificar_placa_3d.py --port COM5
  ```
- Capturas automáticas de las demos (se generan al ejecutarlas, no se versionan): `webots\capturas_demo_rtos\`, `webots\capturas_demo_largo\`, `webots\capturas_demo_largo_realista\`.

## Problemas frecuentes

| Síntoma | Causa y solución |
|---|---|
| "No se pudo abrir COM5" o la simulación se pausa al inicio | Puerto ocupado o distinto: cierra otros programas o cambia `COM5` en el `.wbt`. |
| El robot no responde a las teclas | La vista 3D no tiene el foco: haz clic dentro de ella. |
| "HIL detenido en muestra N" | La placa no respondió en 0,2 s (cable, reinicio). Reconecta y vuelve a abrir el mundo. |
| El overlay dice "diagnóstico no disponible" | Firmware antiguo: vuelve al paso 2. |
| Webots muestra un error de memoria al cerrar | Ocurre al pedir capturas sin renderizado (`--no-rendering`); no afecta a los mundos de esta guía. |
