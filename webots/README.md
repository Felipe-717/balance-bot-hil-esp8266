# Simulación 3D de robot autoequilibrado

Abrir `worlds/balance_bot.wbt` con Webots R2025a para la escena interactiva. El mundo usa `NUE`: **Y arriba**, **Z hacia delante**, y **X es el eje común de las ruedas**. El robot es un cuerpo rígido con dos ruedas de contacto; la estantería naranja es visual y su colisión se aproxima con una caja.

El controlador Python lee `imu`, `gyro` y `gps` cada 10 ms, calcula una fuerza longitudinal y la convierte a torques iguales de rueda (`tau = fuerza * radio / 2`). Positivo impulsa hacia +Z; `theta > 0` inclina la parte superior hacia +Z. También habilita los encoders para la siguiente etapa.

## Mando interactivo (optativo)

Abrir `worlds/balance_bot_interactive.wbt` para manejar con LQR y teclado. Para usar la red 3D en el ESP8266, abrir `worlds/balance_bot_interactive_esp8266_3d.wbt` y conectar la placa en COM5. Selecciona/clic en la vista 3D de Webots para que reciba las teclas; el puerto serial debe estar libre. `balance_bot_interactive_esp8266.wbt` conserva el modelo anterior 2D.

- `↑`/`W`: avanzar; `↓`/`S`: retroceder.
- `←`/`A`: girar a la izquierda; `→`/`D`: girar a la derecha.
- Suelta las teclas o pulsa espacio para llevar las referencias de velocidad y giro a cero. El LQR sigue balanceando y frena hacia la posición de referencia.

La velocidad de referencia está limitada a ±0.12 m/s y el recorrido objetivo a ±2 m desde el inicio. El giro usa torques opuestos de hasta 0.20 Nm por rueda, amortiguados según la velocidad angular, con límite final de 0.50 Nm por motor. En modo interactivo, el recorrido se calcula con encoders y la inclinación del chasis; no es un GPS real. El controlador lee el teclado en cada paso y el ESP8266 calcula la fuerza de equilibrio. Los mandos de dirección y la física corren en el computador.

## Parámetros provisionales

Radio de rueda 0.10 m, masa del cuerpo 0.90 kg, centro de masa 0.29 m sobre el eje, ruedas 0.18 kg cada una, torque máximo 0.50 Nm por motor y fricción de contacto 1.2. El chasis mide aproximadamente 0.26 m de ancho por 0.16 m de profundidad y los ejes de las ruedas están a ±0.19 m. Son **estimaciones de simulación**, no mediciones del robot real. La colisión del cuerpo y el modelo inercial también son aproximados.

El LQR activo se identificó con las ruedas corregidas y pasó seis escenarios de equilibrio en Webots. La red 3D se entrenó para imitar esa ganancia y pasó cinco escenarios en Webots con inferencia en PC. También se verificó un recorrido HIL con la red 3D en el ESP8266. Son pruebas acotadas con sensores ideales y masas estimadas; faltan pruebas con ruido, retrasos y un robot físico.

**Corrección de geometría:** las versiones anteriores orientaban mal los cilindros de las ruedas. Los registros `identify.csv`, `identify_v2.csv` y las ganancias candidatas anteriores se generaron con esa geometría y no sirven para validar el robot corregido. Los CSV con sufijo `_orientacion_incorrecta` se conservaron únicamente como historial.

## Comprobación de las ruedas

`worlds/balance_bot_probe.wbt` ejecuta 6 s con dos pulsos simétricos y guarda `probe_ruedas.csv`. `python webots/analizar_probe.py` comprueba que ambos encoders giran juntos y que el desplazamiento es coherente con el radio. Los encoders registran el giro relativo al chasis; para estimar la rotación respecto al suelo hay que incluir también el cambio de inclinación del chasis. `python webots/test_fisica_3d.py` comprueba por separado la geometría estática.

`worlds/balance_bot_objetivo.wbt` permite una prueba exploratoria con objetivo de avance de 0.30 m; no garantiza alcanzar esa posición en todas las condiciones.

## Prueba de torques común y diferencial

`worlds/balance_bot_drive_probe.wbt` usa el controlador de equilibrio y superpone cuatro pulsos de 0.20 Nm por rueda: dos comunes con signos opuestos y dos diferenciales inversos. El CSV registra la fuerza estabilizadora, los pulsos y los torques totales, además de Z, yaw, inclinación y encoders. La salida es `webots/drive_probe_stabilized.csv`; el CSV previo de la prueba abierta queda preservado.

Tras ejecutar el mundo en Webots:

```powershell
.\.conda\python.exe webots\analizar_drive_probe.py
```

El análisis comprueba que los pulsos comunes producen avance y giro de encoders coherentes con el signo del torque. Para el par diferencial compara la velocidad angular justo antes del pulso y en sus últimos 100 ms; así, la inercia acumulada de yaw no confunde una frenada con un giro inverso. Exige que los pulsos diferenciales opuestos produzcan cambios de velocidad angular de signos opuestos. El yaw se calcula a partir de la orientación global del eje local +Z (`Supervisor.getSelf().getOrientation()`). Esta prueba comprueba la respuesta con LQR provisional activo; no calibra esa ganancia.

## Identificación

`worlds/balance_bot_test.wbt` arranca en modo de identificación por 15 s y guarda `webots/identify.csv` con columnas `t,x,v,theta,omega,u` en unidades SI, muestreadas cada 10 ms. La excitación es una señal periódica alternada de ±0.8 N. Tras revisar estabilidad y calidad de ajuste:

```powershell
.\.conda\python.exe webots\ajustar_lqr.py webots\identify.csv --output webots\lqr_webots_candidate.json
```

Promover la ganancia candidata a `lqr_webots.json` solo después de confirmar el signo, el ajuste y el lazo cerrado en Webots. El primer CSV generado fue inestable para identificación (sesgo grande y matriz de transición no física), así que su K no se debe usar.

## Prueba experimental con ESP8266

Abrir `worlds/balance_bot_interactive_esp8266_3d.wbt` con el firmware dual cargado en el ESP8266 y el monitor serial cerrado. Este mundo selecciona explícitamente el modelo 3D; cambia COM5 en `controllerArgs` si la placa aparece en otro puerto. En cada paso envía `(x, v, theta, omega)` por `HILLink` (`S,seq,...`) y espera `A,seq,fuerza,status`. El controlador Webots de este equipo usa Python 3.13 con `numpy`, `scipy` y `pyserial` disponibles para reutilizar `robot.py`.

La respuesta se aplica como fuerza virtual en N y se convierte a torque. Si falla la comunicación o vence el timeout de 200 ms, los motores se ponen en cero y la simulación se pausa. La placa arranca por defecto en modo 2D; el mundo 3D solicita y confirma el cambio. La inferencia 3D se considera experimental, aunque se comprobó en el ensayo HIL `balance_bot_hil_demo_3d_v3.wbt` con métricas en `demo_hil_3d_v3.csv` y `analizar_demo_hil_3d.py`.

## Overlay FreeRTOS en la vista 3D

Con `--mode esp8266 --rtos-overlay SEGUNDOS` el controlador consulta a la placa, entre dos pasos de control y por el mismo serial del HIL, el estado de las tareas FreeRTOS (`D,seq` y `G,seq`, vía `request_snapshot` y `request_trace` de `diagnostico_rtos.py`) y lo dibuja con `setLabel`: prioridad, estado, pila libre y contador de `uart_rx`, `tinyml_infer` y `safety_watch`; % de CPU y línea de tiempo en la ventana de la traza (`U`, `N`, `S`, `.` libre); inferencia último/máximo, latencia ida y vuelta, fuerza, inclinación y comando. Si la consulta falla muestra "diagnostico no disponible" y el control sigue. `--rtos-csv RUTA` guarda cada diagnóstico; `--snapshots DIR` y `--snapshot-every S` guardan capturas PNG de la vista 3D (con las etiquetas). Las rutas relativas se resuelven desde la carpeta del controlador, igual que `--csv`. El overlay ya está activo en `balance_bot_interactive_esp8266_3d.wbt`.

`worlds/balance_bot_demo_rtos_esp8266.wbt` es la demostración para capturas: 38,4 s (3 ciclos) con la red 3D en la placa (COM5, monitor serial cerrado). La cámara sigue al robot y lo deja a la derecha para que el overlay (texto amarillo sobre bloques oscuros, arriba a la izquierda) no lo tape. `--demo --demo-loop --demo-turn-seconds 1.7` repite una secuencia de 12,8 s: 0-1 s quieto, 1-3 s avanzar, 3,5-5,2 s girar a la derecha (~93°), 6,4-8,1 s girar a la izquierda (~93°), 8,8-10,8 s retroceder y el resto quieto. Sin `--demo-turn-seconds` los giros duran 0,3 s y el período es de 10 s (comportamiento original). Salidas en `webots/`: `demo_rtos_esp8266.csv`, `demo_rtos_esp8266_rtos.csv`, `demo_rtos_esp8266_trace.csv` (`--rtos-trace-csv`: t_sim, query_seq, now_us, task, name, start_us, dur_us, un renglón por evento de cada traza G) y `capturas_demo_rtos/frame_*.png`. `python webots/analizar_demo_hil_3d.py webots/demo_rtos_esp8266.csv --max-pitch-deg 10` resume cada fase (avance, giros con su yaw, retroceso) y la inclinación máxima. Abrir con:

```powershell
& '.\.tools\Webots\msys64\mingw64\bin\webots.exe' '.\webots\worlds\balance_bot_demo_rtos_esp8266.wbt'
```

Requiere el firmware con las peticiones `D` y `G` y `diagnostico_rtos.py` actualizado.

## Demo larga, velocidad y giro parametrizables

`--drive-speed M/S`, `--turn-rate RAD/S`, `--steer-torque NM` y `--max-target M` (recorrido acumulado máximo de la referencia) ajustan el mando de la demo y del modo interactivo; los valores por defecto (0,12 m/s, 1,0 rad/s, 0,20 Nm, 2 m) no cambian. `--demo-profile largo` (el perfil `corto` sigue siendo el predeterminado) ejecuta una secuencia de unos 48 s con avance de 7 m, giro de 180° a la derecha, avance de regreso, giro de 180° a la izquierda, retroceso de 7 m, giro de 360° en el sitio y un arco avanzando mientras gira. Además del CSV normal agrega las columnas `x,force_n,left_torque_nm,right_torque_nm`.

`worlds/balance_bot_demo_largo_esp8266.wbt` la ejecuta con la placa (0,6 m/s, 4,0 rad/s; suelo de 40 m) y guarda `demo_largo_esp8266*.csv` y `capturas_demo_largo/`. Barrido en `--mode nn3d`: 0,3 m/s y 2 rad/s, 0,5 y 3, y 0,6 y 4 fueron estables (inclinación máxima 3,1°, 5,1° y 6,3°, sin saturación sostenida de torque); la velocidad real llega a ~0,8 m/s, dentro del rango de la red. Los tres mundos con placa tienen suelo con cuadrícula (`worlds/textures/grid.png`, generada con `worlds/textures/generar_grid.py`): línea fina cada 0,25 m, línea marcada cada 1 m y una cruz cian en el origen.

```powershell
.\.conda\python.exe webots\analizar_demo_hil_3d.py webots\demo_largo_esp8266.csv --max-pitch-deg 12
```


## Modo realista

El mundo `worlds/balance_bot_demo_largo_realista_nn3d.wbt` ejecuta la red local sin placa; `worlds/balance_bot_demo_largo_realista_esp8266.wbt` usa la placa. Ambos activan `--realismo --empujes`. Por ejemplo, sin placa:

```powershell
.\.tools\Webots\msys64\mingw64\bin\webots.exe --minimize --batch --mode=fast --no-rendering webots\worlds\balance_bot_demo_largo_realista_nn3d.wbt
.\.conda\python.exe webots\analizar_demo_hil_3d.py webots\demo_largo_realista_nn3d.csv
```

`--realismo` aplica sesgo de pitch 0,2° y ruido normal de 0,1°, sesgo de gyro 0,1°/s y ruido de 0,05°/s (aproximaciones de la auditoría para MPU6050), cuantización de 1024 cuentas/vuelta, media móvil de velocidad de 5 muestras, retardo de un paso y zona muerta de 0,02 N·m más rampa de 0,02 N·m/paso por rueda. La semilla predeterminada es 20261202; `--semilla N` la cambia. El gyro vertical alimenta el giro; el yaw del Supervisor queda como referencia. El CSV de demo agrega mediciones, torque aplicado, empuje y velocidades de yaw para contraste. `--empujes` requiere `--realismo` y aplica 1 N horizontal durante 0,1 s cada 8 s, con sentido alterno, en el centro de masa; es una perturbación, no un actuador. Son parámetros hipotéticos, no calibración del hardware. Sin `--realismo` se conserva el comportamiento y formato de CSV originales.
