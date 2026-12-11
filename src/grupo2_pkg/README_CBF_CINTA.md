# CBF sobre la cinta: el brazo pasa por arriba de los cubos — NERO

Rama: `feat/cbf_cinta` (basada en `feat/armar_piramide`).

Los cubos avanzan solos por la cinta. Cada uno genera una **Control Barrier Function** (CBF) y el filtro de `ik_nero_cbf` corrige el movimiento del brazo para que ningún punto de la pinza entre en ella. La forma de la barrera hace que la corrección mínima sea **subir**: el brazo pasa por encima del cubo y vuelve a su pose cuando el cubo se ha ido.

Escena propia, `scene_nero_cbf_cinta.xml`: la cinta (`cinta_cbf.xml`) está **centrada en (−0,34, 0)**, a 34 cm del centro del brazo en −x y con el brazo a la mitad de su lado largo. Los cubos entran en y = −0,30, pasan por delante del brazo y salen en y = +0,35. La escena de la pirámide no cambia (centro en (−0,20, −0,50)). El brazo **arranca ya en la pose de espera sobre la cinta**: el simulador la resuelve por IK al iniciar, así que el brazo puede esquivar desde el primer cubo.

**Estado:** solo simulación, validada de punta a punta en MuJoCo (§5).

## 1. Idea

Se basa en la CBF de `oculus_reader/scripts/mujoco_ik.py` (rama `feat/quest_teleop`), que filtra el paso articular con un QP (`min ||dq - dq_nom||²` s.a. `A dq ≥ b`) contra zonas **estáticas** (esferas y cajas). Hay dos cambios:

**Zonas móviles.** La barrera depende de `p − c(t)`, así que su derivada incluye la velocidad del cubo:

```
dh/dt = ∇h · (J q̇ − v_c) ≥ −γ h
```

**Colina en vez de esfera.** Cada cubo genera una colina gaussiana:

```
h(p) = (p_z − c_z) − H · exp(−ρ² / 2σ²),   ρ = distancia en planta al cubo
```

La zona segura es todo lo que queda por encima de la colina. Como `∂h/∂z = 1`, subir siempre aumenta `h` y el QP prefiere levantar el brazo. Con una esfera el gradiente es radial, así que el cubo empujaría la pinza por delante de él a lo largo de la cinta en vez de levantarla.

**Paso → velocidad.** `ik_nero` publica `q + step` en `/control/move_j` cada 5 ms y el seguidor del simulador se acerca a ese objetivo con una constante de tiempo de 0,1 s. Por eso `q̇ ≈ step / τ` y la restricción que se impone al paso es:

```
∇h · J · step ≥ τ (−γ h + ∇h · v_c)
```

Se restringen seis puntos: `tip_site` (puntas de los dedos), `pinch_site`, `link6`, `link7`, `gripper_link1` y `gripper_link2`. Si el QP no tiene solución, se aplica el paso de mínima norma que sale de todas las colinas, porque quedarse quieto con un cubo acercándose no es seguro.

## 2. Ejecución

```bash
source ./entorno_piramide.sh
colcon build --symlink-install --base-paths src --packages-select grupo2_pkg
ros2 launch grupo2_pkg simulacion_cbf_cinta.launch.py
```

El lanzamiento inicia:

| Nodo | Función |
| --- | --- |
| `mujoco_cbf_cinta.py` | Pone el brazo con el pinch sobre el centro de la cinta, en (−0,34, 0, 0,13), con la pinza hacia abajo (`Q_ARRIBA`). Carga un cubo cada `periodo` s (el primero al arrancar), recicla los cubos al final, publica `/cbf/obstaculos` y dibuja las colinas (elipsoides rojos). El centro de la cinta se lee del body `base_cinta`. |
| `ik_nero_cbf` (nombre `ik_nero`) | `ik_nero` + filtro CBF. Mismos tópicos, estados y guardas. |
| `estimador_cubos_sensor` | Solo con `obstaculos:=sensor`. Estima los cubos a partir de `/proximity` y los publica en `/cbf/obstaculos` (§3). |
| `esquivar_cubos_cinta` | Mantiene esa pose, con las puntas **por debajo** de la cara superior de los cubos (pinch a z = 0,13 m). Se lanza con `transito:=false`. Si se ejecuta solo, por defecto sube primero a z = 0,23 m y luego baja. |

No se lanzan `main_node` ni `can_module` de `nero_ctrl`: en simulación solo mandan el brazo a home, que es justo lo que aquí no se quiere.

Argumentos:

| Argumento | Defecto | |
| --- | --- | --- |
| `cube_speed` | `0.06` | m/s de la cinta (0,015–0,15). |
| `periodo` | `6.0` | s entre cubos (≥ 1,5). |
| `cbf` | `true` | `false`: los cubos chocan con la pinza (para comparar). |
| `demo` | `true` | `false`: no lanza `esquivar_cubos_cinta` (para usar otra rutina). |
| `obstaculos` | `sensor` | `sensor`: la CBF usa los cubos estimados desde el sensor simulado (`estimador_cubos_sensor`). `real`: usa la posición y velocidad exactas de MuJoCo. |

Patrulla a lo largo de la cinta (en lugar de pose fija), con `demo:=false` y en otra terminal:

```bash
ros2 run grupo2_pkg esquivar_cubos_cinta --ros-args -p patrulla_y:="[0.0, -0.15]" -p periodo_patrulla:=6.0
```

**No ejecutar en el mismo `ROS_DOMAIN_ID` que otra simulación** (por ejemplo la de la pirámide). Las dos comparten `/feedback/joint_states`, `/control/move_j` e `/ik/desired_pose` y se mueven entre sí. Para usar otro dominio: `export PIRAMIDE_ROS_DOMAIN_ID=77` antes de `source ./entorno_piramide.sh`, en todas las terminales.

### Hardware in the loop (`hil:=true`)

Igual que `simulacion_cubo.launch.py hil:=true`: el brazo es simulado, pero los cubos y el sensor son reales.

```bash
ros2 launch grupo2_pkg simulacion_cbf_cinta.launch.py hil:=true sensor_port:=/dev/ttyACM0 sensor_y:=-0.4885
```

- `proximity_sensor_node` lee el URM37 por USB (115200 baud) y publica `/proximity`. El sensor simulado pasa a `/proximity_sim`, para compararlos.
- `estimador_cubos_sensor` estima los cubos reales y la CBF los esquiva con el brazo simulado. Se fuerza `obstaculos:=sensor`.
- No hay cubos automáticos (`cube_speed` y `periodo` no se usan). Los cubos simulados se colocan donde el estimador dice que están los reales, para verlos en el visor. No tienen física de cinta.
- `sensor_y`: la **y del sensor real** respecto a `base_link`, que hay que medir en el montaje. Se supone, como en la escena, que el sensor está en el eje de la cinta (x = −0,34), a la altura del centro del cubo y mirando hacia +y.
- **MuJoCo tiene que ir a tiempo real.** Si va más lento, el brazo simulado reacciona más lento que los cubos reales, y el simulador lo avisa cada 5 s con `MuJoCo va a …x del tiempo real`. En esta máquina, con todo el sistema corriendo, va a ~0,45x.
- Prueba sin Arduino: un publicador falso de `/proximity` simuló cubos reales a 0,06 m/s, uno cada 8 s. Error de posición estimada antes del brazo: mediana 1,0 mm, máximo 5,8 mm. El brazo subió hasta 14,6 cm, pero la holgura mínima fue **−1,5 mm** (los dedos rozaron un cubo) por el punto anterior: a 0,45x, para el brazo es como si la cinta fuera a ~0,13 m/s.

### Brazo real (`cbf_cinta_real.launch.py`)

```bash
ros2 launch grupo2_pkg cbf_cinta_real.launch.py                                     # etapa 2: sin cubos
ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=virtual                 # etapa 3: cubos virtuales
ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=sensor sensor_y:=<medido>  # etapa 4: cubos reales
```

**Antes:** `can0` activo y **ningún otro driver** del brazo corriendo (`nero_can_ctrl`, teleop): `ros2 topic info /feedback/joint_states` debe dar 1 publicador. Tampoco otra ventana mandando referencias: `/ik/desired_pose` y `/control/joint_states` también deben tener 1 publicador cada uno. Zona despejada y mano en la parada de emergencia física.

Qué cambia respecto a la simulación, en tópicos y mensajes:

| | Simulación | Brazo real |
| --- | --- | --- |
| `/feedback/joint_states` | lo publica `mujoco_cbf_cinta.py` | lo publica `agx_arm_ctrl` (CAN, 200 Hz) |
| Comando del IK | `/control/move_j` = q_medido + paso (el seguidor de MuJoCo lo suaviza) | `/control/joint_states` → `move_js` (`fast_mode`, sin planificación); por eso `limitar_salida:=true`: el comando sigue a q_medido + paso + corrección, a `max_joint_speed` (0,3 rad/s) y `max_joint_accel` (1 rad/s²). La corrección compensa la caída del brazo por gravedad (sin ella, el IK se quedaba a ~1 cm y daba `not_converged`). Es lenta (`ki_caida`) y acotada (`max_caida`), solo se acumula cerca del objetivo y nunca con la CBF activa. Dentro de la zona muerta (`zona_muerta`, 0,5 tolerancias) no cambia, para que la fricción no haga oscilar la punta en el punto de llegada |
| Pinza | MuJoCo | El driver solo la mueve si `/control/joint_states` trae `gripper`. El IK la cierra al arrancar (`pinza_ancho:=0.0`, como la modela la CBF; `-1` = no tocarla) |
| Pose inicial | el simulador pone el brazo sobre la cinta | `esquivar_cubos_cinta` manda **una** orden `/control/move_j` a `Q_TRANSITO` (el controlador la planifica a `speed_percent`, 20 %), espera a llegar y después baja |
| `/cbf/obstaculos` | simulador o estimador | `cubos_virtuales` (etapa 3) o `estimador_cubos_sensor` con el URM37 en `/proximity` (etapa 4) |
| Visor | MuJoCo simulando | `visor_cbf_real.py`: gemelo digital que solo dibuja (no publica nada) |
| `main_node`, `can_module` | no | no (mandarían el brazo a home) |

Sin cambios: `/ik/desired_pose`, `/ik/state` y `/commands/estop`.

Guardas nuevas en `ik_nero_cbf` (solo con `limitar_salida`):

- **Paso nulo** (e-stop, timeout, `not_converged`, guarda de singularidad o de límite articular): el comando se congela donde está.
- **Error de seguimiento:** si el comando y el brazo se separan más de `max_tracking_error` (0,3 rad) durante 0,25 s, el nodo se **bloquea** (`BLOQUEADO …`) hasta reiniciarlo.

Parada por software, además de la física: `ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'` o `ros2 service call /emergency_stop std_srvs/srv/Empty`.

Argumentos útiles:

| Argumento | Uso |
| --- | --- |
| `z_espera` | Para las primeras pruebas, más alto (p. ej. `0.20`). |
| `max_joint_speed`, `max_joint_accel` | Límites del comando. |
| `cbf_tau` | Respuesta supuesta del brazo; hay que identificarla en el real. |
| `velocidad_virtual`, `periodo_virtual`, `retardo_virtual` | Cubos de la etapa 3. |
| `start_driver:=false` | Usar un driver ya corriendo en `fast_mode`. |
| `fast_mode:=false` | Publica en `/control/move_j`. No se recomienda: el brazo replanifica en cada mensaje. |

Probado **sin el brazo**, con el puente de MuJoCo (`mujoco_viewer.py`) en lugar del driver: escucha los mismos tópicos, y `/control/joint_states` va directo a los actuadores, como `move_js`.

- **Secuencia completa:** `move_j` inicial (llega con 0,02 rad de error), tránsito, bajada a 13 cm y cubos virtuales a 0,03 m/s. Holgura mínima **+35 mm**. Sin bloqueos ni guardas.
- **Limitador:** el comando no supera 0,30 rad/s (ventanas de 50 ms); el mayor salto entre mensajes fue de 0,0025 rad.
- **No probado con el brazo real.** No sé cómo responde `move_js` del Nero a este flujo ni cuál es su `cbf_tau`.

## 3. Interfaz de obstáculos

`/cbf/obstaculos` — `std_msgs/Float64MultiArray`, `[x, y, z, vx, vy, vz]` por cubo, marco `base_link`, m y m/s. Una lista vacía significa que no hay cubos. Si no llegan mensajes durante `cbf_timeout_obstaculos`, el filtro se desactiva y avisa.

Quién lo publica:

- `obstaculos:=sensor` (por defecto): `estimador_cubos_sensor`, a partir de `/proximity`. El simulador publica el estado real en `/cbf/obstaculos_reales`, solo para comparar.
- `obstaculos:=real`: el simulador, con el estado exacto de MuJoCo.

**Estimador desde el sensor.** El sensor está en el extremo de entrada de la cinta, en (−0,34, −0,4885, 0,089), y mira a lo largo de ella (+y). En simulación mide a 20 Hz, como el Arduino, con un solo rayo central, igual que `mujoco_piramide_cinta.py`. Con el cono de 15°, las paredes de la cinta darían eco y taparían los cubos. Cómo se estima cada cubo:

- **Posición en y:** `y = sensor_y + distancia + lado/2`.
- **Velocidad:** se ajusta una recta y(t) sobre 1 s de muestras, como en `InterceptarCubo.ajustar` (mínimo 4 muestras en 0,3 s, descarte de atípicos de 3 cm).
- **x y z:** no se miden. Se supone el cubo centrado en la cinta y apoyado en la banda.
- **Varios cubos:** el sensor solo ve el más cercano. Cada medida se asigna al cubo seguido cuya predicción queda a menos de 4 cm; si no hay ninguno, empieza un cubo nuevo. Un cubo que queda tapado se sigue publicando con su última velocidad hasta que sale de la cinta.
- **Ecos quietos:** solo se publica un cubo si su velocidad está entre 0,01 y 0,25 m/s. Así se ignoran ecos sin movimiento, como el de la pinza cruzando el haz.
- **Tiempo:** se usa el reloj ROS del mensaje. Si MuJoCo va más lento que el tiempo real, la velocidad estimada es la aparente (en tiempo de pared).

Los parámetros (`sensor_y`, `cinta_x`, `cinta_z`, `ventana`, `puerta`, `v_min`, `v_max`, etc.) están en `grupo2_pkg/estimador_cubos_sensor.py`. Si se mueve la cinta o el sensor en la escena, hay que actualizarlos.

## 4. Parámetros de `ik_nero_cbf`

Además de los de `ik_nero`:

| Parámetro | Defecto | |
| --- | ---: | --- |
| `cbf_enable` | `true` | Activa el filtro. |
| `cbf_altura` | 0,075 m | Altura `H` de la colina sobre el centro del cubo. Con un cubo de 5 cm, las puntas quedan 5 cm sobre su cara superior. |
| `cbf_sigma` | 0,06 m | Ancho de la colina. Debe cubrir la mitad del cubo y la apertura de los dedos. |
| `cbf_gamma` | 5 1/s | Rapidez con que se permite acercarse a la frontera. |
| `cbf_tau` | 0,1 s | Constante del seguidor `move_j` (paso → velocidad). |
| `cbf_anticipacion` | 0,25 s (0,5 s en el launch) | La colina se adelanta `v · anticipacion` para empezar a subir antes. En MuJoCo el servo va detrás del comando: con 0,25 s las puntas pasaban a 8 mm del cubo y con 0,5 s pasan a 14 mm. |
| `cbf_radio_activacion` | 0,25 m | Distancia en planta a partir de la cual no se restringe. |
| `cbf_h_activacion` | 0,10 m | Con `h` mayor que este valor no se restringe. |
| `cbf_timeout_obstaculos` | 0,5 s | Sin datos durante este tiempo no se filtra. |

Si se cambian `cbf_altura` o `cbf_sigma`, cambiar `CBF_ALTURA` y `CBF_SIGMA` en el launch, para que el dibujo del visor coincida.

Mientras la CBF corrige el paso, el error a la pose deseada puede crecer. No se cuenta como estancamiento, para que `ik_nero` no declare `not_converged` mientras pasa un cubo.

## 5. Validación

- `test/test_cbf_cinta.py`: gradiente frente a diferencias finitas, que un cubo que se acerca obligue a subir y que la barrera no actúe lejos del cubo.
- Lazo cinemático (cinta centrada en (−0,34, 0), brazo desde la pose de espera): IK de `ik_nero` + CBF + seguidor exponencial (τ = 0,1 s, 1,2 rad/s), con el servo ideal. Holgura mínima entre las puntas y la cara superior del cubo, primer cubo incluido:

| Cinta | Con CBF | Sin CBF |
| --- | ---: | ---: |
| 0,04 m/s | +24,3 mm | — |
| 0,06 m/s | +21,5 mm | −22,3 mm (choque) |
| 0,10 m/s | +15,3 mm | — |
| 0,15 m/s | +7,4 mm | — |

- Pose de espera: `q ≈ [0, 0,40, 0, 1,80, 0, 0, 0,94]`. Al subir hasta z = 0,25 m queda a ≥ 0,2 rad de los límites articulares, con `σ_min` ≈ 0,16 (la guarda de `ik_nero` actúa con 0,05).
- Lanzamiento completo en MuJoCo (0,06 m/s, 36 s, primer cubo a los ~5 s): el brazo está en `reached` desde el inicio. Con cada cubo, las puntas suben de 9,2 a ~13,2 cm y vuelven a bajar. Holgura mínima real: **+14,9 mm** con `cbf_anticipacion` = 0,5 s (en la posición anterior de la cinta: +8,4 mm con 0,25 s y +13,8 mm con 0,5 s). No hubo `not_converged` ni guardas activadas. Durante la prueba se mide `h < 0` (el brazo entra en la colina, pero no en el cubo) porque el servo va detrás del comando. Con todo el sistema corriendo, MuJoCo va a ~0,4× del tiempo real.

- Modo sensor, lanzamiento completo (0,06 m/s, 40 s, colina de `CBF_ALTURA` = 0,10 y `CBF_SIGMA` = 0,08): holgura mínima real **+27,2 mm**, con la punta subiendo hasta 15,5 cm. Error de la posición estimada: mediana 0,8 mm mientras el sensor ve el cubo. Después de que el cubo pasa bajo la pinza, la predicción se va atrasando (hasta ~7 cm al final de la cinta), y además se sigue publicando hasta unos 2 s después de que el simulador retira el cubo. Las dos cosas ocurren aguas abajo del brazo y no afectan la esquiva. No hubo `not_converged` ni guardas activadas.

## 6. Limitaciones

- El estimador supone que los cubos van centrados en la cinta, que hay un cubo por eco y que la velocidad de la cinta es constante mientras un cubo va tapado.
- Solo simulación. `cbf_tau` depende del seguidor articular de MuJoCo; en el robot real hay que identificarlo otra vez.
- Es una ayuda de planificación, no un sistema de seguridad. No sustituye una parada de emergencia física.
- La colina supone que el brazo llega desde arriba o desde el lado. Un punto que ya está por debajo del centro del cubo y cerca de él queda dentro de la barrera (`h < 0`) y el filtro lo saca hacia arriba.
- `esquivar_cubos_cinta` publica `/ik/desired_pose` directamente. No ejecutarlo junto con `waypoint_manager` cuando este tenga waypoints en ejecución.
