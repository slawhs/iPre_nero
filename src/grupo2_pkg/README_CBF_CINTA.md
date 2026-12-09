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
| `esquivar_cubos_cinta` | Mantiene esa pose, con las puntas **por debajo** de la cara superior de los cubos (pinch a z = 0,13 m). Se lanza con `transito:=false`. Si se ejecuta solo, por defecto sube primero a z = 0,23 m y luego baja. |

No se lanzan `main_node` ni `can_module` de `nero_ctrl`: en simulación solo mandan el brazo a home, que es justo lo que aquí no se quiere.

Argumentos:

| Argumento | Defecto | |
| --- | --- | --- |
| `cube_speed` | `0.06` | m/s de la cinta (0,015–0,15). |
| `periodo` | `6.0` | s entre cubos (≥ 1,5). |
| `cbf` | `true` | `false`: los cubos chocan con la pinza (para comparar). |
| `demo` | `true` | `false`: no lanza `esquivar_cubos_cinta` (para usar otra rutina). |

Patrulla a lo largo de la cinta (en lugar de pose fija), con `demo:=false` y en otra terminal:

```bash
ros2 run grupo2_pkg esquivar_cubos_cinta --ros-args -p patrulla_y:="[0.0, -0.15]" -p periodo_patrulla:=6.0
```

**No ejecutar en el mismo `ROS_DOMAIN_ID` que otra simulación** (por ejemplo la de la pirámide). Las dos comparten `/feedback/joint_states`, `/control/move_j` e `/ik/desired_pose` y se mueven entre sí. Para usar otro dominio: `export PIRAMIDE_ROS_DOMAIN_ID=77` antes de `source ./entorno_piramide.sh`, en todas las terminales.

## 3. Interfaz de obstáculos

`/cbf/obstaculos` — `std_msgs/Float64MultiArray`, `[x, y, z, vx, vy, vz]` por cubo, marco `base_link`, m y m/s. Una lista vacía significa que no hay cubos. Si no llegan mensajes durante `cbf_timeout_obstaculos`, el filtro se desactiva y avisa.

En el robot real, este tópico lo publicaría un estimador basado en `/proximity` (por ejemplo el ajuste de `InterceptarCubo.ajustar` que ya usa `armar_piramide_cinta`). No forma parte de esta rama.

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

## 6. Limitaciones

- Solo simulación. `cbf_tau` depende del seguidor articular de MuJoCo; en el robot real hay que identificarlo otra vez.
- Es una ayuda de planificación, no un sistema de seguridad. No sustituye una parada de emergencia física.
- La colina supone que el brazo llega desde arriba o desde el lado. Un punto que ya está por debajo del centro del cubo y cerca de él queda dentro de la barrera (`h < 0`) y el filtro lo saca hacia arriba.
- `esquivar_cubos_cinta` publica `/ik/desired_pose` directamente. No ejecutarlo junto con `waypoint_manager` cuando este tenga waypoints en ejecución.
