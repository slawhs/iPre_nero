# Armado de pirámide desde cinta transportadora — NERO

Rama: `feat/armar_piramide` (basada en `feat/ik_control`).

Rutina semiautomática para construir una pirámide de seis cubos de 50 mm (3–2–1) con el brazo AgileX NERO. El operador autoriza cada ciclo; el robot estima la velocidad del cubo mediante el sensor de proximidad, lo intercepta, comprueba el agarre y lo coloca en la pirámide.

**Estado:** armado completo de los seis cubos validado en MuJoCo a una velocidad nominal de cinta de 0,06 m/s, con confirmación entre cubos y dos velocidades del brazo. No se ha validado todavía con el robot físico ni a distintas velocidades de cinta.

## 1. Preparación (una vez)

Se requiere Ubuntu con ROS 2 Jazzy, Python 3.12, `colcon`, las dependencias del workspace NERO y un entorno Python con MuJoCo, NumPy y SciPy. La versión probada de MuJoCo fue 3.11.0. Los siguientes pasos suponen que ROS y las dependencias del proyecto base ya están instalados.

Para obtener la rama en una carpeta nueva (después de su publicación):

```bash
git clone --branch feat/armar_piramide https://github.com/slawhs/iPre_nero.git iPre_nero_piramide
cd iPre_nero_piramide
```

Si ya se tiene el repositorio, se puede usar una copia de trabajo de esta rama. No es necesario cambiar ni sobrescribir otras ramas con trabajo en curso.

Si aún no existe `~/mujoco-env`, crear el entorno (omitir si ya está configurado):

```bash
python3 -m venv --system-site-packages ~/mujoco-env
source ~/mujoco-env/bin/activate
python3 -m pip install 'mujoco==3.11.0' numpy scipy
```

Desde la raíz del repositorio:

```bash
source ./entorno_piramide.sh
python3 -c "import mujoco, numpy, scipy, rclpy; print('Dependencias OK')"
colcon build --symlink-install --base-paths src --packages-up-to nero_ctrl agx_arm_description grupo2_pkg
source install/setup.bash
```

El script configura el entorno virtual, ROS Jazzy, el workspace (si ya está compilado), `PYTHONPATH`, `ROS_DOMAIN_ID=42`, descubrimiento local y `NERO_MUJOCO_DIR`. Si el entorno virtual tiene otra ruta, usar `source ./entorno_piramide.sh /ruta/al/entorno` en todas las terminales. Usar terminales nuevas, sin otros workspaces ROS cargados. Si se usa otro dominio, definir `PIRAMIDE_ROS_DOMAIN_ID` con el mismo valor en todas las terminales antes de cargar el script.

## 2. Simulación de la pirámide completa

**Mantener desconectado el brazo físico.** Abrir tres terminales normales de Ubuntu, entrar a la raíz de esta copia del repositorio y ejecutar `source ./entorno_piramide.sh` en cada una.

### Terminal 1 — MuJoCo

```bash
ros2 launch grupo2_pkg simulacion_piramide_cinta.launch.py cube_speed:=0.06
```

Esperar a que aparezca la escena y se inicien `ik_nero` y `waypoint_manager`.

### Terminal 2 — Rutina de armado

```bash
ros2 run grupo2_pkg armar_piramide_cinta --ros-args -p simular_cinta:=true
```

Por defecto: cubos 1 a 6, agarre habilitado y pausa entre cubos. El nodo se registra como `/armar_piramide`.

### Terminal 3 — Confirmación del operador

```bash
ros2 topic pub --once /piramide/continuar std_msgs/msg/Empty '{}'
```

Ejecutar una vez cuando el nodo indique `Esperando /piramide/continuar`. Repetir el mismo comando después de cada cubo, cuando solicite la siguiente confirmación (seis confirmaciones en total).

El simulador genera automáticamente un cubo cuando el brazo está preparado sobre la cinta. No cargar cubos manualmente durante esta prueba. El ciclo termina con `RUTINA DE CINTA Y PIRAMIDE TERMINADA`.

Para repetir la prueba, detener la rutina si sigue activa y reiniciar MuJoCo para limpiar la escena.

## 3. Pruebas y parámetros opcionales

Prueba de un solo cubo con sensor y agarre:

```bash
ros2 run grupo2_pkg armar_piramide_cinta --ros-args -p simular_cinta:=true -p ultimo_cubo:=1
```

Prueba de trayectorias sin interceptación ni agarre efectivo:

```bash
ros2 run grupo2_pkg armar_piramide_cinta --ros-args -p solo_movimientos:=true -p ultimo_cubo:=1
```

En ambos casos se necesita la confirmación de la terminal 3. En modo `solo_movimientos` es normal que no aparezca un cubo automáticamente.

| Parámetro ROS | Valor por defecto | Descripción |
| --- | --- | --- |
| `simular_cinta` | `false` | Activa la carga automática y el ajuste de velocidad de MuJoCo cuando es `true`. |
| `primer_cubo` | `1` | Primer cubo de la secuencia. En simulación automática comenzar en 1. |
| `ultimo_cubo` | `6` | Último cubo. |
| `pausa_entre_cubos` | `true` | Espera autorización antes de cada nuevo ciclo. |
| `solo_movimientos` | `false` | Permite probar trayectorias sin interceptación ni agarre efectivo. |

No es necesario cambiar los parámetros geométricos para repetir el montaje validado.

## 4. Configuración del montaje

La configuración principal está en `src/grupo2_pkg/grupo2_pkg/armar_piramide_cinta.py`. Las posiciones de la pirámide se mantienen en `armar_piramide.py`, en la misma carpeta.

| Variable | Valor validado | Función |
| --- | ---: | --- |
| `CINTA_X` | -0,20 m | Eje de la cinta. |
| `CINTA_Z` | 0,064 m | Altura de la banda. |
| `Y_ENCUENTRO` | -0,35 m | Punto fijo de recogida. |
| `SENSOR_Y` | -0,9885 m | Sensor a 9 cm del extremo posterior de la cinta (según el modelo). |
| `Y_MAX_MEDIDA` | -0,39 m | Límite de posición aceptada en la medición, 4 cm antes del encuentro. |
| `Z_TRANSITO_CINTA` | 0,230 m | Altura de tránsito. |
| `ALTURA_SOBREVUELO` | 0,050 m | Separación vertical para la espera de recogida. |
| `T_BAJADA` | 3,0 s | Tiempo estimado para la bajada. |
| `MARGEN` | 0,30 s | Margen de anticipación. |
| `VELOCIDAD_RAPIDA` | 1,2 rad/s | Límite articular del simulador durante los movimientos generales. |
| `VELOCIDAD_PRECISION` | 0,8 rad/s | Límite articular del simulador durante colocación y retirada vertical. |

La velocidad de la cinta se establece con `cube_speed` en el lanzamiento; el valor probado es 0,06 m/s. Las velocidades del brazo anteriores son exclusivamente para MuJoCo; el servicio del simulador acepta valores entre 0,1 y 1,2 rad/s. No son ajustes de velocidad del hardware.

El sensor simulado está en `scene_nero_piramide_cinta.xml`. Si se mueve, actualizar también `SENSOR_Y` en el nodo. Los valores están expresados respecto al marco `base_link`.

## 5. Funcionamiento y archivos principales

La confirmación del operador habilita un ciclo. El brazo abre la pinza y se posiciona sobre la cinta. Después limpia el historial del estimador y espera mediciones válidas de `/proximity` (`sensor_msgs/msg/Range`). Se reutiliza la función `InterceptarCubo.ajustar` para estimar la velocidad. Con la posición y velocidad estimadas se predice el instante de llegada al punto fijo de recogida; la velocidad nominal de la cinta no se usa directamente en ese cálculo. La rutina cierra la pinza, verifica el agarre, transporta el cubo y lo coloca con velocidad reducida. Luego espera la confirmación del siguiente ciclo.

Flujo de control: `armar_piramide_cinta` → `/commands/waypoints` → `waypoint_manager` → `/ik/desired_pose` → `ik_nero` → `/control/move_j`.

| Archivo (relativo a la raíz) | Función |
| --- | --- |
| `src/grupo2_pkg/grupo2_pkg/armar_piramide_cinta.py` | Interceptación y ciclo de armado desde cinta. |
| `src/grupo2_pkg/grupo2_pkg/armar_piramide.py` | Rutina original de pirámide y configuración de sus destinos. |
| `src/grupo2_pkg/launch/simulacion_piramide_cinta.launch.py` | Arranque de la escena y controladores de simulación. |
| `src/agx_arm_description/scripts/mujoco_piramide_cinta.py` | Carga, avance de los cubos, sensor simulado y velocidades del brazo. |
| `src/mujoco/agilex_arm/agilex_nero/scene_nero_piramide_cinta.xml` | Escena completa con seis cubos y sensor. |
| `src/mujoco/agilex_arm/agilex_nero/cinta_piramide_real.xml` | Geometría de la cinta basada en el montaje del equipo. |

Se reutilizan los nodos originales `ik_nero` y `waypoint_manager`. No ejecutar simultáneamente `interceptar_cubo`, `recoger_cubo` u otra rutina que envíe waypoints al mismo controlador.

## 6. Alimentación manual y robot físico

El modo físico previsto utiliza `simular_cinta=false`, sin generación automática de cubos ni control de velocidad del simulador. No se controla el motor de la cinta desde esta rutina. La confirmación entre cubos es deliberada: permite que el operador decida cuándo iniciar cada ciclo, sin imponer un intervalo fijo entre cubos.

En la implementación base, una vez que el brazo está en sobrevuelo y empieza a medir, `TIMEOUT_CUBO` limita la espera a 45 s. Si se necesita una espera más larga después de habilitar un ciclo, revisar esta constante. La espera de confirmación no tiene ese límite. El filtro de velocidad y la confirmación no constituyen detección de personas ni un sistema de seguridad.

La alimentación manual puede ensayarse **en simulación** ejecutando el nodo con `simular_cinta=false` y, cuando se indique `Pinza sobre la cinta. Esperando cubo en /proximity.`, publicando un cubo:

```bash
ros2 topic pub --once /piramide/cargar_cinta std_msgs/msg/UInt8 '{data: 1}'
```

Repetir para los números 2 a 6, uno por ciclo y tras su confirmación. En este modo no se solicitan los cambios de velocidad de MuJoCo desde la rutina; es una prueba distinta de la simulación automática validada.

Antes de conectar el hardware se debe calibrar el sensor real (posición, dirección, alcance y cono de detección), el marco del robot, la geometría del agarre, tiempos, límites de movimiento y velocidades físicas. Alimentar un solo cubo por ciclo, desde fuera del espacio de movimiento del brazo y sin introducir manos en la zona de detección mientras la interceptación esté habilitada. Disponer de una parada de emergencia física independiente. La prueba completa en MuJoCo no sustituye estas validaciones.

## 7. Diagnóstico y parada

| Síntoma | Comprobación |
| --- | --- |
| `No module named 'mujoco'` | Cargar `entorno_piramide.sh` y comprobar el import de MuJoCo. |
| `Duplicate package names` | Compilar desde la raíz de la copia correcta, con `--base-paths src`. |
| `Waiting for at least 1 matching subscription` | Comprobar `ros2 node list`, mismo dominio y que el nodo espere confirmación. |
| No aparece el cubo | Comprobar que se ejecuta con `simular_cinta:=true`, no en modo `solo_movimientos`, y que llegó a sobrevuelo. |
| Fallo de agarre o interceptación | Revisar `Intercepcion`, `Bajada real`, `Prediccion al bajar` y el mensaje `RUTINA ABORTADA`. No eliminar restricciones del controlador. |

Para ver el sensor y los nodos:

```bash
ros2 topic echo /proximity --field range
ros2 node list
```

Parada por software (no sustituye a una parada de emergencia física):

```bash
ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
```

Para finalizar la sesión, detener los procesos con `Ctrl+C` en sus terminales.
