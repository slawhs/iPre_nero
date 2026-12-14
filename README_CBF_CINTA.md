# CBF sobre la cinta con el brazo Nero real: cómo ejecutarlo

Pasos para lanzar en el brazo real los dos modos de la CBF de la cinta:

- **Normal** (`cbf_cinta_real.launch.py`): la pinza espera sobre la cinta y sube para esquivar los cubos.
- **Barrido** (`cbf_cinta_real_barrido.launch.py`): la pinza recorre la cinta de lado a lado a velocidad constante y esquiva los cubos.

La teoría de la CBF y los detalles de cada nodo están en `src/grupo2_pkg/README_CBF_CINTA.md`.

## 1. Compilar (solo la primera vez o tras cambios)

```bash
cd ~/iPre_nero
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-up-to grupo2_pkg agx_arm_description
source install/setup.bash
```

## 2. Activar el CAN del brazo

Con el brazo encendido y el adaptador USB-CAN conectado:

```bash
cd ~/iPre_nero/src/pyAgxArm/pyAgxArm/scripts/ubuntu
bash can_activate.sh can0 1000000      # pide sudo
ip link show can0                      # debe aparecer UP
candump -tz can0                       # opcional: debe llegar tráfico del brazo (Ctrl+C para salir)
```

El CAN se desactiva al desconectar el adaptador o reiniciar el PC; en ese caso hay que repetir este paso.

## 3. Conectar el sensor (solo con `obstaculos:=sensor`)

Conectar el Arduino del sensor de proximidad por USB y ver en qué puerto aparece:

```bash
ls /dev/ttyACM* /dev/ttyUSB*
```

Por defecto se usa `/dev/ttyACM0`; si es otro, pasarlo con `sensor_port:=...`.

## 4. Comprobaciones antes de lanzar

- **Ningún otro driver del brazo corriendo** (teleop, `nero_can_ctrl`, otra ventana con la CBF). Cerrar todo lo anterior.
- Zona despejada y mano en la parada de emergencia física.

## 5. Lanzar

En una terminal nueva:

```bash
cd ~/iPre_nero
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

### Modo normal

```bash
ros2 launch grupo2_pkg cbf_cinta_real.launch.py                                            # sin cubos: solo moverse
ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=virtual                        # cubos virtuales
ros2 launch grupo2_pkg cbf_cinta_real.launch.py obstaculos:=sensor sensor_port:=/dev/ttyACM0   # cubos reales
```

### Modo barrido

```bash
ros2 launch grupo2_pkg cbf_cinta_real_barrido.launch.py obstaculos:=sensor sensor_port:=/dev/ttyACM0
```

Argumentos propios del barrido: `y_min` / `y_max` (extremos, por defecto ±0.15 m) y `v_barrido` (velocidad, por defecto 0.03 m/s).

### Qué pasa al lanzar

1. Se levanta el driver `agx_arm_ctrl` en `can0` y, si `visor:=true` (por defecto), un gemelo digital en MuJoCo que solo dibuja.
2. Tras `start_delay` (8 s) arrancan la IK con CBF y la demo: el brazo va primero a la pose de tránsito sobre la cinta con una orden planificada al 20 % de velocidad, y después empieza a esquivar (o barrer).

Comprobar que solo hay un driver:

```bash
ros2 topic info /feedback/joint_states    # Publisher count: 1
```

## 6. Detener

- `Ctrl+C` en la terminal del launch.
- Parada por software (en otra terminal con los `source` hechos):

  ```bash
  ros2 topic pub --once /commands/estop std_msgs/msg/Empty '{}'
  ros2 service call /emergency_stop std_srvs/srv/Empty
  ```

## Argumentos útiles (ambos launch)

| Argumento | Por defecto | Uso |
| --- | --- | --- |
| `obstaculos` | `ninguno` | `ninguno`, `virtual` o `sensor` |
| `sensor_port` | `/dev/ttyACM0` | Puerto del Arduino del sensor |
| `sensor_y` | `-0.4885` | Posición y del sensor respecto a `base_link` [m], medida en el montaje |
| `z_espera` | `0.13` | Altura de espera de la pinza [m]; en primeras pruebas, más alto (p. ej. `0.20`) |
| `max_joint_speed` / `max_joint_accel` | `0.3` / `1.0` | Límites del comando articular |
| `visor` | `true` | Abrir el gemelo digital en MuJoCo |
| `start_driver` | `true` | `false` para usar un driver ya corriendo (en `fast_mode`) |
| `can_port` | `can0` | Interfaz CAN del brazo |
