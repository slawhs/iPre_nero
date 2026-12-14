# Teleoperación del Nero real con el Meta Quest

Cadena: `Quest -> pub_pose -> pub_delta_pose -> /delta_pose -> mujoco_ik_pose_node (IK + CBF) -> /control/joint_states -> agx_arm_ctrl (CAN) -> brazo real`.

Para más información sobre el setup del Quest y la app, ver [agilexrobotics/QuestArmTeleop](https://github.com/agilexrobotics/QuestArmTeleop).

### 1. Preparar el Quest (conexión USB)

1. Conectar el Quest al PC por USB, con el modo desarrollador activado, y aceptar la depuración USB dentro del visor.
2. Comprobar que aparece: `adb devices` (debe listar el dispositivo como `device`).
3. La app de teleop (`src/oculus_reader/APK/teleop-debug.apk`) se instala automáticamente la primera vez; si no, `adb install teleop-debug.apk`.

### 2. Activar el CAN del brazo

```bash
cd ~/iPre_nero/src/pyAgxArm/pyAgxArm/scripts/ubuntu
bash can_activate.sh can0 1000000   # pide sudo
ip link show can0                   # debe estar UP
```

Asegurarse de que **no haya otro driver** del brazo corriendo (CBF de la cinta, `nero_can_ctrl`, etc.).

### 3. Lanzar la teleop

```bash
cd ~/iPre_nero
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch oculus_reader teleop_single_nero_real.launch.py start_driver:=true
```

- `start_driver:=true` lanza su propio driver `agx_arm_ctrl` en `can0`. Si en cambio ya está corriendo `ros2 launch nero_ctrl nero_can_ctrl.launch.py fast_mode:=true`, lanzar **sin** `start_driver:=true`.
- Verificar un único driver: `ros2 topic info /feedback/joint_states` → `Publisher count: 1`.
- Al arrancar, el brazo va a la pose inicial de teleop; `pub_delta_pose` se lanza tras `start_delay` (15 s). Se abren RViz y una ventana MuJoCo (gemelo digital, la esfera verde es el objetivo del Quest).

### 4. Uso del control derecho

- **A**: comenzar a teleoperar (toma la pose actual como referencia).
- **B**: detener la teleoperación.
- **Gatillo derecho**: abrir/cerrar la pinza.

### Opciones útiles

```bash
# primera prueba lenta
ros2 launch oculus_reader teleop_single_nero_real.launch.py start_driver:=true max_lin_speed:=0.08 max_lin_accel:=0.3
# sin ir a la pose inicial / sin ventana MuJoCo / sin RViz
... go_to_initial_pose:=false   mujoco_viewer:=false   rviz:=false
# menos temblor: pasa-bajos fijo y zona muerta mayor
... filter_type:=lowpass lowpass_hz:=1.0 pos_deadband:=0.005 rot_deadband_deg:=2.5
```

**Seguridad:** zona despejada y mano en la parada de emergencia física. La CBF impide bajar a la mesa frente al brazo.

