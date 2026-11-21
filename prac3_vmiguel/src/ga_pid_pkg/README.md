# ga_pid_pkg

Ajuste de un PID mediante algoritmo genético. El nodo `ga_pid_node` llama al
servicio `/serv/sim_pid` (msgs_control/srv/SimPID) del paquete `sim_pkg` una vez
por individuo y usa la respuesta (overshoot, d, ess, ts) para calcular el fitness.

## Instalación
```bash
cd ~/ros2_ws/src            # junto a sim_pkg y msgs_control
cp -r /ruta/ga_pid_pkg .
cd ~/ros2_ws
colcon build
source install/setup.bash
```

## Ejecución
```bash
ros2 launch ga_pid_pkg ga_pid.launch.py                     # simulador + GA
ros2 launch ga_pid_pkg ga_pid.launch.py log_level:=debug    # muestra cada individuo
ros2 launch ga_pid_pkg ga_pid.launch.py params_file:=/ruta/otra_config.yaml
```
O por separado: `ros2 run sim_pkg simulator` y en otra terminal
`ros2 run ga_pid_pkg ga_node --ros-args --params-file install/ga_pid_pkg/share/ga_pid_pkg/config/ga_params.yaml`.

## Estructura
- `ga_pid_pkg/genetic.py`: algoritmo genético, sin dependencias de ROS.
- `ga_pid_pkg/ga_node.py`: nodo ROS 2, cliente del servicio y fitness.
- `config/ga_params.yaml`: parámetros del GA, rangos y pesos del fitness.
- `launch/ga_pid.launch.py`: lanza simulador y nodo.
- `test/test_genetic.py`: prueba del GA sin ROS (`python3 -m pytest test`).
