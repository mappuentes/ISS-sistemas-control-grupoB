# optimo: ajuste de un PID con algoritmo genético (versión conjunta del grupo B)

Workspace de ROS 2 Humble que combina lo mejor de las versiones de Marcos, Miguel y
Arturo. Es autónomo: incluye `sim_pkg` y `msgs_control` para poder compilarlo solo o en
Docker.

| Paquete | Qué es |
|---|---|
| `pid_ga_optimo` | Nodo `ga_pid_node`, AG y fitness (los dos últimos sin ROS) |
| `pid_ga_interfaces` | Mensajes `GaConfig` (lanzar el AG) y `GaResult` (resultado) |
| `sim_pkg`, `msgs_control` | Simulador y servicio entregados (en `sim_node.py` solo se añade el import de `format_exc`) |

## Qué se ha tomado de cada versión

| Parte | Origen | Motivo |
|---|---|---|
| Operadores del AG: torneo de 3, cruce BLX-α, mutación gaussiana, 2 élites sin volver a simular | Marcos | Con el mismo fitness fue el más robusto y no empeora al ampliar los rangos |
| Fitness normalizado F = 1/(1+J) que penaliza el error estacionario | Marcos | En el de Miguel el ess casi no pesa (\|ess\|/50) |
| Pesos del fitness configurables | Miguel | |
| Siembra de la población inicial con individuos conocidos | Arturo | Mejora el peor caso (0.9356 → 0.9439 en 20 semillas) sin coste extra |
| Métricas del mejor (O, ess, ts) en el log de cada generación | Arturo | |
| Parámetros en YAML, topics `/ga/run` y `/ga/result`, AG ejecutado fuera del callback | Miguel | Ampliaciones opcionales |
| Niveles de log (`info` por generación, `debug` por individuo) | Miguel | Ampliación opcional |
| Docker y docker-compose | Miguel | Ampliación opcional |
| Tests del AG sin ROS | Miguel | |
| Peticiones por lotes (5) con timeout y reintento | Marcos | La QoS de los servicios guarda 10 mensajes: las ráfagas mayores pierden respuestas |

Añadidos de esta versión:

- **Cambio de parámetros en tiempo real** (ampliación opcional). Todos los parámetros se validan al cambiarlos. `mutation_prob`, `mutation_sigma`, `crossover_prob`, `blx_alpha` y `patience` se aplican al AG en marcha; el resto, en la siguiente ejecución.
- **Perfiles de configuración**: `ga_params` (por defecto), `ga_rapido` y `ga_preciso`.
- **Parada temprana** por estancamiento (`patience`, desactivada por defecto).
- **Tolerancia a la caída del simulador**: el AG se pausa hasta que el simulador vuelve, en vez de puntuar a 0 a los individuos. Ctrl+C detiene el nodo al instante, incluso a mitad de ejecución.

## Compilar y ejecutar

```bash
cd optimo
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch pid_ga_optimo ga_optimo.launch.py                   # simulador + AG
ros2 launch pid_ga_optimo ga_optimo.launch.py log_level:=debug  # muestra cada individuo
ros2 launch pid_ga_optimo ga_optimo.launch.py with_simulator:=false   # simulador ya en marcha
ros2 launch pid_ga_optimo ga_optimo.launch.py \
    params_file:=install/pid_ga_optimo/share/pid_ga_optimo/config/ga_preciso.yaml
```

Para no compilar otra vez `sim_pkg` y `msgs_control` si ya están en `~/ros2_ws`, también se
puede compilar solo lo propio, encima de ese workspace:
`colcon build --packages-select pid_ga_interfaces pid_ga_optimo`.

## Perfiles

| Perfil | Población × generaciones | Simulaciones | Resultado (semilla 42) |
|---|---|---|---|
| `ga_params` | 50 × 40, con siembra | ~1970 | kp=0.4094 ki=0.0724 kd=0.00157, F=0.9638, ts=1.125 |
| `ga_rapido` | 30 × 40, `patience: 8` | ~1150 | F=0.9585, ts=1.219 |
| `ga_preciso` | 100 × 60 | ~5980 | F=0.9639, ts=1.125 |

## Topics y parámetros

```bash
# Lanzar una ejecución (los campos a 0 conservan el valor actual del parámetro)
ros2 topic pub --once /ga/run pid_ga_interfaces/msg/GaConfig \
    "{population_size: 100, generations: 60, seed: 7}"
ros2 topic echo /ga/result

# Cambiar parámetros (en marcha o entre ejecuciones)
ros2 param set /ga_pid_node mutation_prob 0.5      # se aplica al AG en marcha
ros2 param set /ga_pid_node population_size 60     # en la próxima ejecución
ros2 param set /ga_pid_node mutation_prob 1.5      # rechazado: debe estar en [0, 1]
```

Con `run_on_start: false` el nodo arranca sin ejecutar el AG y espera peticiones en
`/ga/run`. Con `exit_after_run: true`, termina tras la primera ejecución.
Los parámetros de tipo float deben escribirse con decimal (`0.5`, no `1`).

## Docker

```bash
docker compose up --build                          # simulador + AG (perfil por defecto)
PROFILE=ga_preciso docker compose up --build
docker compose run --rm ga ros2 topic echo /ga/result
docker compose down
```

La configuración de Docker parte de la de Miguel. Probada con Docker 29.10 y Compose v5.8
en Ubuntu 22.04: da los mismos resultados que en nativo. Para leer topics desde otro
contenedor:

```bash
docker compose run --rm --no-deps ga ros2 topic echo /ga/result
docker compose run --rm --no-deps ga ros2 param set --no-daemon /ga_pid_node mutation_prob 0.5
```

## Tests

```bash
cd src/pid_ga_optimo && python3 -m pytest test/test_genetic.py   # AG y fitness, sin ROS
```

## Notas

- En el simulador, `ki` y `kd` son tiempos (Ti, Td), no ganancias; `ki = 0` desactiva la
  integral, por eso el rango de `ki` empieza en 0.001.
- `ts = 30.09375` indica que la respuesta no se estabiliza. Con esas respuestas,
  overshoot y ess pueden salir negativos o enormes; el fitness lo trata como respuesta rota.
