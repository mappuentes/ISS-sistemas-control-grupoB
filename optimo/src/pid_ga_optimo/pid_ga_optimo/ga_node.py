"""Nodo ga_pid_node (versión óptima del grupo B): ajusta un PID con un AG.

- Cliente del servicio /serv/sim_pid (msgs_control/srv/SimPID). Las peticiones
  se envían por lotes con timeout y reintento (Marcos): la QoS de los
  servicios guarda 10 mensajes y las ráfagas mayores pierden respuestas.
- Topic /ga/run (pid_ga_interfaces/msg/GaConfig): lanza una ejecución con esa
  configuración; el AG se ejecuta fuera del callback (Miguel).
- Topic /ga/result (pid_ga_interfaces/msg/GaResult): resultado de cada ejecución.
- Parámetros validados al cambiarlos; mutación, cruce y paciencia se aplican
  en tiempo real al AG en marcha, el resto en la siguiente ejecución.
"""
import csv
import math
import os

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node

from msgs_control.srv import SimPID
from pid_ga_interfaces.msg import GaConfig, GaResult
from pid_ga_optimo.fitness import compute_fitness
from pid_ga_optimo.genetic import GeneticAlgorithm

# Parámetros que se aplican al AG mientras se ejecuta (nombre ROS -> atributo del AG)
LIVE_PARAMS = {'crossover_prob': 'crossover_prob', 'mutation_prob': 'mutation_prob',
               'mutation_sigma': 'mutation_sigma', 'blx_alpha': 'blx_alpha',
               'patience': 'patience'}
QOS_DEPTH = 10   # historial de la QoS por defecto de los servicios


class GaPidNode(Node):
    def __init__(self):
        super().__init__('ga_pid_node')

        # ---- Parámetros (valores por defecto; se sobrescriben con config/*.yaml)
        defaults = {
            'service_name': '/serv/sim_pid',
            'run_topic': '/ga/run',
            'result_topic': '/ga/result',
            'run_on_start': True,          # ejecutar una vez al arrancar
            'exit_after_run': False,       # terminar el nodo tras esa ejecución
            'history_csv': 'ga_history.csv',   # '' para no guardar el histórico
            # Algoritmo genético
            'population_size': 50,
            'generations': 40,
            'elitism': 2,
            'tournament_size': 3,
            'crossover_prob': 0.9,
            'blx_alpha': 0.3,
            'mutation_prob': 0.3,
            'mutation_sigma': 0.15,
            'patience': 0,
            'seed': 42,
            'kp_range': [0.01, 2.0],
            'ki_range': [0.001, 0.5],
            'kd_range': [0.0, 0.05],
            # Individuos sembrados en la población inicial: [kp, ki, kd, kp, ki, kd, ...]
            'seed_population': True,
            'initial_individuals': [0.5, 0.008, 0.0, 0.42188, 0.015, 0.002],
            # Fitness: pesos de overshoot, ess, ts, d
            'weights': [1.0, 2.0, 1.0, 0.5],
            # Comunicación con el simulador
            'max_in_flight': 5,
            'request_timeout': 2.0,
            'max_retries': 3,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.add_on_set_parameters_callback(self.on_set_parameters)

        self.ga = None                  # AG en ejecución (para los cambios en tiempo real)
        self.pending_config = None      # configuración recibida por /ga/run, aún sin ejecutar
        self.weights = list(self.param('weights'))

        # ---- Cliente del servicio del simulador
        self.cli = self.create_client(SimPID, self.param('service_name'))
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"Esperando al servicio {self.param('service_name')}...")
        self.get_logger().info('Servicio disponible')

        # ---- Topics
        self.create_subscription(GaConfig, self.param('run_topic'), self.on_run_request, 10)
        self.result_pub = self.create_publisher(GaResult, self.param('result_topic'), 10)

    def param(self, name):
        return self.get_parameter(name).value

    # ---------- servidor de parámetros ----------
    def on_set_parameters(self, params):
        """Valida los cambios de parámetros y aplica en caliente los de LIVE_PARAMS."""
        for p in params:
            error = self._validate(p.name, p.value)
            if error:
                self.get_logger().warn(f'Parámetro {p.name}={p.value} rechazado: {error}')
                return SetParametersResult(successful=False, reason=error)
        for p in params:
            if self.ga is not None and p.name in LIVE_PARAMS:
                setattr(self.ga, LIVE_PARAMS[p.name], p.value)
                self.get_logger().info(f'{p.name}={p.value} aplicado al AG en marcha')
            else:
                self.get_logger().info(f'{p.name}={p.value} (se usará en la próxima ejecución)')
        return SetParametersResult(successful=True)

    @staticmethod
    def _validate(name, value):
        """Devuelve un mensaje de error o None si el valor es válido."""
        if name in ('crossover_prob', 'mutation_prob') and not 0.0 <= value <= 1.0:
            return 'debe estar en [0, 1]'
        if name in ('mutation_sigma', 'blx_alpha', 'request_timeout') and value <= 0.0:
            return 'debe ser positivo'
        if name in ('population_size', 'generations') and value < 1:
            return 'debe ser >= 1'
        if name in ('elitism', 'patience', 'max_retries') and value < 0:
            return 'no puede ser negativo'
        if name == 'tournament_size' and value < 1:
            return 'debe ser >= 1'
        if name == 'max_in_flight' and not 1 <= value <= QOS_DEPTH:
            return f'debe estar en [1, {QOS_DEPTH}] (profundidad de la QoS del servicio)'
        if name.endswith('_range') and (len(value) != 2 or value[0] >= value[1]):
            return 'debe ser [min, max] con min < max'
        if name == 'weights' and (len(value) != 4 or min(value) < 0):
            return 'debe tener 4 pesos no negativos: overshoot, ess, ts, d'
        if name == 'initial_individuals' and len(value) % 3:
            return 'debe tener un múltiplo de 3 valores (kp, ki, kd)'
        return None

    # ---------- configuración ----------
    def config_from_params(self):
        """Configuración completa a partir de los parámetros del nodo."""
        names = ('population_size', 'generations', 'elitism', 'tournament_size',
                 'crossover_prob', 'blx_alpha', 'mutation_prob', 'mutation_sigma',
                 'patience', 'seed', 'kp_range', 'ki_range', 'kd_range', 'weights')
        cfg = {n: self.param(n) for n in names}
        flat = list(self.param('initial_individuals')) if self.param('seed_population') else []
        cfg['initial_individuals'] = [flat[i:i + 3] for i in range(0, len(flat), 3)]
        return cfg

    def config_from_msg(self, msg):
        """Mezcla el mensaje con los parámetros: los campos a 0 conservan el valor actual."""
        cfg = self.config_from_params()
        fields = {'population_size': 'population_size', 'generations': 'generations',
                  'elitism': 'elitism', 'tournament_size': 'tournament_size',
                  'crossover_prob': 'crossover_prob', 'mutation_prob': 'mutation_prob',
                  'mutation_sigma': 'mutation_sigma', 'patience': 'patience', 'seed': 'seed'}
        for field, key in fields.items():
            value = getattr(msg, field)
            if value > 0:
                cfg[key] = value
        for field in ('kp_range', 'ki_range', 'kd_range', 'weights'):
            value = list(getattr(msg, field))
            if any(v != 0.0 for v in value):
                cfg[field] = value
        # Se valida igual que un cambio de parámetros (los individuos ya vienen agrupados)
        for name, value in cfg.items():
            error = None if name == 'initial_individuals' else self._validate(name, value)
            if error:
                raise ValueError(f'{name}={value}: {error}')
        return cfg

    # ---------- callback del topic /ga/run ----------
    def on_run_request(self, msg):
        """Solo guarda la petición: hacer spin dentro de un callback bloquearía el ejecutor."""
        try:
            cfg = self.config_from_msg(msg)
        except ValueError as e:
            self.get_logger().error(f'Petición en /ga/run rechazada: {e}')
            return
        if self.ga is not None:
            self.get_logger().warn('Hay una ejecución en marcha; la petición se ejecutará después.')
        elif self.pending_config is not None:
            self.get_logger().warn('Ya había una ejecución pendiente; se sustituye por la nueva.')
        self.pending_config = cfg
        self.get_logger().info(f'Petición recibida en /ga/run: {cfg}')

    # ---------- evaluación ----------
    def simulate(self, kp, ki, kd):
        """Envía una petición al simulador y devuelve el Future (llamada asíncrona)."""
        req = SimPID.Request()
        req.kp = float(kp)
        req.ki = float(ki)
        req.kd = float(kd)
        return self.cli.call_async(req)

    def _wait_response(self, ind, future):
        """Espera la respuesta de `future`; si no llega, reenvía la petición.

        Devuelve la respuesta, o None si se agotan los reintentos.
        """
        retries = self.param('max_retries')
        for attempt in range(1, retries + 2):
            rclpy.spin_until_future_complete(
                self, future, timeout_sec=self.param('request_timeout'))
            if not rclpy.ok():           # Ctrl+C: el spin vuelve al instante, hay que salir
                raise KeyboardInterrupt
            if future.done():
                return future.result()
            self.cli.remove_pending_request(future)
            self._wait_for_simulator()
            if attempt > retries:
                break
            self.get_logger().warn(f'Respuesta perdida para {ind} (reintento {attempt}/{retries})')
            future = self.simulate(*ind)
        return None

    def _wait_for_simulator(self):
        """Si el simulador ha caído, espera a que vuelva en vez de puntuar individuos a 0."""
        if self.cli.service_is_ready():
            return
        self.get_logger().error('El simulador no responde: AG en pausa hasta que vuelva')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            if not rclpy.ok():
                raise KeyboardInterrupt
        self.get_logger().info('Simulador disponible de nuevo: se reanuda el AG')

    def evaluate_population(self, individuals):
        """Evalúa una lista de individuos [kp, ki, kd] en lotes de max_in_flight.

        Devuelve una lista de (fitness, (overshoot, d, ess, ts)).
        """
        batch_size = self.param('max_in_flight')
        results = []
        for start in range(0, len(individuals), batch_size):
            batch = individuals[start:start + batch_size]
            futures = [self.simulate(*ind) for ind in batch]
            for ind, future in zip(batch, futures):
                res = self._wait_response(ind, future)
                if res is None:
                    self.get_logger().error(f'Sin respuesta para {ind}; fitness = 0')
                    results.append((0.0, (math.nan,) * 4))
                    continue
                metrics = (res.overshoot, res.d, res.ess, res.ts)
                fit = compute_fitness(*metrics, weights=self.weights)
                self.get_logger().debug(
                    f'kp={ind[0]:.4f} ki={ind[1]:.4f} kd={ind[2]:.5f} -> '
                    f'O={res.overshoot:.4f} d={res.d:.4f} ess={res.ess:.4f} '
                    f'ts={res.ts:.3f} F={fit:.4f}')
                results.append((fit, metrics))
        return results

    def log_generation(self, stats):
        """Callback del AG: resumen de cada generación con las métricas del mejor."""
        kp, ki, kd = stats['best_individual']
        o, d, ess, ts = stats['best_info']
        self.get_logger().info(
            f"Gen {stats['generation']:2d} | mejor F={stats['best_fitness']:.4f} "
            f"media F={stats['mean_fitness']:.4f} | kp={kp:.4f} ki={ki:.4f} kd={kd:.5f} "
            f'| O={o:.4f} ess={ess:.4f} ts={ts:.3f}')

    # ---------- una ejecución completa ----------
    def run_ga(self, cfg):
        self.weights = list(cfg['weights'])
        self.ga = GeneticAlgorithm(
            self.evaluate_population,
            bounds=[cfg['kp_range'], cfg['ki_range'], cfg['kd_range']],
            pop_size=cfg['population_size'], n_generations=cfg['generations'],
            n_elite=cfg['elitism'], tournament_k=cfg['tournament_size'],
            crossover_prob=cfg['crossover_prob'], blx_alpha=cfg['blx_alpha'],
            mutation_prob=cfg['mutation_prob'], mutation_sigma=cfg['mutation_sigma'],
            patience=cfg['patience'], initial_individuals=cfg['initial_individuals'],
            seed=cfg['seed'])
        try:
            result = self.ga.run(on_generation=self.log_generation)
        finally:
            self.ga = None

        kp, ki, kd = result['best_individual']
        overshoot, d, ess, ts = result['best_info']
        self.get_logger().info('=== Resultado final ===')
        self.get_logger().info(
            f"Mejores ganancias: kp={kp:.4f} ki={ki:.4f} kd={kd:.5f} "
            f"| fitness={result['best_fitness']:.4f}")
        self.get_logger().info(
            f'Respuesta: overshoot={overshoot:.4f} d={d:.4f} ess={ess:.4f} ts={ts:.3f} '
            f"| simulaciones: {result['evaluations']} "
            f"| generaciones: {result['generations_run']}")

        msg = GaResult()
        msg.kp, msg.ki, msg.kd = float(kp), float(ki), float(kd)
        msg.fitness = float(result['best_fitness'])
        msg.overshoot, msg.d, msg.ess, msg.ts = (float(v) for v in result['best_info'])
        msg.evaluations = int(result['evaluations'])
        msg.best_fitness_history = [float(h['best_fitness']) for h in result['history']]
        self.result_pub.publish(msg)

        path = self.param('history_csv')
        if path:
            path = os.path.abspath(path)
            save_history(result['history'], path)
            self.get_logger().info(f'Histórico guardado en {path}')
        return result


def save_history(history, path):
    """Guarda la evolución del AG en un CSV (útil para las gráficas de la memoria)."""
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['generation', 'best_fitness', 'mean_fitness', 'kp', 'ki', 'kd',
                         'overshoot', 'd', 'ess', 'ts', 'evaluations'])
        for h in history:
            writer.writerow([h['generation'], h['best_fitness'], h['mean_fitness'],
                             *h['best_individual'], *h['best_info'], h['evaluations']])


def main(args=None):
    node = None
    try:
        rclpy.init(args=args)
        node = GaPidNode()
        if node.param('run_on_start'):
            node.pending_config = node.config_from_params()   # primera ejecución con el YAML
        else:
            node.get_logger().info(
                f"Listo. Publica un GaConfig en {node.param('run_topic')} para lanzar el AG.")

        # Bucle principal: atiende mensajes y ejecuta el AG FUERA de los callbacks
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.pending_config is not None:
                cfg, node.pending_config = node.pending_config, None
                node.run_ga(cfg)
                if node.param('exit_after_run'):
                    break
                node.get_logger().info(
                    f"Esperando nuevas peticiones en {node.param('run_topic')}...")
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
