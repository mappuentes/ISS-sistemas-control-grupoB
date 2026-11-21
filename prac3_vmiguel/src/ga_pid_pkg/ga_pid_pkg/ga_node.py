"""
Nodo ga_pid_node: ajusta un PID con un algoritmo genético.

- Cliente del servicio /serv/sim_pid (msgs_control/srv/SimPID): por cada
  individuo envía kp, ki, kd y recibe overshoot, d, ess, ts.
- Suscriptor del topic /ga/run (ga_interfaces/msg/GaConfig): cada mensaje
  lanza una nueva ejecución del genético con esa configuración.
- Publicador del topic /ga/result (ga_interfaces/msg/GaResult): publica las
  mejores ganancias y la evolución del fitness al terminar cada ejecución.
"""
import math

import rclpy
from rclpy.node import Node

from msgs_control.srv import SimPID
from ga_interfaces.msg import GaConfig, GaResult
from ga_pid_pkg.genetic import GeneticAlgorithm

# Constantes del simulador sim_pkg (ver sim_pkg/utils/Performance.py)
TS_MAX = 321 * 30 / 320   # Ts que devuelve el simulador cuando NO se estabiliza (30.09375)
REF = 50.0                # velocidad de referencia fija del simulador (rad/s)
PENALTY = 10.0            # fitness de una respuesta inestable o inválida


class GaPidNode(Node):
    def __init__(self):
        super().__init__('ga_pid_node')

        # ---- Parámetros (valores por defecto; se sobrescriben con config/ga_params.yaml)
        self.declare_parameter('service_name', '/serv/sim_pid')
        self.declare_parameter('run_topic', '/ga/run')
        self.declare_parameter('result_topic', '/ga/result')
        self.declare_parameter('run_on_start', True)
        self.declare_parameter('population_size', 100)
        self.declare_parameter('generations', 60)
        self.declare_parameter('mutation_rate', 0.1)
        self.declare_parameter('crossover_rate', 0.6)
        self.declare_parameter('tournament_size', 4)
        self.declare_parameter('elitism', 2)
        self.declare_parameter('seed', 42)
        self.declare_parameter('kp_range', [0.0, 1.0])
        self.declare_parameter('ki_range', [0.01, 1.0])
        self.declare_parameter('kd_range', [0.0, 0.01])
        # pesos del fitness: ts, d, overshoot, ess
        self.declare_parameter('weights', [1.0, 0.1, 1.0, 1.0])
        self.declare_parameter('call_timeout', 10.0)

        self.timeout = float(self.param('call_timeout'))
        self.weights = list(self.param('weights'))
        self.pending_config = None      # configuración recibida por /ga/run, aún sin ejecutar

        # ---- Cliente del servicio del simulador
        self.client = self.create_client(SimPID, self.param('service_name'))
        while not self.client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(f"Esperando al servicio {self.param('service_name')}...")

        # ---- Topics
        self.create_subscription(GaConfig, self.param('run_topic'), self.on_run_request, 10)
        self.result_pub = self.create_publisher(GaResult, self.param('result_topic'), 10)

        self.get_logger().info(
            f"Listo. Publica un GaConfig en {self.param('run_topic')} para lanzar el genético.")

    def param(self, name):
        return self.get_parameter(name).value

    # ---------- configuración ----------
    def config_from_params(self):
        """Configuración completa a partir de los parámetros del nodo (YAML)."""
        return {
            'population_size': int(self.param('population_size')),
            'generations': int(self.param('generations')),
            'mutation_rate': float(self.param('mutation_rate')),
            'crossover_rate': float(self.param('crossover_rate')),
            'tournament_size': int(self.param('tournament_size')),
            'kp_range': list(self.param('kp_range')),
            'ki_range': list(self.param('ki_range')),
            'kd_range': list(self.param('kd_range')),
            'weights': list(self.param('weights')),
        }

    def config_from_msg(self, msg):
        """Mezcla el mensaje con los parámetros: los campos a 0 toman el valor del YAML."""
        cfg = self.config_from_params()
        for field in ('population_size', 'generations', 'tournament_size',
                      'mutation_rate', 'crossover_rate'):
            value = getattr(msg, field)
            if value > 0:
                cfg[field] = value
        for field in ('kp_range', 'ki_range', 'kd_range', 'weights'):
            value = list(getattr(msg, field))
            if any(v != 0.0 for v in value):
                cfg[field] = value
        return cfg

    # ---------- callback del topic /ga/run ----------
    def on_run_request(self, msg):
        """
        Solo GUARDA la petición. El genético no se ejecuta aquí dentro: cada
        evaluación espera la respuesta del servicio haciendo spin, y hacer spin
        dentro de un callback del mismo nodo bloquea el ejecutor.
        """
        if self.pending_config is not None:
            self.get_logger().warn('Ya había una ejecución pendiente; se sustituye por la nueva.')
        self.pending_config = self.config_from_msg(msg)
        self.get_logger().info(f'Petición recibida en /ga/run: {self.pending_config}')

    # ---------- fitness ----------
    def fitness(self, resp):
        """
        F = w_ts*Ts/TS_MAX + w_d*min(|d|, 1) + w_o*|O| + w_ess*|Ess|/REF   (se minimiza)

        Cada índice se normaliza a una escala parecida (0..1) para que ninguno
        anule a los demás:
          - Ts va de 0 a 30.09 en el simulador -> se divide por TS_MAX.
          - O ya es una fracción del valor estacionario (0.05 = 5 %).
          - d se satura a 1: con overshoot casi nulo el simulador da d enormes
            (p. ej. 20) que no significan nada.
          - Ess viene con signo y en rad/s -> valor absoluto y fracción de la referencia.
        Penalización fija (10) si la respuesta no se estabiliza (Ts = TS_MAX) o si
        el overshoot es negativo: ocurre cuando la velocidad diverge a valores
        negativos y, sin este filtro, el fitness sale NEGATIVO y el genético
        elegiría un controlador inestable.
        """
        o, d, ess, ts = resp.overshoot, resp.d, resp.ess, resp.ts
        if not all(math.isfinite(v) for v in (o, d, ess, ts)):
            return PENALTY
        if ts >= TS_MAX or o < 0:
            return PENALTY
        w_ts, w_d, w_o, w_ess = self.weights
        return (w_ts * ts / TS_MAX + w_d * min(abs(d), 1.0)
                + w_o * abs(o) + w_ess * abs(ess) / REF)

    # ---------- evaluación de una población ----------
    def evaluate_population(self, population):
        """
        Evalúa los individuos UNO A UNO: envía la petición con call_async y
        hace spin hasta recibir la respuesta antes de enviar la siguiente.

        - Se usa call_async + spin_until_future_complete y no call(), porque
          call() bloquea el hilo sin hacer spin y la respuesta nunca se procesa
          (deadlock) en un nodo de un solo hilo.
        - No se lanzan todas las peticiones de golpe: la cola de peticiones del
          servicio tiene QoS KEEP_LAST con profundidad 10, así que con 50
          peticiones simultáneas se descartan las primeras y nunca se responden.
        """
        fitness = []
        for chrom in population:
            req = SimPID.Request()
            req.kp, req.ki, req.kd = float(chrom[0]), float(chrom[1]), float(chrom[2])
            fut = self.client.call_async(req)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=self.timeout)
            if fut.done() and fut.result() is not None:
                r = fut.result()
                f = self.fitness(r)
                self.get_logger().debug(
                    f'kp={chrom[0]:.4f} ki={chrom[1]:.4f} kd={chrom[2]:.4f} -> '
                    f'O={r.overshoot:.4f} d={r.d:.4f} Ess={r.ess:.4f} Ts={r.ts:.4f} F={f:.3f}')
            else:
                self.get_logger().warn(f'Sin respuesta para {chrom}; se penaliza')
                f = PENALTY
            fitness.append(f)
        return fitness

    # ---------- una ejecución completa ----------
    def run_ga(self, cfg):
        self.weights = cfg['weights']
        ga = GeneticAlgorithm(
            ranges=[cfg['kp_range'], cfg['ki_range'], cfg['kd_range']],
            population_size=cfg['population_size'], generations=cfg['generations'],
            mutation_rate=cfg['mutation_rate'], crossover_rate=cfg['crossover_rate'],
            tournament_size=cfg['tournament_size'],
            elitism=int(self.param('elitism')), seed=int(self.param('seed')))

        def log_generation(gen, best, best_f):
            self.get_logger().info(
                f'Generación {gen + 1}/{ga.generations}: mejor F={best_f:.3f} '
                f'(Kp={best[0]:.4f}, Ki={best[1]:.4f}, Kd={best[2]:.4f})')

        best, best_f = ga.run(self.evaluate_population, log_generation)
        self.get_logger().info(
            f'RESULTADO: Kp={best[0]:.5f} Ki={best[1]:.5f} Kd={best[2]:.5f} fitness={best_f:.4f}')

        result = GaResult()
        result.kp, result.ki, result.kd = float(best[0]), float(best[1]), float(best[2])
        result.fitness = float(best_f)
        result.fitness_history = [float(f) for f in ga.history]
        self.result_pub.publish(result)
        return best, best_f


def main(args=None):
    rclpy.init(args=args)
    node = GaPidNode()

    if node.param('run_on_start'):
        node.pending_config = node.config_from_params()   # primera ejecución con el YAML

    try:
        # Bucle principal: atiende mensajes y, si hay una petición pendiente,
        # ejecuta el genético FUERA del callback.
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.pending_config is not None:
                cfg, node.pending_config = node.pending_config, None
                node.run_ga(cfg)
                node.get_logger().info('Esperando nuevas peticiones en /ga/run...')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
