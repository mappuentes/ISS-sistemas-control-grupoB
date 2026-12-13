import csv
import math
import os

import rclpy
from rclpy.node import Node

from msgs_control.srv import SimPID
from pid_ga_pkg.fitness import compute_fitness
from pid_ga_pkg.genetic import GeneticAlgorithm


# Los servicios usan una QoS con historial de 10 mensajes: si hay más peticiones
# pendientes a la vez, se descartan y sus respuestas nunca llegan. Se limita el lote.
MAX_IN_FLIGHT = 5        # peticiones simultáneas en vuelo (muy por debajo de 10)
REQUEST_TIMEOUT = 2.0    # s de espera por respuesta antes de reenviar
MAX_RETRIES = 3          # intentos por individuo antes de darlo por fallido


class GaPidNode(Node):
    """Nodo del algoritmo genético: cliente del servicio /serv/sim_pid."""

    def __init__(self):
        super().__init__('ga_pid_node')
        self.cli = self.create_client(SimPID, '/serv/sim_pid')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Esperando al servicio /serv/sim_pid...')
        self.get_logger().info('Servicio disponible')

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
        for attempt in range(1, MAX_RETRIES + 1):
            rclpy.spin_until_future_complete(self, future, timeout_sec=REQUEST_TIMEOUT)
            if future.done():
                return future.result()
            self.get_logger().warn(
                f'Respuesta perdida para {ind} (intento {attempt}/{MAX_RETRIES})')
            self.cli.remove_pending_request(future)
            future = self.simulate(*ind)
        return None

    def evaluate_population(self, individuals):
        """Evalúa una lista de individuos [kp, ki, kd].

        Devuelve una lista de (fitness, (overshoot, d, ess, ts)).
        Las peticiones se envían en lotes de MAX_IN_FLIGHT (asíncrono) y luego se recogen.
        """
        results = []
        for start in range(0, len(individuals), MAX_IN_FLIGHT):
            batch = individuals[start:start + MAX_IN_FLIGHT]
            futures = [self.simulate(*ind) for ind in batch]
            results.extend(self._collect(batch, futures))
        return results

    def _collect(self, batch, futures):
        """Recoge las respuestas de un lote y calcula el fitness de cada individuo."""
        results = []
        for ind, future in zip(batch, futures):
            res = self._wait_response(ind, future)
            if res is None:
                self.get_logger().error(f'Sin respuesta para {ind}; fitness = 0')
                results.append((0.0, (math.nan,) * 4))
                continue
            metrics = (res.overshoot, res.d, res.ess, res.ts)
            results.append((compute_fitness(*metrics), metrics))
        return results

    def log_generation(self, stats):
        """Callback del AG: escribe en el log el resumen de cada generación."""
        kp, ki, kd = stats['best_individual']
        self.get_logger().info(
            f"Gen {stats['generation']:2d} | mejor F={stats['best_fitness']:.4f} "
            f"media F={stats['mean_fitness']:.4f} | "
            f"kp={kp:.4f} ki={ki:.4f} kd={kd:.5f}")


def save_history(history, path):
    """Guarda la evolución del AG en un CSV (útil para las gráficas de la memoria)."""
    with open(path, 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['generation', 'best_fitness', 'mean_fitness', 'kp', 'ki', 'kd'])
        for h in history:
            writer.writerow([h['generation'], h['best_fitness'], h['mean_fitness'],
                             *h['best_individual']])


def main(args=None):
    try:
        rclpy.init(args=args)
        node = GaPidNode()

        ga = GeneticAlgorithm(node.evaluate_population)
        result = ga.run(on_generation=node.log_generation)

        kp, ki, kd = result['best_individual']
        overshoot, d, ess, ts = result['best_info']
        node.get_logger().info('=== Resultado final ===')
        node.get_logger().info(
            f"Mejores ganancias: kp={kp:.4f} ki={ki:.4f} kd={kd:.5f} "
            f"| fitness={result['best_fitness']:.4f}")
        node.get_logger().info(
            f'Respuesta: overshoot={overshoot:.4f} d={d:.4f} ess={ess:.4f} '
            f"ts={ts:.3f} | simulaciones: {result['evaluations']}")

        path = os.path.abspath('ga_history.csv')
        save_history(result['history'], path)
        node.get_logger().info(f'Histórico guardado en {path}')
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
