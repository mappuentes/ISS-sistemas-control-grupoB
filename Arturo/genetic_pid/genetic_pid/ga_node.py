#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from msgs_control.srv import SimPID
import math
import random

class GeneticPIDNode(Node):
    def __init__(self):
        super().__init__('genetic_pid_node')
        self.declare_parameter('seed', 42)
        # Cliente del servicio proporcionado por el profesor
        self.client = self.create_client(
            SimPID, '/serv/sim_pid'
        )

    def evaluar(self, kp, ki, kd):
        # Comprobar que el simulador está disponible
        if not self.client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('El simulador no está disponible')

        # Construir la petición
        request = SimPID.Request()
        request.kp = float(kp)
        request.ki = float(ki)
        request.kd = float(kd)

        # Enviar la petición al simulador
        future = self.client.call_async(request)

        # Esperar a que llegue la respuesta
        rclpy.spin_until_future_complete(self, future)

        if future.exception() is not None:
            raise RuntimeError(
                'Error al ejecutar la simulación'
            ) from future.exception()

        return future.result()


def calcular_fitness(resultado):
    # Comprobar que el simulador devuelve valores válidos
    valores = (
        resultado.overshoot,
        resultado.d,
        resultado.ess,
        resultado.ts,
    )

    if not all(math.isfinite(v) for v in valores):
        return 0.0

    # Normalizar y ponderar los índices
    coste = (
        3.0 * max(0.0, resultado.ts) / 30.0
        + 0.6 * max(0.0, resultado.d)
        + 6.0 * max(0.0, resultado.overshoot)
        + 10.0 * abs(resultado.ess) / 50.0
    )

    return 1.0 / (1.0 + coste)


# Límites de búsqueda de cada ganancia
RANGOS = (
    (0.10, 0.20),    # Kp
    (0.0, 0.05),  # Ki
    (0.0, 0.01),    # Kd
)


def evaluar_poblacion(node, poblacion):
    evaluados = []

    for individuo in poblacion:
        resultado = node.evaluar(*individuo)
        fitness = calcular_fitness(resultado)

        evaluados.append(
            (fitness, individuo, resultado)
        )

    evaluados.sort(key=lambda x: x[0], reverse=True)
    return evaluados


def seleccionar(evaluados, rng):
    # Torneo de 3 individuos
    candidatos = rng.sample(evaluados, 3)
    ganador = max(candidatos, key=lambda x: x[0])
    return ganador[1]


def cruzar(padre1, padre2, rng):
    # Probabilidad de cruce del 70 %
    if rng.random() >= 0.7:
        return padre1 if rng.random() < 0.5 else padre2

    hijo = []

    # Cruce BLX-alpha, alpha = 0.2
    for a, b, (minimo, maximo) in zip(
        padre1, padre2, RANGOS
    ):
        distancia = abs(a - b)
        inferior = min(a, b) - 0.2 * distancia
        superior = max(a, b) + 0.2 * distancia

        gen = rng.uniform(inferior, superior)
        gen = max(minimo, min(maximo, gen))
        hijo.append(gen)

    return tuple(hijo)


def mutar(individuo, rng):
    hijo = list(individuo)

    for i, (minimo, maximo) in enumerate(RANGOS):
        # Probabilidad de mutación del 33 % por gen
        if rng.random() < 0.33:
            desviacion = 0.1 * (maximo - minimo)

            hijo[i] = rng.gauss(
                hijo[i], desviacion
            )
            hijo[i] = max(
                minimo, min(maximo, hijo[i])
            )

    return tuple(hijo)


def siguiente_generacion(evaluados, rng, tamano=10):
    # Elitismo: conservar el mejor individuo
    nueva_poblacion = [evaluados[0][1]]

    while len(nueva_poblacion) < tamano:
        padre1 = seleccionar(evaluados, rng)
        padre2 = seleccionar(evaluados, rng)

        hijo = cruzar(padre1, padre2, rng)
        hijo = mutar(hijo, rng)

        nueva_poblacion.append(hijo)

    return nueva_poblacion



def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = GeneticPIDNode()
        seed = node.get_parameter('seed').value
        rng = random.Random(seed)

        TAMANO_POBLACION = 30
        GENERACIONES = 40

        # Mismo individuo de referencia que antes
        poblacion = [
            (0.5, 0.008, 0.0),
            (0.42188, 0.015, 0.002),
    ]
        # Generar los nueve individuos restantes
        for _ in range(TAMANO_POBLACION - len(poblacion)):
            individuo = tuple(
                rng.uniform(minimo, maximo)
                for minimo, maximo in RANGOS
            )
            poblacion.append(individuo)

        for generacion in range(GENERACIONES + 1):
            evaluados = evaluar_poblacion(
                node, poblacion
            )

            fitness, individuo, resultado = evaluados[0]
            kp, ki, kd = individuo

            node.get_logger().info(
                f'Generacion {generacion:02d} | '
                f'Fitness={fitness:.6f} | '
                f'Kp={kp:.5f}, '
                f'Ki={ki:.5f}, '
                f'Kd={kd:.5f} | '
                f'Overshoot={resultado.overshoot:.4f}, '
                f'd={resultado.d:.4f}, '
                f'ess={resultado.ess:.5f}, '
                f'ts={resultado.ts:.4f}'
            )

            if generacion < GENERACIONES:
                poblacion = siguiente_generacion(
                    evaluados, rng, TAMANO_POBLACION
                )

    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
