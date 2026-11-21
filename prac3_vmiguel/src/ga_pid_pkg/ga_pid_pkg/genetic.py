"""
Algoritmo genético para ajustar las ganancias [Kp, Ki, Kd] de un PID.

No depende de ROS: recibe una función que evalúa una POBLACIÓN completa y
devuelve sus fitness. Así se puede probar sin el simulador (ver test/) y el
nodo ROS solo se encarga de la comunicación con el servicio.
"""
import random
from operator import itemgetter


class GeneticAlgorithm:
    def __init__(self, ranges, population_size=50, generations=40,
                 mutation_rate=0.1, crossover_rate=0.6, tournament_size=4,
                 elitism=2, seed=None):
        # ranges: lista de (min, max), uno por gen -> [Kp, Ki, Kd]
        self.ranges = [tuple(r) for r in ranges]
        self.population_size = population_size
        self.generations = generations
        self.mutation_rate = mutation_rate
        self.crossover_rate = crossover_rate
        self.tournament_size = tournament_size
        self.elitism = elitism
        self.rng = random.Random(seed)
        self.history = []          # mejor fitness global tras cada generación

    # ---------- operadores ----------
    def random_chromosome(self):
        return [self.rng.uniform(lo, hi) for lo, hi in self.ranges]

    def tournament(self, evaluated):
        """Elige T individuos al azar y devuelve el de MENOR fitness."""
        candidates = [self.rng.choice(evaluated) for _ in range(self.tournament_size)]
        return min(candidates, key=itemgetter(1))[0]

    def crossover(self, a, b):
        """Cruce en un punto."""
        if self.rng.random() < self.crossover_rate:
            point = self.rng.randint(1, len(a) - 1)
            return a[:point] + b[point:]
        return list(a)

    def mutate(self, chromosome):
        """Cada gen se sustituye, con probabilidad mutation_rate, por un valor nuevo de su rango."""
        return [self.rng.uniform(*self.ranges[k]) if self.rng.random() < self.mutation_rate else g
                for k, g in enumerate(chromosome)]

    # ---------- bucle principal ----------
    def next_generation(self, evaluated):
        """De una población evaluada [(cromosoma, fitness)] obtiene la siguiente."""
        evaluated = sorted(evaluated, key=itemgetter(1))
        offspring = [list(c) for c, _ in evaluated[:self.elitism]]       # elitismo
        while len(offspring) < self.population_size:
            p1, p2 = self.tournament(evaluated), self.tournament(evaluated)
            offspring.append(self.mutate(self.crossover(p1, p2)))
            if len(offspring) < self.population_size:
                offspring.append(self.mutate(self.crossover(p2, p1)))
        return offspring

    def run(self, evaluate_population, on_generation=None):
        """
        evaluate_population(lista_de_cromosomas) -> lista_de_fitness (mismo orden).
        on_generation(n, mejor_cromosoma, mejor_fitness) se llama tras cada generación.
        Devuelve (mejor_cromosoma, mejor_fitness) de toda la ejecución.
        """
        population = [self.random_chromosome() for _ in range(self.population_size)]
        best = None
        self.history = []
        for gen in range(self.generations):
            fitness = evaluate_population(population)
            evaluated = list(zip(population, fitness))
            gen_best = min(evaluated, key=itemgetter(1))
            if best is None or gen_best[1] < best[1]:
                best = gen_best
            self.history.append(best[1])
            if on_generation:
                on_generation(gen, best[0], best[1])
            population = self.next_generation(evaluated)
        return best
