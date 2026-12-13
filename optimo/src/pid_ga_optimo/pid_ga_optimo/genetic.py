"""Algoritmo genético (codificación real) para ajustar las ganancias de un PID.

Versión conjunta del grupo B. No depende de ROS: recibe una función `evaluate`
que, dada una lista de individuos [kp, ki, kd], devuelve una lista de
(fitness, métricas) con fitness mayor = mejor.

Origen de cada parte:
- Operadores (torneo, cruce BLX-alfa, mutación gaussiana, élites sin
  re-simular): versión de Marcos, la más robusta en la comparación.
- Siembra de la población inicial con individuos conocidos: versión de Arturo.
- Parada temprana por estancamiento (`patience`): añadido de esta versión.
- Los atributos se leen en cada generación, así que el nodo puede cambiar
  mutación y cruce en tiempo real mientras el AG está en marcha.
"""
import random

# --- Configuración por defecto -------------------------------------------------
BOUNDS = [(0.01, 2.0),     # kp
          (0.001, 0.5),    # ki (tiempo integral; el 0 desactiva la integral, se excluye)
          (0.0, 0.05)]     # kd (tiempo derivativo)
POP_SIZE = 50
N_GENERATIONS = 40
N_ELITE = 2                # mejores individuos que pasan sin cambios
TOURNAMENT_K = 3           # tamaño del torneo de selección
CROSSOVER_PROB = 0.9
BLX_ALPHA = 0.3            # extensión del cruce BLX-alfa
MUTATION_PROB = 0.3        # probabilidad de mutar cada gen
MUTATION_SIGMA = 0.15      # desviación típica (fracción del rango del gen)
PATIENCE = 0               # generaciones sin mejora antes de parar (0 = desactivado)
SEED = 42


class GeneticAlgorithm:
    def __init__(self, evaluate, bounds=BOUNDS, pop_size=POP_SIZE,
                 n_generations=N_GENERATIONS, n_elite=N_ELITE,
                 tournament_k=TOURNAMENT_K, crossover_prob=CROSSOVER_PROB,
                 blx_alpha=BLX_ALPHA, mutation_prob=MUTATION_PROB,
                 mutation_sigma=MUTATION_SIGMA, patience=PATIENCE,
                 initial_individuals=(), seed=SEED):
        self.evaluate = evaluate
        self.bounds = [tuple(b) for b in bounds]
        self.pop_size = pop_size
        self.n_generations = n_generations
        self.n_elite = n_elite
        self.tournament_k = tournament_k
        self.crossover_prob = crossover_prob
        self.blx_alpha = blx_alpha
        self.mutation_prob = mutation_prob
        self.mutation_sigma = mutation_sigma
        self.patience = patience
        # Individuos sembrados (se recortan a los rangos y como mucho pop_size)
        self.initial_individuals = [[self._clip(x, i) for i, x in enumerate(ind)]
                                    for ind in list(initial_individuals)[:pop_size]]
        self.rng = random.Random(seed)
        self.stop_requested = False   # el nodo puede pedir parar entre generaciones

    # --- Operadores ------------------------------------------------------------
    def _clip(self, x, i):
        lo, hi = self.bounds[i]
        return max(lo, min(hi, x))

    def _random_individual(self):
        return [self.rng.uniform(lo, hi) for lo, hi in self.bounds]

    def _tournament(self, pop, fit):
        """Selección por torneo: gana el mejor de k individuos al azar."""
        idx = self.rng.sample(range(len(pop)), self.tournament_k)
        return pop[max(idx, key=lambda i: fit[i])]

    def _crossover(self, p1, p2):
        """Cruce BLX-alfa gen a gen: el hijo cae en el intervalo entre los padres, ampliado."""
        if self.rng.random() > self.crossover_prob:
            return list(p1)
        child = []
        for i, (a, b) in enumerate(zip(p1, p2)):
            low, high = min(a, b), max(a, b)
            span = high - low
            x = self.rng.uniform(low - self.blx_alpha * span, high + self.blx_alpha * span)
            child.append(self._clip(x, i))
        return child

    def _mutate(self, ind):
        """Mutación gaussiana por gen, con desviación proporcional al rango."""
        for i, (lo, hi) in enumerate(self.bounds):
            if self.rng.random() < self.mutation_prob:
                step = self.rng.gauss(0.0, self.mutation_sigma * (hi - lo))
                ind[i] = self._clip(ind[i] + step, i)
        return ind

    # --- Bucle principal -------------------------------------------------------
    def run(self, on_generation=None):
        """Ejecuta el AG. Devuelve un diccionario con el mejor individuo y el histórico."""
        pop = [list(ind) for ind in self.initial_individuals]
        pop += [self._random_individual() for _ in range(self.pop_size - len(pop))]
        results = self.evaluate(pop)
        fit = [r[0] for r in results]
        info = [r[1] for r in results]
        n_eval = len(pop)
        history = []
        best_so_far, stalled = float('-inf'), 0

        for gen in range(self.n_generations + 1):
            order = sorted(range(len(pop)), key=lambda i: fit[i], reverse=True)
            best = order[0]
            stats = {'generation': gen, 'best_fitness': fit[best],
                     'mean_fitness': sum(fit) / len(fit),
                     'best_individual': list(pop[best]), 'best_info': info[best],
                     'evaluations': n_eval}
            history.append(stats)
            if on_generation:
                on_generation(stats)

            # Parada temprana: el mejor no mejora en `patience` generaciones
            if fit[best] > best_so_far:
                best_so_far, stalled = fit[best], 0
            else:
                stalled += 1
            if gen == self.n_generations or self.stop_requested:
                break
            if self.patience and stalled >= self.patience:
                break

            # Elitismo: los mejores pasan sin cambios (y sin volver a simularse)
            elites = order[:self.n_elite]
            offspring = []
            while len(offspring) < self.pop_size - self.n_elite:
                p1 = self._tournament(pop, fit)
                p2 = self._tournament(pop, fit)
                offspring.append(self._mutate(self._crossover(p1, p2)))
            res = self.evaluate(offspring)       # solo se evalúan los hijos nuevos
            n_eval += len(offspring)

            pop = [pop[i] for i in elites] + offspring
            fit = [fit[i] for i in elites] + [r[0] for r in res]
            info = [info[i] for i in elites] + [r[1] for r in res]

        best = max(range(len(pop)), key=lambda i: fit[i])
        return {'best_individual': pop[best], 'best_fitness': fit[best],
                'best_info': info[best], 'history': history, 'evaluations': n_eval,
                'generations_run': history[-1]['generation']}
