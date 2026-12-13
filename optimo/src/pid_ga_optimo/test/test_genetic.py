"""Pruebas del AG y del fitness sin ROS (python3 -m pytest test)."""
import math

from pid_ga_optimo.fitness import compute_fitness, TS_MAX
from pid_ga_optimo.genetic import GeneticAlgorithm


def _esfera(objetivo):
    """Evaluador de prueba: fitness máximo (1) en el punto objetivo."""
    def evaluate(pop):
        return [(1.0 / (1.0 + sum((g - o) ** 2 for g, o in zip(c, objetivo))), None)
                for c in pop]
    return evaluate


def test_converge_a_maximo_conocido():
    ga = GeneticAlgorithm(_esfera([0.5, 0.1, 0.02]), seed=1)
    res = ga.run()
    assert res['best_fitness'] > 1 - 1e-3


def test_elitismo_no_empeora():
    res = GeneticAlgorithm(_esfera([1.0, 0.2, 0.01]), seed=3).run()
    best = [h['best_fitness'] for h in res['history']]
    assert all(a <= b for a, b in zip(best, best[1:]))


def test_individuos_sembrados_y_rangos():
    sembrado = [0.4, 0.07, 0.0015]
    vistos = []

    def evaluate(pop):
        vistos.extend(pop)
        return _esfera(sembrado)(pop)
    ga = GeneticAlgorithm(evaluate, initial_individuals=[sembrado, [9, 9, 9]],
                          n_generations=5, seed=0)
    res = ga.run()
    assert vistos[0] == sembrado
    assert vistos[1] == [2.0, 0.5, 0.05]          # recortado a los rangos
    for ind in vistos:
        assert all(lo <= g <= hi for g, (lo, hi) in zip(ind, ga.bounds))
    assert res['best_fitness'] == 1.0


def test_parada_temprana():
    res = GeneticAlgorithm(_esfera([0.5, 0.1, 0.02]), patience=3, n_generations=200,
                           seed=2).run()
    assert res['generations_run'] < 200


def test_reproducible_con_semilla():
    a = GeneticAlgorithm(_esfera([0.3, 0.2, 0.01]), seed=7).run()
    b = GeneticAlgorithm(_esfera([0.3, 0.2, 0.01]), seed=7).run()
    assert a['best_individual'] == b['best_individual']


def test_fitness_penaliza_respuestas_rotas():
    buena = compute_fitness(0.0, 0.0, 0.0, 1.0)
    assert 0.9 < buena <= 1.0
    assert compute_fitness(-0.5, 0.0, 0.0, TS_MAX) < 0.4       # no se estabiliza
    assert compute_fitness(math.nan, 0.0, 0.0, 1.0) == 1 / (1 + 4.5)
    # el ess pesa: un 5 % de error estacionario cuesta lo mismo que w_e
    assert compute_fitness(0.0, 0.0, 2.5, 0.0) == 1 / (1 + 2.0)
