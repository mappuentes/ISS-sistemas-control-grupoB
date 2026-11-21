"""Prueba el algoritmo genético sin ROS: minimizar la distancia a un punto conocido."""
from ga_pid_pkg.genetic import GeneticAlgorithm


def test_converge_a_minimo_conocido():
    objetivo = [0.5, 0.1, 0.05]
    ga = GeneticAlgorithm(ranges=[(0, 2), (0, 0.5), (0, 0.5)],
                          population_size=40, generations=60, seed=1)
    evaluar = lambda pop: [sum((g - o) ** 2 for g, o in zip(c, objetivo)) for c in pop]
    best, f = ga.run(evaluar)
    assert f < 1e-3
    # con elitismo el mejor fitness nunca empeora
    assert all(a >= b for a, b in zip(ga.history, ga.history[1:]))
