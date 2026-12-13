"""Función de fitness del algoritmo genético para el ajuste del PID."""
import math

REF = 50.0            # velocidad de referencia del simulador
TS_MAX = 30.09375     # valor que devuelve ts cuando la respuesta no se estabiliza
ESS_TOL = 0.05 * REF  # error estacionario que ya se penaliza al máximo (5 %)

# Pesos: overshoot, error estacionario, tiempo de establecimiento, decaimiento
W_O, W_E, W_T, W_D = 1.0, 2.0, 1.0, 0.5


def _clip(x, lo, hi):
    return max(lo, min(hi, x))


def compute_cost(overshoot, d, ess, ts):
    """Coste J >= 0 (menor es mejor). Cada término se normaliza a [0, 1]."""
    if not all(math.isfinite(v) for v in (overshoot, d, ess, ts)):
        return W_O + W_E + W_T + W_D                    # coste máximo
    # Un overshoot negativo solo aparece si la respuesta no se estabiliza:
    # se trata como respuesta rota (penalización máxima), no como "sin sobreimpulso".
    o = 1.0 if overshoot < 0 else _clip(overshoot, 0.0, 1.0)
    e = _clip(abs(ess) / ESS_TOL, 0.0, 1.0)
    t = _clip(ts / TS_MAX, 0.0, 1.0)                    # el centinela da 1
    dd = _clip(d, 0.0, 1.0)
    return W_O * o + W_E * e + W_T * t + W_D * dd


def compute_fitness(overshoot, d, ess, ts):
    """Fitness en (0, 1] (mayor es mejor): F = 1 / (1 + J)."""
    return 1.0 / (1.0 + compute_cost(overshoot, d, ess, ts))
