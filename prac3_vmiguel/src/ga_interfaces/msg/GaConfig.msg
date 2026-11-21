# Configuración para ejecutar el algoritmo genético.
# Un valor a 0 (o un rango [0, 0]) significa "usar el valor del YAML".
int32 population_size
int32 generations
float64 mutation_rate
float64 crossover_rate
int32 tournament_size
float64[2] kp_range
float64[2] ki_range
float64[2] kd_range
float64[4] weights      # pesos del fitness: ts, d, overshoot, ess
