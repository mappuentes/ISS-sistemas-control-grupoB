# Configuración para lanzar el algoritmo genético por el topic /ga/run.
# Un valor a 0 (o un rango/vector todo a 0) significa "usar el valor actual del parámetro".
int32 population_size
int32 generations
int32 elitism
int32 tournament_size
float64 crossover_prob
float64 mutation_prob
float64 mutation_sigma      # desviación de la mutación (fracción del rango del gen)
int32 patience              # generaciones sin mejora antes de parar
int32 seed
float64[2] kp_range
float64[2] ki_range
float64[2] kd_range
float64[4] weights          # pesos del fitness: overshoot, ess, ts, d
