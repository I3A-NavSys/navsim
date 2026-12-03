**Para:** [responsable técnico de PlatGDIA en MTP]
**Asunto:** Aportación de la UCLM: métricas de comparación entre contrapartes para la Fase 3

Hola:

Siguiendo lo que hablamos sobre incorporar métodos de evaluación propios a la plataforma de validación, os enviamos las métricas de la UCLM para la Fase 3 (Simulación y comparación). Están pensadas para el GD2 (UAM/UTM): comparan las contrapartes real y digital del gestor del espacio aéreo en dos niveles. Os adjuntamos:

- `metrics_rules_uclm.py`: los métodos para copiar dentro de `CalculationMetrics`, en `src/app/rules/metrics_rules.py`.
- `test_metrics_rules.py`: los tests específicos (un valor calculado a mano y los casos límite de cada métrica), para `tests/unitary/test_metrics_rules.py`.

En local pasan `pytest tests/unitary` (incluida una réplica del test de contrato), `ruff check src tests` y `ruff format --check src tests`. No añaden dependencias nuevas, pero necesitan estos imports en `metrics_rules.py`, si no están ya:

```python
import pandas as pd
from scipy.spatial import KDTree
from scipy.stats import ks_2samp, norm, ttest_ind
```

## Nivel 2: comportamiento durante un periodo de operación

Las dos contrapartes funcionan con semillas distintas, así que las solicitudes pueden variar y las filas de ambas no corresponden a las mismas solicitudes. Se comprueba que la capacidad del sistema para atender solicitudes es la misma, sin comparar fila a fila.

Las decisiones se toman con pruebas de equivalencia y no con la diferencia observada. La latencia es muy variable, y con pocas solicitudes la diferencia entre dos ejecuciones equivalentes puede superar con facilidad el 5 %. Una prueba de equivalencia solo da la comparación por superada cuando los datos demuestran que la diferencia está dentro del margen. Las diferencias observadas se informan sin umbral.

### `relative_difference` (informativa)

- **Qué mide:** la diferencia relativa entre los valores medios de la contraparte digital y de la real, en porcentaje. Por ejemplo, 100 solicitudes reales frente a 97 digitales dan un 3 %.
- **Fórmula:** `|media(pred) − media(real)| / |media(real)| × 100`. Lanza ValueError si la media real es 0.
- **Rango y valor ideal:** [0, ∞); ideal 0. Se declara sin umbrales.
- **Decorador:** `@metric(data="numeric", lower_is_better=True)`.

### `equivalence_pvalue`

- **Qué mide:** si las medias de ambas contrapartes son equivalentes dentro de un margen de ±5 % de la media real. La usamos para la latencia de resolución (tiempo desde que el cliente envía la solicitud hasta que recibe la respuesta, con éxito o no).
- **Fórmula:** prueba TOST (Schuirmann, 1987) con dos pruebas t de Welch unilaterales (`scipy.stats.ttest_ind`). Devuelve el mayor de los dos p-valores. El margen es el parámetro `margin_pct` (5 por defecto).
- **Rango y valor ideal:** [0, 1]; ideal 0. Se acepta con un p-valor menor o igual que 0,05, es decir, equivalencia demostrada con un 95 % de confianza.
- **Decorador:** `@metric(data="numeric", lower_is_better=True)`.

### `ks_statistic`

- **Qué mide:** cuánto se separan las distribuciones de ambas contrapartes, no solo sus medias. Por ejemplo, una latencia estable y otra con picos pueden tener la misma media.
- **Fórmula:** el estadístico D de Kolmogorov-Smirnov de dos muestras (`scipy.stats.ks_2samp`): la mayor diferencia entre sus funciones de distribución acumulada empíricas. Usamos D y no el p-valor porque el p-valor depende demasiado del número de valores.
- **Rango y valor ideal:** [0, 1]; ideal 0. Se acepta con D ≤ 0,1.
- **Decorador:** `@metric(data="numeric", lower_is_better=True)`.

### `status_proportion_difference` (informativa)

- **Qué mide:** si el reparto de los estados de las solicitudes (éxito, fallo, cancelada...) es el mismo en ambas contrapartes.
- **Fórmula:** `max_c |p_pred(c) − p_real(c)| × 100`, donde `p(c)` es la proporción de solicitudes con el estado `c`. Los estados se toman de los datos, sin espacios y en minúsculas. El resultado está en puntos porcentuales.
- **Rango y valor ideal:** [0, 100]; ideal 0. Se declara sin umbrales.
- **Decorador:** `@metric(data="categorical", lower_is_better=True)`.

### `success_rate_equivalence_pvalue`

- **Qué mide:** si la tasa de éxito (proporción de solicitudes con el estado «éxito») es equivalente en ambas contrapartes dentro de un margen de ±5 puntos porcentuales.
- **Fórmula:** prueba TOST para la diferencia de dos proporciones, con dos pruebas z unilaterales y error típico no agrupado. Devuelve el mayor de los dos p-valores. Los parámetros `margin_pp` (5 por defecto) y `success_label` (`"éxito"` por defecto) tienen valor por defecto.
- **Rango y valor ideal:** [0, 1]; ideal 0. Se acepta con un p-valor menor o igual que 0,05.
- **Decorador:** `@metric(data="categorical", lower_is_better=True)`.

```json
"fase_3_accuracy": {
  "test_plan_id": "<uuid del plan>",
  "file": "latency_comparison.csv",
  "map_columns": { "real": "real", "pred": "digital" },
  "metrics": [
    { "name": "relative_difference" },
    { "name": "equivalence_pvalue", "max": 0.05 },
    { "name": "ks_statistic", "max": 0.1 }
  ]
}
```

```json
"fase_3_accuracy": {
  "test_plan_id": "<uuid del plan>",
  "file": "request_status_comparison.csv",
  "map_columns": { "real": "real", "pred": "digital" },
  "metrics": [
    { "name": "status_proportion_difference" },
    { "name": "success_rate_equivalence_pvalue", "max": 0.05 }
  ]
}
```

Hoy cada comparación necesita su propia ejecución, porque la fase compara un único par de columnas. Además, con semillas distintas cada contraparte puede atender un número distinto de solicitudes; estas métricas no necesitan que las dos columnas tengan la misma longitud, pero la plataforma sí lo exige. Como el JSON no permite pasar parámetros a las métricas, los márgenes de equivalencia (5 % y 5 puntos) quedan fijados por su valor por defecto.

## Nivel 1: planes de vuelo ante peticiones idénticas

Las dos contrapartes reciben las mismas peticiones con la misma semilla, así que cada waypoint de la ruta debe coincidir exactamente. Aquí no se aplica la tolerancia del 5 %.

Siguiendo vuestra propuesta de un selector de formato vectorial, cada fila es un waypoint y cada celda contiene sus cuatro componentes: posición X, Y, Z y tiempo T, por ejemplo `[300.0, 270.0, 1.75, 19210]`. Es el formato JSON que ya genera nuestro DTBlock de validación. Las métricas aceptan la celda como texto (`"[1.0, 2.0, 3.0, 4.0]"` o `"1.0;2.0;3.0;4.0"`) o como lista de números. Mientras no exista el selector, se declaran con `data="categorical"`, para que la plataforma pase el texto de la celda sin convertirlo a número.

### `waypoint_mismatch_count`

- **Qué mide:** el número de waypoints homólogos (misma fila) que no coinciden exactamente en X, Y, Z y T.
- **Fórmula:** el número de filas `i` en las que alguna componente de `real_i` es distinta de la de `pred_i`.
- **Rango y valor ideal:** de 0 al número de waypoints; ideal 0. Devuelve un recuento para que el redondeo a 4 decimales no oculte diferencias pequeñas.

### `paired_euclidean_distance`

- **Qué mide:** la máxima distancia euclídea entre waypoints homólogos, es decir, cuánto divergen las rutas en su peor tramo.
- **Fórmula:** `max_i ‖real_i − pred_i‖₂` sobre (X, Y, Z, T). La componente temporal se multiplica por `time_weight` (1.0 por defecto); el criterio de normalización entre espacio y tiempo se fijará en la tarea T4.1.
- **Rango y valor ideal:** [0, ∞) en las unidades de los waypoints; ideal 0.

### `hausdorff_distance`

- **Qué mide:** la mayor distancia entre un waypoint de una ruta y el más próximo de la otra, en ambos sentidos y sin tener en cuenta el orden.
- **Fórmula:** `max( max_a min_b ‖a − b‖, max_b min_a ‖a − b‖ )`. Usa árboles k-d (`scipy.spatial.KDTree`), con coste O(n log n).
- **Rango y valor ideal:** [0, ∞) en las unidades de los waypoints; ideal 0.

```json
"fase_3_accuracy": {
  "test_plan_id": "<uuid del plan>",
  "file": "route_comparison.csv",
  "map_columns": { "real": "real", "pred": "digital" },
  "metrics": [
    { "name": "waypoint_mismatch_count", "max": 0 },
    { "name": "paired_euclidean_distance", "max": 0 },
    { "name": "hausdorff_distance", "max": 0 }
  ]
}
```

## Dudas sobre el formato vectorial

1. Cuando el selector esté disponible, ¿la plataforma pasará cada celda como texto o ya como lista de números? Las métricas admiten las dos formas.
2. ¿Habrá un tipo de datos propio (por ejemplo `data="vector"`) en lugar de `"categorical"`? Si es así, solo habría que cambiar el decorador de las tres métricas del nivel 1.
3. Para `"categorical"`, ¿qué datos de ejemplo usa el test de contrato? Si usa etiquetas de texto que no son waypoints, las métricas del nivel 1 lanzarían ValueError y el test fallaría.

Todas las métricas tienen valor ideal 0. En la Comparación de robustez, un valor base de 0 da variación 0, así que no se detectaría su degradación. Lo indicamos en los docstrings; en cualquier caso, la Fase 4 no aplica al GD2.

Quedamos a vuestra disposición para cualquier ajuste. Muchas gracias por vuestra ayuda.

Un saludo,
[Nombre]
UCLM
