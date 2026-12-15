**Para:** [responsable técnico de PlatGDIA en MTP]
**Asunto:** Aportación de la UCLM: métricas para la Fase 3, plan de pruebas del GD2 y cuestiones sobre la plataforma

Hola:

Siguiendo lo que hablamos con Jesús sobre incorporar métodos de evaluación propios a la plataforma de validación, os enviamos las métricas de la UCLM para la Fase 3 (Simulación y comparación). Están pensadas para el GD2 (UAM/UTM): comparan las contrapartes real y digital del gestor del espacio aéreo en dos niveles. Os adjuntamos:

- `metrics_rules_uclm.py`: los métodos para copiar dentro de `CalculationMetrics`, en `src/app/rules/metrics_rules.py`, incluidos los auxiliares `_success_rate`, `_as_waypoints` y `_paired_waypoints`.
- `test_metrics_rules.py`: los tests específicos (un valor calculado a mano y los casos límite de cada métrica), para `tests/unitary/test_metrics_rules.py`.
- `PlatGDIA_Plan_de_pruebas_UCLM_GD2.docx`: la guía de uso de la plataforma con el capítulo 4 (Plan de pruebas del socio) completado para el GD2. Lo explicamos en el apartado «Plan de pruebas del GD2».

En local pasan `pytest tests/unitary` (incluida una réplica del test de contrato), `ruff check src tests` y `ruff format --check src tests`. No añaden dependencias nuevas, pero necesitan estos imports en `metrics_rules.py`, si no están ya:

```python
from scipy.spatial import KDTree
from scipy.stats import ks_2samp, norm
```

## Nivel 1: planes de vuelo ante peticiones idénticas

Las dos contrapartes reciben las mismas peticiones con la misma semilla, así que cada waypoint de la ruta debe coincidir exactamente. Aquí no se admite ninguna tolerancia.

En el CSV de la ruta, cada fila es un waypoint y cada celda contiene un vector con sus cuatro componentes: posición X, Y, Z y tiempo T.

Sobre este formato hablamos con Jesús. La plataforma trabaja hoy con datos numéricos o categóricos, y comentamos la posibilidad de incluir en el futuro un tipo de dato más, de tipo vector, que permita leer directamente listas de números.

Mientras tanto, nos adaptamos a lo que ya existe: tratamos los vectores como datos categóricos (`data="categorical"`). Para ello, cada vector va entre comillas en su celda, por ejemplo `"[300.0, 270.0, 1.75, 19210]"`, y las métricas lo aceptan así, por lo que en principio no debería haber ningún problema. Si más adelante se añade el tipo vector, se podrían quitar las comillas y dejar solo la lista de números.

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

## Nivel 2: comportamiento durante un periodo de operación

Las dos contrapartes funcionan con semillas distintas, así que las solicitudes pueden variar y las filas de ambas no corresponden a las mismas solicitudes. Se comprueba que la capacidad del sistema para atender solicitudes es la misma, sin comparar fila a fila.

Cada comparación tiene una métrica que decide el resultado, con umbral en el JSON, y otra informativa, sin umbral, que muestra la diferencia relativa en porcentaje. Para la latencia son `ks_statistic` y `relative_difference`; para el estado de las solicitudes, `success_rate_equivalence_pvalue` y `success_rate_relative_difference`.

### `ks_statistic`

- **Qué mide:** cuánto se separan las distribuciones de ambas contrapartes, no solo sus medias. La usamos para la latencia de resolución (tiempo desde que el cliente envía la solicitud hasta que recibe la respuesta, con éxito o no). Por ejemplo, una latencia estable y otra con picos pueden tener la misma media.
- **Fórmula:** el estadístico D de Kolmogorov-Smirnov de dos muestras (`scipy.stats.ks_2samp`): la mayor diferencia entre sus funciones de distribución acumulada empíricas. Usamos D y no el p-valor porque el p-valor depende demasiado del número de valores.
- **Rango y valor ideal:** [0, 1]; ideal 0. Se acepta con D ≤ 0,1.
- **Decorador:** `@metric(data="numeric", lower_is_better=True)`.

### `relative_difference` (informativa)

- **Qué mide:** la diferencia relativa entre los valores medios de la contraparte digital y de la real, en porcentaje. Por ejemplo, 100 solicitudes reales frente a 97 digitales dan un 3 %.
- **Fórmula:** `|media(pred) − media(real)| / |media(real)| × 100`. Lanza ValueError si la media real es 0.
- **Rango y valor ideal:** [0, ∞); ideal 0. Se declara sin umbrales.
- **Decorador:** `@metric(data="numeric", lower_is_better=True)`.

### `success_rate_equivalence_pvalue`

- **Qué mide:** si la tasa de éxito (proporción de solicitudes con el estado «éxito») es equivalente en ambas contrapartes dentro de un margen de ±5 puntos porcentuales.
- **Fórmula:** prueba TOST para la diferencia de dos proporciones, con dos pruebas z unilaterales y error típico no agrupado. Devuelve el mayor de los dos p-valores. Los parámetros `margin_pp` (5 por defecto) y `success_label` (`"éxito"` por defecto) tienen valor por defecto.
- **Rango y valor ideal:** [0, 1]; ideal 0. Se acepta con un p-valor menor o igual que 0,05.
- **Decorador:** `@metric(data="categorical", lower_is_better=True)`.

### `success_rate_relative_difference` (informativa)

- **Qué mide:** la diferencia relativa entre las tasas de éxito de la contraparte digital y de la real, en porcentaje. Por ejemplo, un 50 % de éxito en la real frente a un 40 % en la digital dan un 20 %.
- **Fórmula:** `|tasa(pred) − tasa(real)| / tasa(real) × 100`, donde `tasa` es la proporción de solicitudes con el estado `success_label` (`"éxito"` por defecto). Lanza ValueError si la tasa de éxito real es 0.
- **Rango y valor ideal:** [0, ∞); ideal 0. Se declara sin umbrales.
- **Decorador:** `@metric(data="categorical", lower_is_better=True)`.

```json
"fase_3_accuracy": {
  "test_plan_id": "<uuid del plan>",
  "file": "latency_comparison.csv",
  "map_columns": { "real": "real", "pred": "digital" },
  "metrics": [
    { "name": "ks_statistic", "max": 0.1 },
    { "name": "relative_difference" }
  ]
}
```

```json
"fase_3_accuracy": {
  "test_plan_id": "<uuid del plan>",
  "file": "request_status_comparison.csv",
  "map_columns": { "real": "real", "pred": "digital" },
  "metrics": [
    { "name": "success_rate_equivalence_pvalue", "max": 0.05 },
    { "name": "success_rate_relative_difference" }
  ]
}
```

## Duda sobre el test de contrato

Para `"categorical"`, ¿qué datos de ejemplo usa el test de contrato? Si usa etiquetas de texto que no son waypoints, las métricas del nivel 1 lanzarían ValueError y el test fallaría. A `success_rate_relative_difference` le pasaría lo mismo si los datos reales de ejemplo no incluyen el estado «éxito».

Todas las métricas tienen valor ideal 0. En la Comparación de robustez, un valor base de 0 da variación 0, así que no se detectaría su degradación. Lo indicamos en los docstrings; en cualquier caso, la Fase 4 no aplica al GD2.

## Plan de pruebas del GD2

Según la «Guía de uso de la plataforma de validación y plantilla de plan de pruebas para los socios», cada socio completa el capítulo 4 (Plan de pruebas del socio) y os lo envía antes de ejecutar las pruebas, para validar el alcance (apartado 6.2, «Envío a MTP»). Ese capítulo sirve para acordar con vosotros qué fases aplican al gemelo y con qué configuración. Una vez acordado, se ejecutan las fases en el orden del apartado 2.6 y se completa la tabla de evidencias del capítulo 5.

Por eso os adjuntamos el documento con el capítulo 4 completado para el GD2. En resumen:

- **Fases que aplican:** la 1 (Interoperabilidad), la 3 (Simulación y comparación), la 5 (Funcionalidad) y la 6 (Seguridad), esta última con carácter informativo.
- **Fases que no aplican:** la 2, porque el GD2 es un gemelo virtual y la plataforma no ofrece la Retroalimentación para este tipo de gemelos; y la 4, porque los DTBlocks principales del GD2 no incorporan modelos de IA de forma intensiva.
- **Fase 3:** compara las rutas de las dos contrapartes (`route_comparison.csv`) con la métrica `accuracy` y un mínimo de 1, es decir, todos los waypoints deben coincidir. Usamos las métricas que ya ofrece la plataforma; las que os enviamos en este correo se podrían incorporar cuando estén integradas.

¿Nos confirmáis si este alcance os parece correcto para continuar con las pruebas?

## Otras cuestiones sobre la plataforma

Aprovechamos para comentaros algunas cosas que nos hemos encontrado al usar la plataforma. No sabemos si se deben a algo que hacemos mal, a un diseño intencionado o a un fallo de la plataforma, así que os las planteamos como dudas.

1. **Fase 5 (funcionalidad): guardar la configuración.** Para que la configuración se guarde, tenemos que hacer clic en el botón "cargar funcionalidades" y subir el fichero funcionalidades.txt. Si escribimos las funcionalidades a mano, añadiéndolas con el botón "añadir funcionalidad" y adjuntando las evidencias, el botón "guardar" no se activa y la configuración no se guarda. En resumen, tenemos que subir sí o sí las funcionalidades en un fichero txt y darle al botón. No sabemos si somos los únicos a los que nos pasa o si les ocurre también a los demás. ¿Este comportamiento está diseñado a propósito o es un error?

2. **Fallos de fase: motivo del fallo.** Cuando una fase falla, no vemos dónde se indica cuál es el problema ni qué ha ocurrido. Por ejemplo, cargamos varias funcionalidades con una evidencia adjunta que solo demuestra una de ellas, y el test falla, pero no sabemos por qué. No sabemos si es un problema del servidor, si se debe a que no se puede demostrar una funcionalidad sin evidencia o si hay otra causa. ¿Esto es a propósito o es otro error?

3. **Fase 5 (funcionalidad): una evidencia por funcionalidad.** Os dejamos una sugerencia para que la valoréis y nos comentéis qué os parece. Ahora mismo la plataforma solo nos deja subir un fichero. Proponemos que se pueda añadir una evidencia por cada funcionalidad.

4. **Fase 3 (simulación): evaluación de varios modelos.** Si indicamos que queremos evaluar varios modelos de inteligencia artificial, el plan de pruebas se ejecuta y sale correcto. Pero creemos que en la interfaz solo podemos ver uno de los modelos, y los valores que aparecen no son los que subimos ni los de nuestro CSV. No sabemos si el problema es nuestro o de la plataforma.

Quedamos a vuestra disposición para cualquier ajuste. Muchas gracias por vuestra ayuda.

Un saludo,
[Nombre]
UCLM
