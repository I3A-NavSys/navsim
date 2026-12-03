"""Sustituto local de las piezas de PlatGDIA que usan las métricas de la UCLM.

Solo sirve para ejecutar las pruebas en este repositorio. En la plataforma, el decorador
``metric`` y el método ``_validate_inputs`` ya existen en src/app/rules/metrics_rules.py,
así que este fichero no se envía a MTP.
"""

from collections.abc import Callable
from numbers import Real

import numpy as np

VALID_DATA_TYPES = ("numeric", "categorical", "probability")


def metric(data: str = "numeric", lower_is_better: bool = False) -> Callable:
    """Marca un método calculation_<nombre> como métrica, como hace el decorador de la plataforma.

    Args:
        data: Tipo de datos con los que trabaja la métrica: "numeric", "categorical" o "probability".
        lower_is_better: True si un valor menor es mejor (métricas de error).

    Returns:
        El decorador que anota el método.

    Raises:
        ValueError: Si ``data`` no es un tipo admitido.
    """
    if data not in VALID_DATA_TYPES:
        raise ValueError(f"Tipo de datos no admitido: {data}")

    def decorator(func: Callable) -> Callable:
        func.metric_data = data
        func.lower_is_better = lower_is_better
        return func

    return decorator


class CalculationMetricsBase:
    """Parte de CalculationMetrics que la plataforma ya implementa y que las métricas necesitan."""

    def _validate_inputs(self, val_sensor: list, val_twin: list, metric_name: str, check_numeric: bool = True) -> None:
        """Comprueba que las dos listas se pueden comparar.

        Args:
            val_sensor: Valores de la contraparte real.
            val_twin: Valores de la contraparte digital.
            metric_name: Nombre de la métrica, para el mensaje de error.
            check_numeric: Si es True, exige que todos los valores sean números finitos.

        Raises:
            ValueError: Si las listas están vacías, tienen distinta longitud o no son numéricas.
        """
        if not isinstance(val_sensor, list) or not isinstance(val_twin, list):
            raise ValueError(f"{metric_name}: los datos deben ser listas.")
        if not val_sensor or not val_twin:
            raise ValueError(f"{metric_name}: las listas no pueden estar vacías.")
        if len(val_sensor) != len(val_twin):
            raise ValueError(f"{metric_name}: las listas deben tener la misma longitud.")
        if check_numeric:
            for value in (*val_sensor, *val_twin):
                if isinstance(value, bool) or not isinstance(value, Real) or not np.isfinite(value):
                    raise ValueError(f"{metric_name}: todos los valores deben ser números finitos.")
