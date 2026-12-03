"""Métricas de la UCLM para la Fase 3 (Simulación y comparación) de PlatGDIA.

Validan el GD2 (UAM/UTM) comparando las contrapartes real y digital del gestor del espacio aéreo:

- Nivel 1, planes de vuelo ante peticiones idénticas y la misma semilla: cada waypoint debe coincidir
  exactamente. Métricas: waypoint_mismatch_count, paired_euclidean_distance y hausdorff_distance.
- Nivel 2, comportamiento durante un periodo de operación con semillas distintas. Latencia de resolución:
  relative_difference (informativa), equivalence_pvalue y ks_statistic. Estado de las solicitudes:
  status_proportion_difference (informativa) y success_rate_equivalence_pvalue.

Los métodos de la clase CalculationMetrics son los que se copian en la clase del mismo nombre de
src/app/rules/metrics_rules.py. La clase base y el decorador vienen de un sustituto local de la plataforma.
"""

import numpy as np
import pandas as pd
from scipy.spatial import KDTree
from scipy.stats import ks_2samp, norm, ttest_ind

from platgdia_stub import CalculationMetricsBase, metric


class CalculationMetrics(CalculationMetricsBase):
    """Métricas de comparación entre contrapartes aportadas por la UCLM."""

    # ------------------------------------------------------------------------------------------------
    # Nivel 2: comparación de series agregadas
    # ------------------------------------------------------------------------------------------------

    @metric(data="numeric", lower_is_better=True)
    def calculation_relative_difference(self, val_sensor: list[float], val_twin: list[float]) -> float:
        """Calcula la diferencia relativa, en porcentaje, entre las medias de ambas contrapartes.

        Fórmula: |media(gemelo) - media(real)| / |media(real)| * 100. Con series de la misma longitud
        equivale a comparar los totales: 100 solicitudes reales frente a 97 digitales dan un 3 %.
        La comparación no es fila a fila: en el nivel 2 las semillas son distintas y las filas de ambas
        contrapartes no corresponden a las mismas solicitudes. Sirve, por ejemplo, para la latencia de resolución.

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0,
        por lo que su degradación no se detectaría (la Fase 4 no aplica al GD2).

        Args:
            val_sensor: Serie por minuto de la contraparte real (referencia).
            val_twin: Serie por minuto de la contraparte digital, del mismo periodo.

        Returns:
            Diferencia relativa en porcentaje, mayor o igual que 0 (0 = mismo valor medio).

        Raises:
            ValueError: Si las listas no son válidas o la media de la contraparte real es 0.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "RELATIVE_DIFFERENCE", check_numeric=True)
            real_mean = float(np.mean(np.asarray(val_sensor, dtype=float)))
            twin_mean = float(np.mean(np.asarray(val_twin, dtype=float)))
            if real_mean == 0:
                raise ValueError("no se puede calcular si la media de la contraparte real es 0.")
            result = abs(twin_mean - real_mean) / abs(real_mean) * 100
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return float(result)
        except Exception as e:
            raise ValueError(f"Error al calcular la diferencia relativa: {str(e)}") from e

    @metric(data="numeric", lower_is_better=True)
    def calculation_equivalence_pvalue(self, val_sensor: list[float], val_twin: list[float], margin_pct: float = 5.0) -> float:
        """Prueba de equivalencia (TOST) de las medias de ambas contrapartes con un margen de ±margin_pct %.

        Aplica dos pruebas t de Welch unilaterales (Schuirmann, 1987). Las hipótesis nulas son que la media
        digital es menor que la real menos el margen, y que es mayor que la real más el margen, con un margen
        de margin_pct % de la media real. Devuelve el mayor de los dos p-valores: si es menor que 0,05, la
        diferencia de medias está dentro de ±margin_pct % con un 95 % de confianza. Tiene en cuenta la
        variabilidad y el número de valores, así que con pocas muestras muy dispersas no demuestra la
        equivalencia. No compara fila a fila. Si las dos contrapartes no tienen variabilidad, la decisión es
        directa: 0 si la diferencia está dentro del margen y 1 si no.

        Args:
            val_sensor: Valores de la contraparte real (por ejemplo, latencias de resolución en segundos).
            val_twin: Valores de la contraparte digital.
            margin_pct: Margen de equivalencia, en porcentaje de la media real (5 por defecto).

        Returns:
            p-valor entre 0 y 1 (0 = equivalencia demostrada). Criterio: "max": 0.05.

        Raises:
            ValueError: Si las listas no son válidas, tienen menos de 2 valores, la media real es 0 o el
                margen no es positivo.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "EQUIVALENCE_PVALUE", check_numeric=True)
            if not np.isfinite(margin_pct) or margin_pct <= 0:
                raise ValueError("el margen debe ser un número positivo.")
            real = np.asarray(val_sensor, dtype=float)
            twin = np.asarray(val_twin, dtype=float)
            if len(real) < 2 or len(twin) < 2:
                raise ValueError("se necesitan al menos 2 valores por contraparte.")
            real_mean = float(np.mean(real))
            if real_mean == 0:
                raise ValueError("no se puede calcular si la media de la contraparte real es 0.")
            margin = abs(real_mean) * margin_pct / 100
            if np.var(real) == 0 and np.var(twin) == 0:
                return 0.0 if abs(float(np.mean(twin)) - real_mean) < margin else 1.0
            p_lower = ttest_ind(twin + margin, real, equal_var=False, alternative="greater").pvalue
            p_upper = ttest_ind(twin - margin, real, equal_var=False, alternative="less").pvalue
            result = float(max(p_lower, p_upper))
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return result
        except Exception as e:
            raise ValueError(f"Error al calcular la prueba de equivalencia: {str(e)}") from e

    @metric(data="numeric", lower_is_better=True)
    def calculation_ks_statistic(self, val_sensor: list[float], val_twin: list[float]) -> float:
        """Calcula el estadístico D de Kolmogorov-Smirnov entre las distribuciones de ambas contrapartes.

        D es la mayor distancia vertical entre las funciones de distribución acumulada empíricas de las dos
        muestras (scipy.stats.ks_2samp). Mide cuánto se separan las distribuciones, no solo sus medias: dos
        latencias con la misma media y distinta forma (una estable y otra con picos) dan un D alto. A
        diferencia del p-valor, no depende tanto del número de valores. No compara fila a fila.

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0.

        Args:
            val_sensor: Valores de la contraparte real (por ejemplo, latencias de resolución en segundos).
            val_twin: Valores de la contraparte digital.

        Returns:
            D entre 0 (mismas distribuciones) y 1 (distribuciones sin solapamiento). Criterio: "max": 0.1.

        Raises:
            ValueError: Si las listas no son válidas o el resultado no es finito.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "KS_STATISTIC", check_numeric=True)
            real = np.asarray(val_sensor, dtype=float)
            twin = np.asarray(val_twin, dtype=float)
            result = float(ks_2samp(real, twin).statistic)
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return result
        except Exception as e:
            raise ValueError(f"Error al calcular el estadístico de Kolmogorov-Smirnov: {str(e)}") from e

    @metric(data="categorical", lower_is_better=True)
    def calculation_status_proportion_difference(self, val_sensor: list[str], val_twin: list[str]) -> float:
        """Compara la proporción de cada estado de las solicitudes (éxito, fallo, cancelada...) en ambas contrapartes.

        Para cada estado calcula el porcentaje de solicitudes que lo tienen en cada contraparte y devuelve la
        mayor diferencia, en puntos porcentuales. Los estados se toman de los datos, sin espacios y en
        minúsculas, así que admite cualquier conjunto de estados. No compara fila a fila. Por ejemplo, 50 %
        de éxitos y 25 % de fallos en la real frente a 75 % y 0 % en la digital dan 25.

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0.

        Args:
            val_sensor: Estado de cada solicitud en la contraparte real.
            val_twin: Estado de cada solicitud en la contraparte digital.

        Returns:
            Mayor diferencia entre proporciones, en puntos porcentuales, entre 0 y 100.

        Raises:
            ValueError: Si las listas no son válidas.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "STATUS_PROPORTION_DIFFERENCE", check_numeric=False)
            real = pd.Series([str(value).strip().lower() for value in val_sensor])
            twin = pd.Series([str(value).strip().lower() for value in val_twin])
            difference = real.value_counts(normalize=True).sub(twin.value_counts(normalize=True), fill_value=0)
            return float(difference.abs().max() * 100)
        except Exception as e:
            raise ValueError(f"Error al calcular la diferencia de proporciones de estados: {str(e)}") from e

    @metric(data="categorical", lower_is_better=True)
    def calculation_success_rate_equivalence_pvalue(
        self, val_sensor: list[str], val_twin: list[str], margin_pp: float = 5.0, success_label: str = "éxito"
    ) -> float:
        """Prueba de equivalencia (TOST) de la tasa de éxito de ambas contrapartes con un margen de ±margin_pp puntos.

        La tasa de éxito es la proporción de solicitudes con el estado success_label (sin espacios y en
        minúsculas). Aplica dos pruebas z unilaterales para la diferencia de dos proporciones, con error típico
        no agrupado. Devuelve el mayor de los dos p-valores: si es menor que 0,05, la diferencia de tasas de
        éxito está dentro de ±margin_pp puntos porcentuales con un 95 % de confianza. No compara fila a fila.
        Si las dos tasas son 0 o 1, la decisión es directa: 0 si la diferencia está dentro del margen y 1 si no.

        Args:
            val_sensor: Estado de cada solicitud en la contraparte real.
            val_twin: Estado de cada solicitud en la contraparte digital.
            margin_pp: Margen de equivalencia, en puntos porcentuales (5 por defecto).
            success_label: Estado que cuenta como éxito ("éxito" por defecto).

        Returns:
            p-valor entre 0 y 1 (0 = equivalencia demostrada). Criterio: "max": 0.05.

        Raises:
            ValueError: Si las listas no son válidas o el margen no está entre 0 y 100.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "SUCCESS_RATE_EQUIVALENCE_PVALUE", check_numeric=False)
            if not np.isfinite(margin_pp) or not 0 < margin_pp < 100:
                raise ValueError("el margen debe estar entre 0 y 100 puntos porcentuales.")
            label = success_label.strip().lower()
            real = np.array([str(value).strip().lower() == label for value in val_sensor], dtype=float)
            twin = np.array([str(value).strip().lower() == label for value in val_twin], dtype=float)
            p_real, p_twin = float(np.mean(real)), float(np.mean(twin))
            difference = p_twin - p_real
            margin = margin_pp / 100
            std_error = np.sqrt(p_real * (1 - p_real) / len(real) + p_twin * (1 - p_twin) / len(twin))
            if std_error == 0:
                return 0.0 if abs(difference) < margin else 1.0
            p_lower = norm.sf((difference + margin) / std_error)
            p_upper = norm.cdf((difference - margin) / std_error)
            result = float(max(p_lower, p_upper))
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return result
        except Exception as e:
            raise ValueError(f"Error al calcular la prueba de equivalencia de la tasa de éxito: {str(e)}") from e

    # ------------------------------------------------------------------------------------------------
    # Nivel 1: comparación de planes de vuelo (columna vectorial, un waypoint por fila)
    # ------------------------------------------------------------------------------------------------

    @staticmethod
    def _as_waypoints(values: list, time_weight: float = 1.0) -> np.ndarray:
        """Convierte una columna vectorial en una matriz con un waypoint por fila.

        Cada valor es un waypoint con sus componentes de posición seguidas del tiempo, por ejemplo
        [x, y, z, t]. Se admite como secuencia de números o como texto ("[1.0, 2.0, 3.0, 4.0]" o "1.0;2.0;3.0;4.0").

        Args:
            values: Waypoints de una contraparte, en orden.
            time_weight: Factor por el que se multiplica la componente temporal (la última).

        Returns:
            Matriz de floats de forma (número de waypoints, número de componentes).

        Raises:
            ValueError: Si algún waypoint no se puede interpretar, los waypoints no tienen todos el mismo
                número de componentes, algún valor no es finito o time_weight no es válido.
        """
        if not np.isfinite(time_weight) or time_weight < 0:
            raise ValueError("el peso de la componente temporal debe ser un número finito mayor o igual que 0.")
        rows = []
        for value in values:
            if isinstance(value, str):
                parts = [part for part in value.strip().strip("[]()").replace(";", ",").split(",") if part.strip()]
            else:
                parts = list(value)
            rows.append([float(part) for part in parts])
        lengths = {len(row) for row in rows}
        if len(lengths) != 1 or 0 in lengths:
            raise ValueError("todos los waypoints deben tener el mismo número de componentes, y al menos una.")
        points = np.asarray(rows, dtype=float)
        if not np.all(np.isfinite(points)):
            raise ValueError("todas las componentes de los waypoints deben ser números finitos.")
        points[:, -1] *= time_weight
        return points

    def _paired_waypoints(self, val_sensor: list, val_twin: list, metric_name: str, time_weight: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
        """Valida las dos columnas vectoriales y las convierte en matrices de waypoints comparables.

        Args:
            val_sensor: Waypoints de la contraparte real.
            val_twin: Waypoints de la contraparte digital.
            metric_name: Nombre de la métrica, para los mensajes de error.
            time_weight: Factor por el que se multiplica la componente temporal.

        Returns:
            Las matrices de waypoints real y digital, con las mismas dimensiones.

        Raises:
            ValueError: Si las listas no son válidas o los waypoints de ambas contrapartes no tienen
                el mismo número de componentes.
        """
        self._validate_inputs(val_sensor, val_twin, metric_name, check_numeric=False)
        real = self._as_waypoints(val_sensor, time_weight)
        twin = self._as_waypoints(val_twin, time_weight)
        if real.shape[1] != twin.shape[1]:
            raise ValueError("los waypoints de ambas contrapartes tienen distinto número de componentes.")
        return real, twin

    @metric(data="categorical", lower_is_better=True)
    def calculation_waypoint_mismatch_count(self, val_sensor: list, val_twin: list) -> float:
        """Cuenta los waypoints de la contraparte digital que no coinciden exactamente con los de la real.

        Compara cada par de waypoints homólogos (misma fila) componente a componente, incluido el tiempo.
        Con peticiones idénticas y la misma semilla, el criterio de aceptación es 0 ("max": 0). Devuelve
        un recuento y no una distancia para que el redondeo a 4 decimales no oculte diferencias pequeñas.

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0.

        Args:
            val_sensor: Waypoints de la contraparte real, uno por fila (por ejemplo [x, y, z, t]).
            val_twin: Waypoints de la contraparte digital, en el mismo orden.

        Returns:
            Número de waypoints distintos, entre 0 y el número de filas.

        Raises:
            ValueError: Si las listas no son válidas o algún waypoint no se puede interpretar.
        """
        try:
            real, twin = self._paired_waypoints(val_sensor, val_twin, "WAYPOINT_MISMATCH_COUNT")
            return float(np.count_nonzero(np.any(real != twin, axis=1)))
        except Exception as e:
            raise ValueError(f"Error al calcular los waypoints distintos: {str(e)}") from e

    @metric(data="categorical", lower_is_better=True)
    def calculation_paired_euclidean_distance(self, val_sensor: list, val_twin: list, time_weight: float = 1.0) -> float:
        """Calcula la máxima distancia euclídea entre waypoints homólogos de ambas contrapartes.

        Para cada fila se calcula la distancia entre el waypoint real y el digital, incluida la componente
        temporal multiplicada por time_weight, y se devuelve la mayor: indica cuánto divergen los planes en
        su peor tramo. El criterio de normalización entre espacio y tiempo se definirá en la T4.1.

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0.

        Args:
            val_sensor: Waypoints de la contraparte real, uno por fila (por ejemplo [x, y, z, t]).
            val_twin: Waypoints de la contraparte digital, en el mismo orden.
            time_weight: Factor por el que se multiplica la componente temporal (1.0 por defecto).

        Returns:
            Distancia máxima, mayor o igual que 0, en las unidades de los waypoints.

        Raises:
            ValueError: Si las listas no son válidas o algún waypoint no se puede interpretar.
        """
        try:
            real, twin = self._paired_waypoints(val_sensor, val_twin, "PAIRED_EUCLIDEAN_DISTANCE", time_weight)
            result = float(np.max(np.linalg.norm(real - twin, axis=1)))
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return result
        except Exception as e:
            raise ValueError(f"Error al calcular la distancia euclídea emparejada: {str(e)}") from e

    @metric(data="categorical", lower_is_better=True)
    def calculation_hausdorff_distance(self, val_sensor: list, val_twin: list, time_weight: float = 1.0) -> float:
        """Calcula la distancia de Hausdorff entre los recorridos de ambas contrapartes.

        Es la mayor distancia entre un waypoint de un recorrido y el waypoint más próximo del otro, en
        ambos sentidos y sin tener en cuenta el orden. Usa árboles k-d, con coste O(n log n).

        Su valor ideal es 0. En la Comparación de robustez, un valor base de 0 da siempre variación 0.

        Args:
            val_sensor: Waypoints de la contraparte real, uno por fila (por ejemplo [x, y, z, t]).
            val_twin: Waypoints de la contraparte digital.
            time_weight: Factor por el que se multiplica la componente temporal (1.0 por defecto).

        Returns:
            Distancia de Hausdorff, mayor o igual que 0, en las unidades de los waypoints.

        Raises:
            ValueError: Si las listas no son válidas o algún waypoint no se puede interpretar.
        """
        try:
            real, twin = self._paired_waypoints(val_sensor, val_twin, "HAUSDORFF_DISTANCE", time_weight)
            real_to_twin = KDTree(twin).query(real)[0]
            twin_to_real = KDTree(real).query(twin)[0]
            result = float(max(np.max(real_to_twin), np.max(twin_to_real)))
            if not np.isfinite(result):
                raise ValueError("el resultado no es un número finito.")
            return result
        except Exception as e:
            raise ValueError(f"Error al calcular la distancia de Hausdorff: {str(e)}") from e
