"""Tests específicos de las métricas de la UCLM (los de contrato están en test_contributions_contract.py)."""

import math

import pytest
from scipy import stats

from metrics_rules_uclm import CalculationMetrics


class TestMetrics:
    """Valores conocidos calculados a mano y casos límite de cada métrica."""

    def setup_method(self):
        """Crea la calculadora de métricas antes de cada test."""
        self.metrics_calculator = CalculationMetrics()

    # Nivel 2: relative_difference

    def test_calculation_relative_difference(self):
        """100 solicitudes reales frente a 97 digitales dan una diferencia del 3 %."""
        assert self.metrics_calculator.calculation_relative_difference([100.0], [97.0]) == pytest.approx(3.0)

    def test_calculation_relative_difference_por_encima(self):
        """La diferencia es la misma si la contraparte digital supera a la real: 103 frente a 100 da un 3 %."""
        assert self.metrics_calculator.calculation_relative_difference([100.0], [103.0]) == pytest.approx(3.0)

    def test_calculation_relative_difference_series(self):
        """Medias de 15 (real) y 13,5 (digital) dan un 10 %, aunque las filas no se correspondan."""
        assert self.metrics_calculator.calculation_relative_difference([10.0, 20.0], [18.0, 9.0]) == pytest.approx(10.0)

    def test_calculation_relative_difference_media_real_cero(self):
        """Una media real de 0 hace la diferencia relativa indefinida: ValueError, nunca NaN ni infinito."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_relative_difference([0.0, 0.0], [1.0, 2.0])

    # Nivel 2: equivalence_pvalue

    def test_calculation_equivalence_pvalue(self):
        """Medias iguales (10), varianza 1, n = 3 y margen 0,5: t = 0,5 / sqrt(2/3) con 4 grados de libertad."""
        result = self.metrics_calculator.calculation_equivalence_pvalue([9.0, 10.0, 11.0], [11.0, 9.0, 10.0])
        assert result == pytest.approx(stats.t.sf(0.5 / math.sqrt(2 / 3), df=4))

    def test_calculation_equivalence_pvalue_sin_variabilidad(self):
        """Sin variabilidad: 3 % de diferencia está dentro del margen (0) y 10 % no lo está (1)."""
        assert self.metrics_calculator.calculation_equivalence_pvalue([100.0, 100.0], [97.0, 97.0]) == 0.0
        assert self.metrics_calculator.calculation_equivalence_pvalue([100.0, 100.0], [110.0, 110.0]) == 1.0

    def test_calculation_equivalence_pvalue_un_valor(self):
        """Con un solo valor por contraparte no hay variabilidad estimable: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_equivalence_pvalue([1.0], [1.0])

    # Nivel 2: ks_statistic

    def test_calculation_ks_statistic(self):
        """[1, 2] frente a [1, 3]: en x = 2 las distribuciones acumuladas valen 1 y 0,5, así que D = 0,5."""
        assert self.metrics_calculator.calculation_ks_statistic([1.0, 2.0], [1.0, 3.0]) == pytest.approx(0.5)

    def test_calculation_ks_statistic_extremos(self):
        """Los mismos valores en otro orden dan D = 0; muestras sin solapamiento dan D = 1."""
        assert self.metrics_calculator.calculation_ks_statistic([0.1, 0.2, 0.3], [0.3, 0.1, 0.2]) == 0.0
        assert self.metrics_calculator.calculation_ks_statistic([1.0, 2.0], [11.0, 12.0]) == 1.0

    def test_calculation_ks_statistic_no_numerico(self):
        """Valores no numéricos: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_ks_statistic([0.1, 0.2], ["a", 0.2])

    # Nivel 2: status_proportion_difference

    def test_calculation_status_proportion_difference(self):
        """Éxito 50 %, fallo 25 %, cancelada 25 % frente a 75 %, 0 %, 25 %: la mayor diferencia es 25 puntos."""
        real = ["éxito", "éxito", "fallo", "cancelada"]
        twin = ["éxito", "éxito", "éxito", "cancelada"]
        assert self.metrics_calculator.calculation_status_proportion_difference(real, twin) == pytest.approx(25.0)

    def test_calculation_status_proportion_difference_mismas_proporciones(self):
        """Las mismas proporciones en otro orden, con espacios y mayúsculas distintas, dan 0."""
        real = ["éxito", "fallo ", "cancelada"]
        twin = ["Cancelada", "éxito", "fallo"]
        assert self.metrics_calculator.calculation_status_proportion_difference(real, twin) == 0.0

    def test_calculation_status_proportion_difference_vacias(self):
        """Listas vacías: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_status_proportion_difference([], [])

    # Nivel 2: success_rate_equivalence_pvalue

    def test_calculation_success_rate_equivalence_pvalue(self):
        """80 % de éxito en ambas con 100 solicitudes: z = 0,05 / sqrt(2 * 0,8 * 0,2 / 100)."""
        states = ["éxito"] * 80 + ["cancelada"] * 20
        result = self.metrics_calculator.calculation_success_rate_equivalence_pvalue(states, list(reversed(states)))
        assert result == pytest.approx(stats.norm.sf(0.05 / math.sqrt(2 * 0.8 * 0.2 / 100)))

    def test_calculation_success_rate_equivalence_pvalue_sin_variabilidad(self):
        """Todas con éxito en ambas contrapartes: diferencia 0, dentro del margen, p-valor 0."""
        assert self.metrics_calculator.calculation_success_rate_equivalence_pvalue(["éxito ", "Éxito"], ["éxito", "éxito"]) == 0.0

    def test_calculation_success_rate_equivalence_pvalue_margen_invalido(self):
        """Un margen fuera de (0, 100): ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_success_rate_equivalence_pvalue(["éxito"], ["éxito"], margin_pp=0.0)

    # Nivel 1: waypoint_mismatch_count

    def test_calculation_waypoint_mismatch_count(self):
        """Solo difiere el tiempo del segundo waypoint: 1 waypoint distinto."""
        real = ["[0.0, 0.0, 0.0, 0.0]", "[1.0, 2.0, 5.0, 10.0]", "[2.0, 2.0, 5.0, 20.0]"]
        twin = ["[0.0, 0.0, 0.0, 0.0]", "[1.0, 2.0, 5.0, 11.0]", "[2.0, 2.0, 5.0, 20.0]"]
        assert self.metrics_calculator.calculation_waypoint_mismatch_count(real, twin) == 1.0

    def test_calculation_waypoint_mismatch_count_identicos(self):
        """Planes idénticos, en texto o como listas, y con enteros o decimales, dan 0."""
        real = ["[300.0, 270.0, 1.75, 19210]", "1.0;2.0;3.0;4.0"]
        twin = [[300, 270, 1.75, 19210.0], (1.0, 2.0, 3.0, 4.0)]
        assert self.metrics_calculator.calculation_waypoint_mismatch_count(real, twin) == 0.0

    def test_calculation_waypoint_mismatch_count_componentes_distintas(self):
        """Waypoints con distinto número de componentes en cada contraparte: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_waypoint_mismatch_count(["[0, 0, 0, 0]"], ["[0, 0, 0]"])

    def test_calculation_waypoint_mismatch_count_texto_invalido(self):
        """Un waypoint que no se puede interpretar: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_waypoint_mismatch_count(["[0, 0, 0, 0]"], ["sin datos"])

    # Nivel 1: paired_euclidean_distance

    def test_calculation_paired_euclidean_distance(self):
        """Un waypoint desplazado (3, 4) en el plano XY está a distancia 5; la máxima es 5."""
        real = ["[0, 0, 0, 0]", "[0, 0, 0, 0]"]
        twin = ["[3, 4, 0, 0]", "[0, 0, 0, 0]"]
        assert self.metrics_calculator.calculation_paired_euclidean_distance(real, twin) == pytest.approx(5.0)

    def test_calculation_paired_euclidean_distance_peso_temporal(self):
        """Un desfase de 2 en el tiempo con peso 0,5 cuenta como distancia 1."""
        result = self.metrics_calculator.calculation_paired_euclidean_distance(["[0, 0, 0, 0]"], ["[0, 0, 0, 2]"], time_weight=0.5)
        assert result == pytest.approx(1.0)

    def test_calculation_paired_euclidean_distance_peso_negativo(self):
        """Un peso temporal negativo está fuera de rango: ValueError."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_paired_euclidean_distance(["[0, 0, 0, 0]"], ["[0, 0, 0, 0]"], time_weight=-1.0)

    # Nivel 1: hausdorff_distance

    def test_calculation_hausdorff_distance(self):
        """Del waypoint real (10, 0, 0, 0) al digital más cercano hay 10; en sentido contrario, como mucho 1."""
        real = ["[0, 0, 0, 0]", "[10, 0, 0, 0]"]
        twin = ["[0, 0, 0, 0]", "[0, 0, 1, 0]"]
        assert self.metrics_calculator.calculation_hausdorff_distance(real, twin) == pytest.approx(10.0)

    def test_calculation_hausdorff_distance_sin_orden(self):
        """Los mismos waypoints en distinto orden dan 0: Hausdorff no tiene en cuenta el orden."""
        real = ["[0, 0, 0, 0]", "[1, 0, 1, 5]"]
        twin = ["[1, 0, 1, 5]", "[0, 0, 0, 0]"]
        assert self.metrics_calculator.calculation_hausdorff_distance(real, twin) == 0.0
