# Tests de la plantilla de métrica (MAPE)
#
# Dónde van: dentro de la clase TestMetrics, en tests/unitary/test_metrics_rules.py.
# Los tests de contrato (tamaños distintos, listas vacías, resultado finito,
# determinismo) se ejecutan solos sobre tu métrica: aquí solo prueba lo específico.


    def test_calculation_mape(self):
        """Errores del 10 % y del 20 % dan un MAPE del 15 %."""
        result = self.metrics_calculator.calculation_mape([10.0, 20.0], [11.0, 16.0])
        assert result == pytest.approx(15.0)

    def test_calculation_mape_prediccion_perfecta(self):
        """Una predicción igual a la realidad da MAPE 0."""
        assert self.metrics_calculator.calculation_mape([1.0, 2.0, 3.0], [1.0, 2.0, 3.0]) == 0.0

    def test_calculation_mape_valor_real_cero(self):
        """Un valor real 0 hace el MAPE indefinido: ValueError, nunca NaN ni infinito."""
        with pytest.raises(ValueError):
            self.metrics_calculator.calculation_mape([0.0, 2.0], [1.0, 2.0])
