# Tests de la plantilla de anomalía (drift)
#
# Dónde van: dentro de la clase de tests de tests/unitary/test_robustness_rules.py,
# que ya tiene el fixture `rules`.
# Los tests de contrato (misma longitud, huecos, no modificar la entrada,
# determinismo, lista vacía, parámetros con valor por defecto) se ejecutan solos
# sobre tu anomalía: aquí solo prueba lo específico.


    def test_apply_drift_valor_conocido(self, rules):
        """Con un 10 % de deriva, el primer valor no cambia y el último sube un 10 %."""
        result = rules.apply_drift([10.0, 10.0, 10.0], max_drift_pct=0.1)
        assert result[0] == pytest.approx(10.0)
        assert result[-1] == pytest.approx(11.0)

    def test_apply_drift_conserva_huecos(self, rules):
        """Los valores nulos siguen siendo nulos."""
        assert rules.apply_drift([1.0, None, 3.0])[1] is None

    def test_apply_drift_parametro_fuera_de_rango(self, rules):
        """Un parámetro fuera de rango lanza ValueError."""
        with pytest.raises(ValueError):
            rules.apply_drift([1.0, 2.0], max_drift_pct=1.5)
