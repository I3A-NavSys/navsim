# Plantilla de métrica para PlatGDIA
#
# Dónde va: dentro de la clase CalculationMetrics, en src/app/rules/metrics_rules.py.
# El decorador `metric` ya está importado en ese fichero.
# Copia el método, cambia el nombre (calculation_<tu_nombre>) y el cálculo.
# No hay que registrar nada en ningún otro sitio.
#
# Ejemplo completo: MAPE (error porcentual absoluto medio).


    @metric(data="numeric", lower_is_better=True)
    def calculation_mape(self, val_sensor: list[float], val_twin: list[float]) -> float:
        """Calcula el Error Porcentual Absoluto Medio (MAPE), en porcentaje.

        Args:
            val_sensor: Valores reales del sensor.
            val_twin: Predicciones del gemelo, en el mismo orden.

        Returns:
            MAPE en porcentaje (0 = predicción perfecta).

        Raises:
            ValueError: Si las listas no son válidas o algún valor real es 0.
        """
        try:
            self._validate_inputs(val_sensor, val_twin, "MAPE", check_numeric=True)
            real = np.asarray(val_sensor, dtype=float)
            pred = np.asarray(val_twin, dtype=float)
            if np.any(real == 0):
                raise ValueError("no se puede calcular si algún valor real es 0.")
            return float(np.mean(np.abs((real - pred) / real)) * 100)
        except Exception as e:
            raise ValueError(f"Error al calcular el MAPE: {str(e)}") from e
