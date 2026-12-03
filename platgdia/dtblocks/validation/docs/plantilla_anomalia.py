# Plantilla de anomalía de robustez para PlatGDIA
#
# Dónde va: dentro de la clase RobustnessRules, en src/app/rules/robustness_rules.py.
# El decorador `anomaly` y la función `is_missing` ya están en ese fichero.
# Copia el método, cambia el nombre (apply_<tu_nombre>) y la transformación.
# No hay que registrar nada en ningún otro sitio.
#
# Ejemplo completo: deriva lineal de un sensor que se descalibra (drift).


    @anomaly(data="numeric")
    def apply_drift(self, data: list[float | None], max_drift_pct: float = 0.1) -> list[float | None]:
        """Simula la deriva lineal de un sensor que se descalibra con el tiempo.

        El primer valor no cambia y el último se desvía ``max_drift_pct`` de su valor;
        los intermedios, en proporción a su posición. Los huecos se conservan.

        Args:
            data: Valores de la columna, en el orden del CSV. Puede contener None o NaN.
            max_drift_pct: Desviación relativa máxima al final de la serie [0.0, 1.0].

        Returns:
            Una lista nueva con la misma longitud que ``data``.

        Raises:
            ValueError: Si ``max_drift_pct`` está fuera de [0.0, 1.0].
        """
        if not data:
            return []
        if not 0 <= max_drift_pct <= 1:
            raise ValueError("La deriva máxima debe estar entre 0 y 1.")

        factors = np.linspace(0.0, max_drift_pct, num=len(data))
        return [value if is_missing(value) else float(value * (1 + factor)) for value, factor in zip(data, factors, strict=True)]
