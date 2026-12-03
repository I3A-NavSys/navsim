"""Aplica en local las métricas de la UCLM a los CSV de comparación, como lo haría la Fase 3 de PlatGDIA.

Lee comparaciones_gd2.json (o el JSON que se pase como argumento), carga cada CSV, prepara las columnas
según el decorador de cada métrica, calcula la métrica, la redondea a 4 decimales y la evalúa contra sus
umbrales: CORRECTO, FALLO o INFO (sin umbrales). Solo muestra los resultados por pantalla.

Uso: python aplicar_comparaciones.py [comparaciones.json]
"""

import json
import math
import sys
from pathlib import Path

import pandas as pd

sys.path.insert(0, str(Path(__file__).parent / "src"))

from metrics_rules_uclm import CalculationMetrics  # noqa: E402


def prepare_columns(data: pd.DataFrame, real_column: str, pred_column: str, data_type: str) -> tuple[list, list]:
    """Convierte las dos columnas según el tipo de datos de la métrica y descarta las filas con huecos.

    Args:
        data: Contenido del CSV.
        real_column: Columna de la contraparte real.
        pred_column: Columna de la contraparte digital.
        data_type: Tipo de datos del decorador @metric ("numeric" o "categorical").

    Returns:
        Las listas de valores reales y digitales, con la misma longitud.
    """
    columns = data[[real_column, pred_column]].apply(lambda column: column.astype(str).str.strip()).replace({"": None, "nan": None})
    if data_type == "numeric":
        columns = columns.apply(pd.to_numeric, errors="coerce")
    columns = columns.dropna()
    return columns[real_column].tolist(), columns[pred_column].tolist()


def evaluate(value: float | None, limits: dict) -> str:
    """Decide el estado de una métrica a partir de sus umbrales opcionales min y max.

    Args:
        value: Valor de la métrica, o None si no se pudo calcular.
        limits: Entrada de la métrica en el JSON, con las claves opcionales min y max.

    Returns:
        CORRECTO, FALLO o INFO.
    """
    if value is None:
        return "FALLO"
    if "min" not in limits and "max" not in limits:
        return "INFO"
    if "min" in limits and value < limits["min"]:
        return "FALLO"
    if "max" in limits and value > limits["max"]:
        return "FALLO"
    return "CORRECTO"


def main() -> int:
    """Aplica todas las comparaciones del JSON y muestra los resultados.

    Returns:
        0 si todas las métricas con umbrales son CORRECTO, 1 en otro caso.
    """
    config_path = Path(sys.argv[1] if len(sys.argv) > 1 else Path(__file__).parent / "comparaciones_gd2.json")
    config = json.loads(config_path.read_text(encoding="utf-8"))
    calculator = CalculationMetrics()
    all_passed = True
    for comparison in config["comparaciones"]:
        block = comparison["fase_3_accuracy"]
        csv_path = (config_path.parent / block["file"]).resolve()
        data = pd.read_csv(csv_path, encoding="utf-8-sig", dtype=str, keep_default_na=False)
        data.columns = [column.strip() for column in data.columns]
        print(f"\n{comparison['nombre']} ({csv_path.name}, {len(data)} filas)")
        for entry in block["metrics"]:
            method = getattr(calculator, f"calculation_{entry['name'].lower().replace('-', '_')}", None)
            if method is None:
                print(f"  {entry['name']}: no existe, se ignora")
                continue
            real, pred = prepare_columns(data, block["map_columns"]["real"], block["map_columns"]["pred"], method.metric_data)
            try:
                value = round(method(real, pred), 4)
                if not math.isfinite(value):
                    raise ValueError("valor no finito")
                detail = ""
            except ValueError as error:
                value, detail = None, f" ({error})"
            status = evaluate(value, entry)
            all_passed = all_passed and status != "FALLO"
            limits = ", ".join(f"{key} {entry[key]}" for key in ("min", "max") if key in entry) or "sin umbrales"
            print(f"  {entry['name']}: {value if value is not None else 0} [{limits}] -> {status}{detail}")
    return 0 if all_passed else 1


if __name__ == "__main__":
    sys.exit(main())
