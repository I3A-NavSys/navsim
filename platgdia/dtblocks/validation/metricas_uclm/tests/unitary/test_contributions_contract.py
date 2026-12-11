"""Réplica local del test de contrato de PlatGDIA para las métricas calculation_*.

La plataforma ejecuta su propio test de contrato; este solo adelanta en local las mismas comprobaciones.
"""

import copy
import inspect
import math
import re

import pytest

from metrics_rules_uclm import CalculationMetrics

SAMPLE_INPUTS = {
    "numeric": ([1.0, 2.0, 3.0], [1.1, 2.0, 2.9]),
    "categorical": (["[0.0, 0.0, 0.0, 0.0]", "[1.0, 2.0, 5.0, 10.0]"], ["[0.0, 0.0, 0.0, 0.0]", "[1.0, 2.5, 5.0, 10.0]"]),
}

# Las métricas de estado necesitan solicitudes con éxito, no waypoints
STATUS_SAMPLE = (["éxito", "cancelada", "éxito"], ["éxito", "cancelada", "cancelada"])

METRICS = [name for name, _ in inspect.getmembers(CalculationMetrics, inspect.isfunction) if name.startswith("calculation_")]


def _sample(name: str) -> tuple[list, list]:
    if name.startswith("calculation_success_rate"):
        return STATUS_SAMPLE
    return SAMPLE_INPUTS[getattr(CalculationMetrics, name).metric_data]


def _method(name: str):
    return getattr(CalculationMetrics(), name)


@pytest.mark.parametrize("name", METRICS)
def test_decorador_y_nombre(name):
    """Lleva el decorador @metric y un nombre en minúsculas y snake_case."""
    function = getattr(CalculationMetrics, name)
    assert re.fullmatch(r"calculation_[a-z0-9_]+", name)
    assert function.metric_data in SAMPLE_INPUTS
    assert isinstance(function.lower_is_better, bool)


@pytest.mark.parametrize("name", METRICS)
def test_devuelve_float_finito(name):
    """Devuelve un float finito."""
    sensor, twin = _sample(name)
    result = _method(name)(sensor, twin)
    assert isinstance(result, float)
    assert math.isfinite(result)


@pytest.mark.parametrize("name", METRICS)
def test_tamanos_distintos_o_vacias(name):
    """Lanza ValueError con listas de distinto tamaño o vacías."""
    sensor, twin = _sample(name)
    with pytest.raises(ValueError):
        _method(name)(sensor, twin[:1])
    with pytest.raises(ValueError):
        _method(name)([], [])


@pytest.mark.parametrize("name", METRICS)
def test_no_modifica_entradas_y_es_determinista(name):
    """No modifica sus entradas y da siempre el mismo resultado."""
    sensor, twin = _sample(name)
    sensor_copy, twin_copy = copy.deepcopy(sensor), copy.deepcopy(twin)
    first = _method(name)(sensor, twin)
    assert _method(name)(sensor, twin) == first
    assert sensor == sensor_copy
    assert twin == twin_copy


@pytest.mark.parametrize("name", METRICS)
def test_parametros_extra_con_valor_por_defecto(name):
    """Todos los parámetros extra tienen valor por defecto."""
    parameters = list(inspect.signature(getattr(CalculationMetrics, name)).parameters.values())[3:]
    assert all(parameter.default is not inspect.Parameter.empty for parameter in parameters)
