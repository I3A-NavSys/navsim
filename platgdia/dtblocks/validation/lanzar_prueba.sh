#!/bin/bash
# Lanza la prueba de nivel 2 sin supervisión: primero la contraparte digital (Docker) y después la real.
# Cada una se detiene sola y sus resultados quedan en validation/resultados/<fecha>/{digital,real}.
#
# Uso: ./lanzar_prueba.sh [duración de cada contraparte] [semilla digital] [semilla real]
# Por defecto: 15m, semilla 0 en la digital y semilla 1 en la real

set -um  # -m: cada proceso en segundo plano tiene su propio grupo, para poder enviarle Ctrl+C (SIGINT)

DURATION="${1:-15m}"
DIGITAL_SEED="${2:-0}"
REAL_SEED="${3:-1}"
VALIDATION_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DTBLOCKS_DIR="$(dirname "$VALIDATION_DIR")"
PYTHON="$DTBLOCKS_DIR/../../.venv/bin/python"
RESULTS_DIR="$VALIDATION_DIR/resultados/$(date +%Y-%m-%d_%H-%M-%S)"
RUN_PID=""

digital() { docker compose -f "$DTBLOCKS_DIR/docker-compose.yml" "$@"; }
broker() { docker compose -f "$VALIDATION_DIR/docker-compose.yml" "$@"; }

cleanup() {
    [ -n "$RUN_PID" ] && kill -INT -- "-$RUN_PID" 2>/dev/null && wait "$RUN_PID"
    digital down >/dev/null 2>&1
    broker down >/dev/null 2>&1
}
trap cleanup EXIT
trap 'exit 130' INT TERM

fail() { echo "ERROR: $1" >&2; exit 1; }

wait_broker() {
    for _ in $(seq 30); do
        (exec 3<>/dev/tcp/localhost/1883) 2>/dev/null && return
        sleep 1
    done
    fail "el broker MQTT no responde en el puerto 1883"
}

# Espera la duración indicada, envía Ctrl+C al grupo y espera a que el validador guarde los resultados
run_and_stop() {
    sleep "$DURATION"
    kill -0 "$RUN_PID" 2>/dev/null || { RUN_PID=""; fail "la ejecución terminó antes de tiempo; mira $RESULTS_DIR"; }
    # En la real, primero solo al validador: real_twin.py lo mataría a los 30 s y el JSON de 15 min tarda en guardarse
    local validator
    validator=$(pgrep -P "$RUN_PID" -f validation_dtb.py)
    if [ -n "$validator" ]; then
        kill -INT "$validator"
        while kill -0 "$validator" 2>/dev/null && [ "$(ps -o stat= -p "$validator" | cut -c1)" != "Z" ]; do sleep 1; done
    fi
    kill -INT -- "-$RUN_PID"
    wait "$RUN_PID"
    RUN_PID=""
}

save_results() {
    local target="$RESULTS_DIR/$1"
    mv "$VALIDATION_DIR"/missions_validation*.{csv,json} "$VALIDATION_DIR"/waypoints_*.csv "$target/" 2>/dev/null
    "$PYTHON" -c 'import json, sys; print(sys.argv[2] + ":", len(json.load(open(sys.argv[1]))), "solicitudes guardadas")' \
        "$target/missions_validation.json" "$1" || fail "no se guardaron bien los resultados de la contraparte $1"
}

[[ "$DIGITAL_SEED" =~ ^[0-9]+$ && "$REAL_SEED" =~ ^[0-9]+$ ]] || fail "las semillas deben ser enteros mayores o iguales que 0"
(exec 3<>/dev/tcp/localhost/1883) 2>/dev/null && fail "el puerto 1883 ya está en uso; cierra antes la otra ejecución"
compgen -G "$VALIDATION_DIR/missions_validation*" >/dev/null && fail "hay resultados anteriores (missions_validation*) en $VALIDATION_DIR; muévelos antes"
RANDOM_SEED="$DIGITAL_SEED" digital config | grep -q "RANDOM_SEED: \"$DIGITAL_SEED\"" || fail "la semilla digital no llega al gestor de clientes; revisa RANDOM_SEED en docker-compose.yml"
mkdir -p "$RESULTS_DIR"/{digital,real}
printf 'duracion=%s\nsemilla_digital=%s\nsemilla_real=%s\n' "$DURATION" "$DIGITAL_SEED" "$REAL_SEED" >"$RESULTS_DIR/parametros.txt"

echo "[1/2] Contraparte digital ($DURATION, semilla $DIGITAL_SEED), inicio $(date +%H:%M:%S)"
digital up -d mqtt_dtblock || fail "no se pudo arrancar el broker digital"
wait_broker
# El validador arranca antes que los DTBlocks para no perder ninguna solicitud
"$PYTHON" "$VALIDATION_DIR/validation_dtb.py" >"$RESULTS_DIR/digital/validador.log" 2>&1 &
RUN_PID=$!
sleep 2
RANDOM_SEED="$DIGITAL_SEED" digital up -d || fail "no se pudieron arrancar los DTBlocks"
run_and_stop
digital ps -a >"$RESULTS_DIR/digital/contenedores.txt"
digital logs --no-color >"$RESULTS_DIR/digital/dtblocks.log" 2>&1
digital down
save_results digital

echo "[2/2] Contraparte real ($DURATION, semilla $REAL_SEED), inicio $(date +%H:%M:%S)"
broker up -d || fail "no se pudo arrancar el broker"
wait_broker
# El .env apunta al broker de Docker; fuera de Docker es localhost
MQTT_HOST_ADDRESS=localhost RANDOM_SEED="$REAL_SEED" "$PYTHON" "$VALIDATION_DIR/real_twin.py" >"$RESULTS_DIR/real/real_twin.log" 2>&1 &
RUN_PID=$!
run_and_stop
save_results real

echo "Terminado a las $(date +%H:%M:%S). Resultados en $RESULTS_DIR"
