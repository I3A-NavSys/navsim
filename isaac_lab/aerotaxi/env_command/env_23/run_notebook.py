import argparse
import ast
import base64
import io
import json
import os
import subprocess
import sys
import time
import traceback

import matplotlib
matplotlib.use("Agg")                      
import matplotlib.pyplot as plt
import pandas as pd

parser = argparse.ArgumentParser(description="Ejecuta una libreta y guarda la libreta ejecutada y el log en una carpeta.")
parser.add_argument("libreta", help="ruta de la libreta .ipynb")
parser.add_argument("--salida", required=True, help="carpeta donde se guardan la libreta ejecutada y el log")
parser.add_argument("--continuar", action="store_true", help="seguir ejecutando aunque una celda falle")
args = parser.parse_args()

ruta_nb = os.path.abspath(args.libreta)
seguir_tras_error = args.continuar
DIR_SALIDA = os.path.abspath(args.salida)
os.makedirs(DIR_SALIDA, exist_ok=True)
nombre_base = os.path.splitext(os.path.basename(ruta_nb))[0]
ruta_salida = os.path.join(DIR_SALIDA, nombre_base + "_ejecutada.ipynb")
ruta_log = os.path.join(DIR_SALIDA, nombre_base + ".log")
os.chdir(os.path.dirname(ruta_nb))              


class LogTee:
    """Todo lo que se imprime va a la terminal y al archivo de log."""
    def __init__(self, real, f_log):
        self.real, self.f_log = real, f_log
    def write(self, texto):
        self.real.write(texto)
        self.f_log.write(texto)
        self.f_log.flush()
        return len(texto)
    def flush(self):
        self.real.flush()
    def isatty(self):
        return False
    def __getattr__(self, atributo):
        return getattr(self.real, atributo)


f_log = open(ruta_log, "w", encoding="utf-8")
sys.stdout = LogTee(sys.stdout, f_log)
sys.stderr = LogTee(sys.stderr, f_log)

pd.set_option("display.max_columns", None)
pd.set_option("display.max_rows", 500)
pd.set_option("display.width", 250)
pd.set_option("display.max_colwidth", None)

STDOUT_REAL, STDERR_REAL = sys.stdout, sys.stderr
salidas_celda = []                        
estado = {"n": 0, "cuenta": 0}


def lineas(texto):
    return texto.splitlines(True)


def anadir_texto(nombre, texto):
    if len(salidas_celda) > 0 and salidas_celda[-1]["output_type"] == "stream" and salidas_celda[-1]["name"] == nombre:
        salidas_celda[-1]["text"].extend(lineas(texto))
    else:
        salidas_celda.append({"output_type": "stream", "name": nombre, "text": lineas(texto)})


class Tee:
    """Escribe en la terminal (log en directo) y guarda el texto como salida de la celda."""
    def __init__(self, nombre, real):
        self.nombre, self.real = nombre, real
    def write(self, texto):
        self.real.write(texto)
        anadir_texto(self.nombre, texto)
        return len(texto)
    def flush(self):
        self.real.flush()
    def isatty(self):
        return False
    def __getattr__(self, atributo):
        return getattr(self.real, atributo)


def datos_de(obj):
    """Devuelve el diccionario MIME (text/html + text/plain) de un objeto, o None si no hay nada que mostrar."""
    if obj is None:
        return None
    if hasattr(obj, "to_html") and hasattr(obj, "data"):               
        try:
            html = obj.to_html()
        except Exception:
            html = obj.data.to_html()
        return {"text/html": lineas(html), "text/plain": lineas(obj.data.to_string())}
    if isinstance(obj, (pd.DataFrame, pd.Series)):
        return {"text/html": lineas(obj.to_html()), "text/plain": lineas(obj.to_string())}
    return {"text/plain": lineas(repr(obj))}


def mostrar(*objetos):
    """Equivale a display()."""
    for obj in objetos:
        datos = datos_de(obj)
        if datos is not None:
            salidas_celda.append({"output_type": "display_data", "data": datos, "metadata": {}})


def mostrar_figuras(*args, **kwargs):
    """Equivale a plt.show(): incrusta como PNG todas las figuras abiertas y las cierra."""
    for num in plt.get_fignums():
        buf = io.BytesIO()
        plt.figure(num).savefig(buf, format="png", dpi=100, bbox_inches="tight")
        png = base64.b64encode(buf.getvalue()).decode("ascii")
        salidas_celda.append({"output_type": "display_data", "metadata": {},
                              "data": {"image/png": png, "text/plain": ["<Figure>"]}})
    plt.close("all")


def ejecutar_shell(comando):
    resultado = subprocess.run(comando, shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    print(resultado.stdout, end="")


plt.show = mostrar_figuras
try:
    import IPython.display as ipd
    ipd.display = mostrar                   # para las celdas que hacen "from IPython.display import display"
except Exception:
    pass

G = {"__name__": "__main__", "display": mostrar, "__shell__": ejecutar_shell, "os": os, "sys": sys}


def limpiar_magics(codigo):
    """Convierte/quita las líneas de IPython (%magic, !comando) para ejecutarlas con Python normal."""
    lineas_nuevas = []
    lista = codigo.split("\n")
    if len(lista) > 0 and lista[0].strip().startswith("%%"):
        if lista[0].strip().split()[0] in ("%%time", "%%timeit", "%%capture"):
            lista = lista[1:]
        else:
            return ""
    for linea in lista:
        s = linea.strip()
        sangria = linea[:len(linea) - len(linea.lstrip())]
        if s.startswith("!"):
            lineas_nuevas.append(sangria + "__shell__(" + repr(s[1:]) + ")")
        elif s.startswith("%cd "):
            lineas_nuevas.append(sangria + "os.chdir(" + repr(s[4:].strip()) + ")")
        elif s.startswith("%"):
            lineas_nuevas.append(sangria + "pass  # magic omitido: " + s)
        else:
            lineas_nuevas.append(linea)
    return "\n".join(lineas_nuevas)


def ejecutar_celda(codigo, nombre):
    tree = ast.parse(codigo, filename=nombre)
    ultima = None
    if len(tree.body) > 0 and isinstance(tree.body[-1], ast.Expr) and not codigo.rstrip().endswith(";"):
        ultima = tree.body.pop()                                      # como Jupyter: se muestra el valor de la última línea
    exec(compile(tree, nombre, "exec"), G)
    if ultima is not None:
        valor = eval(compile(ast.Expression(ultima.value), nombre, "eval"), G)
        datos = datos_de(valor)
        if datos is not None:
            salidas_celda.append({"output_type": "execute_result", "data": datos, "metadata": {},
                                  "execution_count": estado["cuenta"]})


def guardar(nb):
    tmp = ruta_salida + ".tmp"
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(nb, f, ensure_ascii=False, indent=1)
    os.replace(tmp, ruta_salida)                                      # escritura atómica


nb = json.load(open(ruta_nb, encoding="utf-8"))
for celda in nb["cells"]:
    if celda["cell_type"] == "code":
        celda["outputs"] = []
        celda["execution_count"] = None
guardar(nb)
n_codigo = sum(1 for c in nb["cells"] if c["cell_type"] == "code")
print(f"Inicio: {time.strftime('%Y-%m-%d %H:%M:%S')}")
print(f"Libreta : {ruta_nb} ({n_codigo} celdas de código)")
print(f"Salida  : {DIR_SALIDA}\n  libreta ejecutada -> {ruta_salida}\n  log               -> {ruta_log}")

errores = []
t_total = time.time()
for i, celda in enumerate(nb["cells"]):
    if celda["cell_type"] != "code":
        continue
    codigo = limpiar_magics("".join(celda["source"]))
    if codigo.strip() == "":
        continue
    estado["n"] = i
    estado["cuenta"] += 1
    salidas_celda.clear()
    print(f"\n{'=' * 20} CELDA {i} {'=' * 20}")
    sys.stdout, sys.stderr = Tee("stdout", STDOUT_REAL), Tee("stderr", STDERR_REAL)
    t0 = time.time()
    fallo = None
    try:
        ejecutar_celda(codigo, f"<celda {i}>")
    except BaseException as e:
        fallo = e
        traceback.print_exc()
        salidas_celda.append({"output_type": "error", "ename": type(e).__name__, "evalue": str(e),
                              "traceback": traceback.format_exception(type(e), e, e.__traceback__)})
    mostrar_figuras()                                                 # figuras creadas y no mostradas (como Jupyter inline)
    sys.stdout, sys.stderr = STDOUT_REAL, STDERR_REAL
    celda["outputs"] = [dict(s) for s in salidas_celda]
    celda["execution_count"] = estado["cuenta"]
    guardar(nb)                                                       # se guarda tras cada celda
    if fallo is None:
        print(f"[CELDA {i}] OK ({time.time() - t0:.1f} s)")
    else:
        print(f"[CELDA {i}] FALLÓ: {type(fallo).__name__}: {fallo}")
        errores.append(i)
        if isinstance(fallo, KeyboardInterrupt) or not seguir_tras_error:
            break

print(f"\nTerminado en {(time.time() - t_total) / 60:.1f} min · celdas con error: {errores if errores else 'ninguna'}")
print(f"Libreta ejecutada: {ruta_salida}")
print(f"Log              : {ruta_log}")
f_log.close()
sys.exit(1 if errores else 0)