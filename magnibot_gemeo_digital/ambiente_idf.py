"""Localização e ativação do ESP-IDF sem modificar o terminal chamador."""
import json
import os
from pathlib import Path
import subprocess
import sys


def ambiente_idf(ativacao=None):
    if ativacao:
        script = Path(ativacao).expanduser()
    elif os.environ.get("IDF_PATH"):
        script = Path(os.environ["IDF_PATH"]) / "export.sh"
    else:
        raiz = Path(os.environ.get("IDF_TOOLS_PATH", Path.home() / ".espressif"))
        candidatos = sorted((raiz / "tools").glob("activate_idf_*.sh"))
        if len(candidatos) != 1:
            raise RuntimeError("Informe --idf-activate /caminho/activate_idf.sh (instalação ausente ou ambígua).")
        script = candidatos[0]
    if not script.is_file():
        raise RuntimeError(f"Ativação ESP-IDF não encontrada: {script}")
    resultado = subprocess.run(
        ["bash", "-c", 'magnibot_python="$2"; source "$1" >&2; "$magnibot_python" -c \'import json,os; print(json.dumps(dict(os.environ)))\'',
         "bash", str(script.resolve()), sys.executable],
        check=True, stdout=subprocess.PIPE, text=True,
    )
    env = json.loads(resultado.stdout)
    for chave in ("IDF_PATH", "IDF_PYTHON_ENV_PATH"):
        if not env.get(chave):
            raise RuntimeError(f"Ativação incompleta: {chave} ausente")
    return env


def compilar_e_gravar(firmware, porta=None, ativacao=None):
    env = ambiente_idf(ativacao)
    subprocess.run(["bash", str(firmware / "tools/build.sh")], env=env, check=True)
    if porta:
        python = Path(env["IDF_PYTHON_ENV_PATH"]) / "bin/python"
        subprocess.run([str(python), str(Path(env["IDF_PATH"]) / "tools/idf.py"),
                        "-B", "build/bench", "-p", porta, "-b", "115200", "flash"],
                       cwd=firmware, env=env, check=True)
