"""Testes simples. Rode com:  python test_gemeo.py   (se não imprimir erro, está tudo certo)."""
import math

import numpy as np

from braco import calcular_quadros, ALTURA_BASE, COMPR_ANTEBRACO, COMPR_BRACO, COMPR_PUNHO, POSE_NEUTRA, calcular_pose
from leitor import LeitorSerial, base_sem_calibracao, extrair_angulos, interpretar_linha, telemetria_em
from calibracao import POSE_IDLE_SERVO, POSE_NEUTRA_SERVO, modelo_para_servo, servo_para_modelo

# Linha real de telemetria do firmware (formato de app_main.c).
LINHA_REAL = (
    '{"type":"telemetry","version":1,"uptime_ms":1500,"state":"IDLE","state_code":0,'
    '"mode":"bench","motion_enabled":false,"estop_configured":true,'
    '"angles_deg":{"ombro":145.0,"cotovelo":55.0,"punho_rot":63.0,"punho_flex":81.0,"garra":45.0},'
    '"base_drive_ms":0,"distance_mm":null,"current_ma":null,"gripper_percent":null,'
    '"execution":{"backend":"disabled","axes_configured":0,"phase":"idle","fault":"none"},'
    '"bench_servo":{"enabled":true,"channels":5},"stack_min_free_bytes":2048}'
)
# Firmware antigo, ou servos de bancada desligados: sem ângulos.
LINHA_SEM_ANGULOS = '{"type":"telemetry","version":1,"state":"IDLE","state_code":0,"angles_deg":null}'


def test_interpretar_linha():
    tel = interpretar_linha(LINHA_REAL)
    assert tel is not None and tel["state"] == "IDLE"
    assert interpretar_linha("I (320) cpu_start: Starting scheduler") is None   # log comum
    assert interpretar_linha('{"type":"response","version":1}') is None         # não é telemetria
    assert interpretar_linha('{"type":"telemetry","version":2}') is None        # versão errada
    assert interpretar_linha('{"type":"telemetry","vers') is None               # linha cortada


def test_extrair_angulos():
    tel = interpretar_linha(LINHA_REAL)
    assert tel is not None
    assert extrair_angulos(tel) == POSE_IDLE_SERVO                              # base sem calibração fica em 0
    assert not base_sem_calibracao(tel)
    sem_angulos = interpretar_linha(LINHA_SEM_ANGULOS)
    assert sem_angulos is not None and extrair_angulos(sem_angulos) is None
    assert extrair_angulos({"angles_deg": [1, 2, 3, 4, 5, 6]}) == [1, 2, 3, 4, 5, 6]
    nomes = dict(base=1, ombro=2, cotovelo=3, punho_rot=4, punho_flex=5, garra=6)
    assert extrair_angulos({"angles_deg": nomes}) == [1, 2, 3, 4, 5, 6]
    assert extrair_angulos({"angles_deg": [1, None, 3, 4, 5, 6]}) is None
    assert extrair_angulos({"angles_deg": {"ombro": None, "garra": True}}) is None
    parcial = extrair_angulos({"angles_deg": {"ombro": 100.0, "garra": None}})  # servo ainda não ligado
    assert parcial is not None
    assert parcial[1] == 100 and parcial[5] == POSE_NEUTRA_SERVO[5]


def test_calibracao():
    assert np.allclose(servo_para_modelo(POSE_NEUTRA_SERVO), POSE_NEUTRA)
    for ang in ([0, 90, 90, 90, 90, 90], [60, 55, 125, 90, 105, 150], [-45, 120, 70, 40, 130, 20]):
        assert np.allclose(servo_para_modelo(modelo_para_servo(ang)), ang)
    um_grau = servo_para_modelo([0, POSE_NEUTRA_SERVO[1] + 1] + POSE_NEUTRA_SERVO[2:])
    assert abs(um_grau[1] - 89) < 1e-9                                         # 1 grau do servo = 1 grau no modelo


class PortaFalsa:
    """Imita a porta serial entregando os bytes em pedaços, como acontece de verdade."""
    def __init__(self, pedacos):
        self.pedacos = list(pedacos)
        self.in_waiting = 0
        self.enviados = []

    def write(self, quadro):
        self.enviados.append(quadro)
        return len(quadro)

    def read(self, _n):
        if not self.pedacos:
            return b""
        dado = self.pedacos.pop(0)
        return dado

    def close(self):
        pass


def test_leitor_serial_com_linha_partida():
    bytes_total = ("boot...\n" + LINHA_REAL + "\n" + LINHA_REAL + "\n").encode()
    meio = len(bytes_total) // 2
    porta = PortaFalsa([bytes_total[:meio], bytes_total[meio:]])
    leitor = LeitorSerial(porta)
    achadas = leitor.ler() + leitor.ler()
    assert len(achadas) == 2     # as duas linhas, mesmo com a primeira cortada no meio


def test_pose_neutra_fica_em_pe():
    corpo = calcular_pose(POSE_NEUTRA)["corpo"]
    assert abs(corpo[-1][0]) < 1e-9 and abs(corpo[-1][1]) < 1e-9               # sem sair do eixo
    assert abs(corpo[-1][2] - (ALTURA_BASE + COMPR_BRACO + COMPR_ANTEBRACO + COMPR_PUNHO)) < 1e-9


def test_base_gira_o_braco():
    pose = [90.0, 180.0, 90.0, 90.0, 90.0, 90.0]   # ombro deitado para a frente (180°), base em 90°
    ponta = calcular_pose(pose)["corpo"][2]         # cotovelo
    assert abs(ponta[0]) < 1e-6 and abs(ponta[1] - COMPR_BRACO) < 1e-6   # foi para o eixo y


def test_garra_abre_e_fecha():
    aberta = calcular_pose([0, 90, 90, 90, 90, 180])["dedos"]
    fechada = calcular_pose([0, 90, 90, 90, 90, 0])["dedos"]
    dist = lambda d: math.dist(d[0][0], d[1][0])
    assert dist(aberta) > dist(fechada) and dist(fechada) < 1e-9


def test_simulador():
    for t in range(0, 40):
        tel = telemetria_em(t)
        angulos = extrair_angulos(tel)
        assert tel["type"] == "telemetry" and angulos is not None and len(angulos) == 6
    iniciais = extrair_angulos(telemetria_em(0))
    assert iniciais is not None
    assert np.allclose(servo_para_modelo(iniciais), POSE_NEUTRA, atol=0.1)  # 1 casa decimal


def test_quadros_batem_com_os_palitos():
    """O modelo 3D e os palitos usam a mesma geometria: as articulações têm de coincidir."""
    for ang in ([0, 90, 90, 90, 90, 90], [60, 55, 125, 90, 105, 150], [-45, 120, 70, 40, 130, 20]):
        corpo = calcular_pose(ang)["corpo"]
        quadros = calcular_quadros(ang)
        assert np.allclose(quadros["braco"][1], corpo[1])        # ombro
        assert np.allclose(quadros["antebraco"][1], corpo[2])    # cotovelo
        assert np.allclose(quadros["punho"][1], corpo[3])        # punho


def test_modelo_3d():
    from modelo import ModeloBraco
    polis, cores = ModeloBraco().poligonos([60, 55, 125, 90, 105, 150])
    assert len(polis) == len(cores) > 100
    assert all(np.isfinite(p).all() for p in polis)


def test_comandos():
    from comandos import interpretar
    assert interpretar("garra 150") == [{"tipo": "mover", "indice": 5, "nome": "garra", "graus": 150.0}]
    assert interpretar("  GARRA   12,5 ")[0]["graus"] == 12.5                  # maiúsculas, espaços e vírgula
    assert interpretar("punho rot 45")[0]["nome"] == "punho_rot"               # nome com espaço
    assert interpretar("rotação 45")[0]["nome"] == "punho_rot"                 # apelido com acento
    assert interpretar("base -30")[0]["graus"] == -30                          # a base aceita negativo
    assert [a["tipo"] for a in interpretar("neutro; idle; auto; ajuda")] == ["neutro", "idle", "auto", "ajuda"]
    assert [a["nome"] for a in interpretar("base 10; ombro 100")] == ["base", "ombro"]
    for ruim in ("garra", "banana 10", "garra abc", "garra 181", "ombro -5", ""):
        assert interpretar(ruim)[0]["tipo"] in ("erro", "vazio"), ruim


def test_executar_no_gemeo():
    import matplotlib
    matplotlib.use("Agg")
    from gemeo import Gemeo
    from leitor import Simulador
    g = Gemeo(Simulador())
    g.executar("garra 150")
    assert g.manual and g.angulos_alvo[5] == 150
    g.receber()                                    # dados do simulador não podem sobrescrever o manual
    assert g.angulos_alvo[5] == 150
    g.executar("idle")
    assert g.angulos_alvo == POSE_IDLE_SERVO
    g.executar("auto")
    assert not g.manual


def test_botoes_com_resposta_serial():
    from matplotlib.backend_bases import MouseButton, MouseEvent
    from matplotlib import pyplot as plt
    from gemeo import Gemeo

    porta = PortaFalsa([])
    g = Gemeo(LeitorSerial(porta))
    try:
        retorno = g.txt_controle
        assert retorno is not None
        canvas = g.fig.canvas
        for comando in ("start", "estop"):
            x, y = g.botoes[comando].ax.transAxes.transform((0.5, 0.5))
            for evento in ("button_press_event", "button_release_event"):
                canvas.callbacks.process(evento, MouseEvent(evento, canvas, x, y, button=MouseButton.LEFT))
        assert porta.enviados == [b"\nMB1 1 start\n", b"MB1 2 estop\n"]

        porta.pedacos.append(
            b'{"type":"response","version":1,"id":2,"ok":true,"code":"ok"}\n'
            b'{"type":"response","version":1,"id":1,"ok":false,"code":"motion_blocked"}\n'
            b'{"type":"telemetry","version":1,"state_code":4,"search_status":"no_object"}\n'
        )
        g.quadro(0)
        assert "Start: recusado (motion_blocked)" in retorno.get_text()
        assert "Emergência: aceito pelo ESP32" in retorno.get_text()
        assert g.txt_estado.get_text() == "ERRO"
        assert "no_object" in g.txt_aviso.get_text()

        g.enviar_controle("start")
        g.pendentes["start"] = (3, 0)
        g.quadro(1)
        assert "Start: sem confirmação do ESP32" in retorno.get_text()
    finally:
        plt.close(g.fig)


def test_reset_e_indicador():
    import time
    import matplotlib.pyplot as plt
    from gemeo import Gemeo
    from leitor import Simulador
    fonte = Simulador()
    g = Gemeo(fonte)
    try:
        g.uptime_ms = 5000
        g.manual = True
        g.pendentes["start"] = (123, 999999999)
        tel = {"uptime_ms": 100, "state_code": 0, "distance_mm": 100,
               "angles_deg": [0, 145, 55, 63, 81, 45]}
        fonte.ler = lambda: [tel]
        g.receber()
        assert not g.manual and not g.pendentes
        assert g.angulos_desenho == tel["angles_deg"]
        g.desenhar()
        assert "OBJETO NO ALCANCE" in g.txt_objeto.get_text()
        assert "100 mm" in g.txt_objeto.get_text()
        assert "SEM ALVO CONFIRMADO" in g.txt_alvo.get_text()
        tel.update(target_valid=True, target_distance_mm=120, state_code=2)
        g.desenhar()
        assert "ALVO LOCALIZADO" in g.txt_alvo.get_text()
        assert "Pronto para DESLOCAMENTO" in g.txt_alvo.get_text()
        assert "120 mm" in g.txt_alvo.get_text()
        tel["target_valid"] = False
        g.desenhar()
        assert "SEM ALVO CONFIRMADO" in g.txt_alvo.get_text()
        g.ultima_msg = time.monotonic() - 3
        g.desenhar()
        assert "SEM LEITURA" in g.txt_objeto.get_text()
        assert "ALVO SEM ATUALIZAÇÃO" in g.txt_alvo.get_text()
    finally:
        plt.close(g.fig)


def test_base_estimativa_limitada():
    from calibracao import base_em_graus
    assert base_em_graus(0) == 0
    assert base_em_graus(1000) == 45
    assert base_em_graus(-750) == -45
    assert base_em_graus(2000) == 45
    assert base_em_graus(-2000) == -45


def test_registro_serial():
    import io
    import json
    registro = io.StringIO()
    porta = PortaFalsa([(LINHA_REAL + "\n").encode()])
    leitor = LeitorSerial(porta, registro=registro)
    assert len(leitor.ler()) == 1
    linha = json.loads(registro.getvalue())
    assert linha["serial_line"] == LINHA_REAL
    assert linha["host_time"] > 0
    assert not porta.enviados


if __name__ == "__main__":
    for nome, funcao in list(globals().items()):
        if nome.startswith("test_"):
            funcao()
            print("ok ", nome)
