"""Demonstração para o Replit (ou qualquer computador), sem ESP32 e sem broker MQTT.

1. Compila e roda o teste do núcleo do firmware (firmware/obd.h) com g++, se houver.
2. Liga a ECU simulada e o leitor OBD-II num barramento CAN virtual (python-can),
   mostra os 10 parâmetros sendo lidos em tempo real e injeta a falha P0300.

Uso:  python demo_replit.py            (32 s, falha aos 12 s)
      python demo_replit.py --duracao 60 --falha-em 20
"""
import argparse
import os
import shutil
import subprocess
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(RAIZ, "software"))

import can  # noqa: E402

from ecu_simulada import ECUSimulada, ModeloVeiculo  # noqa: E402
from leitor_obd import LeitorOBD, executar_ciclos  # noqa: E402
from obd_pids import PIDS, PIDS_MONITORADOS  # noqa: E402

DESCRICAO_DTC = {"P0300": "falha de ignição aleatória/múltipla detectada"}


def titulo(texto):
    print("\n" + "=" * 72 + f"\n  {texto}\n" + "=" * 72, flush=True)


def teste_firmware():
    titulo("1) Teste do núcleo do firmware (obd.h) no computador")
    if shutil.which("g++") is None:
        print("g++ não encontrado; pulando esta etapa.")
        return
    exe = os.path.join(RAIZ, "teste_obd")
    cmd = ["g++", "-std=c++17", "-I", os.path.join(RAIZ, "firmware", "telemetria_esp32"),
           os.path.join(RAIZ, "firmware", "teste_host", "teste_obd.cpp"), "-o", exe]
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0:
        print("Falha na compilação:\n" + r.stderr)
        return
    print(subprocess.run([exe], capture_output=True, text=True).stdout.strip())


class SaidaConsole:
    """Faz o papel do cliente MQTT: em vez de publicar no broker, mostra na tela."""

    def __init__(self, t0):
        self.t0 = t0
        self.ultima = 0.0
        self.dtcs_vistos = set()

    def publish(self, topico, payload, qos=0):
        import json
        p = json.loads(payload)
        t = time.perf_counter() - self.t0
        if topico.endswith("/dados"):
            if t - self.ultima < 0.5:          # mostra 2 linhas por segundo
                return
            self.ultima = t
            d = p["dados"]
            print(f"{t:5.1f} s | #{p['seq']:4d} | {d['rpm']:6.0f} rpm | {d['velocidade']:5.1f} km/h | "
                  f"{d['temp_arrefecimento']:5.1f} °C | coletor {d['map']:5.1f} kPa | "
                  f"carga {d['carga_motor']:5.1f} % | {d['tensao_modulo']:5.2f} V | "
                  f"ciclo {p['ciclo_ms']:5.1f} ms", flush=True)
        else:
            for c in p["dtcs"]:
                if c not in self.dtcs_vistos:
                    self.dtcs_vistos.add(c)
                    print(f"\n>>> {t:5.1f} s | FALHA DETECTADA (Modo 03): {c} – "
                          f"{DESCRICAO_DTC.get(c, 'código de falha')} | luz de injeção ACESA\n", flush=True)


def simulacao(duracao, falha_em, atraso_ms):
    titulo("2) ECU simulada + leitor OBD-II no barramento CAN virtual (ISO 15765-4)")
    print(f"Lendo {len(PIDS_MONITORADOS)} parâmetros do motor (Modo 01) e os códigos de falha (Modo 03).")
    print(f"Tempo de resposta da ECU: {atraso_ms:.0f} ms | falha P0300 injetada aos {falha_em:.0f} s\n")

    bus_ecu = can.Bus(interface="virtual", channel="obd", receive_own_messages=False)
    bus_leitor = can.Bus(interface="virtual", channel="obd", receive_own_messages=False)
    modelo = ModeloVeiculo(duracao_ciclo_s=30.0)   # ciclo de condução acelerado para a demo
    ecu = ECUSimulada(bus_ecu, modelo, atraso_ms=atraso_ms)
    ecu.start()
    threading.Timer(falha_em, modelo.injetar_dtc, args=["P0300"]).start()

    saida = SaidaConsole(time.perf_counter())
    leitor = LeitorOBD(bus_leitor)
    try:
        ciclos = executar_ciclos(leitor, saida, "telemetria/demo", duracao)
        print(f"\nFim: {ciclos} ciclos completos dos 10 parâmetros em {duracao:.0f} s "
              f"({ciclos / duracao:.1f} atualizações por segundo).")
    except KeyboardInterrupt:
        pass
    finally:
        ecu.parar()
        bus_ecu.shutdown()
        bus_leitor.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--duracao", type=float, default=32)
    ap.add_argument("--falha-em", type=float, default=12)
    ap.add_argument("--atraso-ecu-ms", type=float, default=10)
    ap.add_argument("--sem-teste", action="store_true", help="pula o teste em C++")
    a = ap.parse_args()
    print("Telemetria OBD-II com ESP32, CAN e MQTT — demonstração")
    print("github.com/eliasbr14-cell/telemetria-obd-esp32")
    if not a.sem_teste:
        teste_firmware()
    simulacao(a.duracao, a.falha_em, a.atraso_ecu_ms)


if __name__ == "__main__":
    main()
