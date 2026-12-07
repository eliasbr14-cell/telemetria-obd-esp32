"""Dashboard funcionando no Replit (ou em qualquer computador), sem ESP32 e sem broker MQTT.

Liga a ECU simulada ao leitor OBD-II no barramento CAN virtual e entrega cada mensagem
direto ao servidor (o mesmo de software/servidor.py: SQLite + API + dashboard), no lugar
do broker MQTT. Abra a página na porta 5000 (no Replit, ela aparece no Preview).

Uso:  python demo_dashboard.py                 (falha P0300 aos 25 s de cada ciclo de 60 s)
      python demo_dashboard.py --falha-em 10
"""
import argparse
import json
import os
import queue
import sys
import threading
import time

RAIZ = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(RAIZ, "software"))

import can  # noqa: E402

from ecu_simulada import ECUSimulada, ModeloVeiculo  # noqa: E402
from leitor_obd import LeitorOBD, executar_ciclos  # noqa: E402
from servidor import Armazenamento, criar_app  # noqa: E402


class BrokerInterno:
    """Faz o papel do broker MQTT: entrega a mensagem ao servidor como o on_message faria."""

    def __init__(self, armazenamento, assinantes):
        self.arm = armazenamento
        self.assinantes = assinantes

    def publish(self, topico, payload, qos=0):
        ts_rec = time.time()
        p = json.loads(payload)
        if topico.endswith("/dados"):
            p["latencia_ms"] = round(self.arm.inserir_leitura(p, ts_rec), 3)
            evento = "dados"
        else:
            self.arm.inserir_dtc(p, ts_rec)
            evento = "dtc"
            if p["dtcs"]:
                print(f"Falha detectada: {', '.join(p['dtcs'])}", flush=True)
        texto = json.dumps(p)
        for q in list(self.assinantes):
            try:
                q.put_nowait((evento, texto))
            except queue.Full:
                pass


def simular(broker, falha_em, atraso_ms):
    bus_ecu = can.Bus(interface="virtual", channel="obd", receive_own_messages=False)
    bus_leitor = can.Bus(interface="virtual", channel="obd", receive_own_messages=False)
    modelo = ModeloVeiculo(duracao_ciclo_s=60.0)
    ECUSimulada(bus_ecu, modelo, atraso_ms=atraso_ms).start()

    def ciclo_falha():
        # a cada ciclo de 60 s: falha acende em `falha_em` e é apagada no fim do ciclo,
        # para quem abrir o painel a qualquer momento ver a luz de injeção acender
        while True:
            time.sleep(falha_em)
            modelo.injetar_dtc("P0300")
            time.sleep(max(1.0, 60.0 - falha_em))
            modelo.apagar_dtcs()
            modelo.estado.nivel_combustivel = 62.0   # demo contínua: tanque não chega a zero

    threading.Thread(target=ciclo_falha, daemon=True).start()
    executar_ciclos(LeitorOBD(bus_leitor), broker, "telemetria/demo", duracao_s=24 * 3600)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--porta", type=int, default=int(os.environ.get("PORT", 5000)))
    ap.add_argument("--falha-em", type=float, default=25)
    ap.add_argument("--atraso-ecu-ms", type=float, default=10)
    a = ap.parse_args()

    arm = Armazenamento(":memory:")
    assinantes = []
    threading.Thread(target=simular, args=(BrokerInterno(arm, assinantes), a.falha_em, a.atraso_ecu_ms),
                     daemon=True).start()
    print(f"Simulação rodando; falha P0300 aos {a.falha_em:.0f} s de cada ciclo de 60 s.")
    print(f"Dashboard em http://localhost:{a.porta}", flush=True)
    criar_app(arm, assinantes).run(host="0.0.0.0", port=a.porta, threaded=True)


if __name__ == "__main__":
    main()
