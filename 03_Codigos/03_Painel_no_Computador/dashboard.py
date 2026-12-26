"""Dashboard WBAN ao vivo no navegador (PC e celular).

Uso:   py -3.12 dashboard.py                 (conecta nos nos e abre o painel)
       py -3.12 dashboard.py --simular       (dados falsos, para ver o painel sem os nos)
Abra no PC:      http://localhost:8000
Abra no celular: o endereco http://192.168.x.x:8000 que aparece no terminal
                 (celular e PC na mesma rede Wi-Fi; se a rede bloquear, use o
                 ponto de acesso do celular para conectar o PC).
Grava os mesmos CSVs do coordenador.py na pasta --pasta.
Nao precisa instalar nada alem do bleak (so biblioteca padrao do Python).
"""
import argparse
import asyncio
import json
import math
import os
import random
import socket
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import wban_packet as w
from coordenador import Recorder, SERVICE_UUID, CTRL_UUID, DATA_UUID, CMD_START, CMD_STOP

CAP = 30000   # amostras guardadas por sinal na memoria


class Live:
    def __init__(self):
        self.borg = []              # registros da escala de Borg: {"t","v","e"}
        self.lock = threading.Lock()
        self.s = {}                 # nome -> {"base": int, "t": [], "v": []}
        self.status = {"nos": {}, "inicio": time.time()}

    def push(self, name, t, v):
        with self.lock:
            d = self.s.setdefault(name, {"base": 0, "t": [], "v": []})
            d["t"].append(round(t, 4))
            d["v"].append(v)
            if len(d["t"]) > CAP:
                cut = CAP // 3
                del d["t"][:cut], d["v"][:cut]
                d["base"] += cut

    def now(self):
        """tempo da amostra mais recente (mesma base de tempo dos graficos)"""
        with self.lock:
            return max((d["t"][-1] for d in self.s.values() if d["t"]), default=0.0)

    def get(self, since):
        out = {}
        with self.lock:
            for name, d in self.s.items():
                i = since.get(name, 0)
                start = max(0, i - d["base"])
                if i < d["base"]:
                    start = 0
                out[name] = {"i": d["base"] + len(d["t"]), "t": d["t"][start:], "v": d["v"][start:]}
        return out


LIVE = Live()
REC = None
from analise import Analisador
ANALISE = Analisador(LIVE)


def loop_analise():
    while True:
        try:
            ANALISE.update()
        except Exception as e:
            print('analise:', e)
        time.sleep(0.5)


class LiveRecorder(Recorder):
    def __init__(self, pasta):
        super().__init__(pasta)
        self.off = {}

    def on_data(self, data):
        t_rx = time.time() - self.t_ref
        try:
            p = w.unpack_packet(bytes(data))
        except ValueError:
            return
        self.loss.update(p["node_id"], p["type"], p["seq"])
        t0 = self.unwrap.unwrap(p["node_id"], p["t0_us"]) / 1e6
        self.off.setdefault(p["node_id"], t0 - t_rx)   # alinha o relogio do no ao do PC
        fs = w.FS_HZ[p["type"]]
        name = w.TYPE_NAMES[p["type"]]
        wr = self._writer(p["type"])
        for i, s in enumerate(p["samples"]):
            ti = t0 + i / fs
            wr.writerow([f"{ti:.6f}", f"{t_rx:.6f}", p["node_id"], p["seq"], *s])
            LIVE.push(f"{name}{p['node_id']}", ti - self.off[p["node_id"]], list(s))
        self.files[p["type"]].flush()


PASTA = "sessao_dash"


def registrar_borg(valor, escala):
    reg = {"t": round(LIVE.now(), 2), "v": valor, "e": escala}
    LIVE.borg.append(reg)
    os.makedirs(PASTA, exist_ok=True)
    novo = not os.path.exists(os.path.join(PASTA, "borg.csv"))
    with open(os.path.join(PASTA, "borg.csv"), "a", encoding="utf-8") as f:
        if novo:
            f.write("t_s,hora_unix,escala,valor\n")
        f.write(f"{reg['t']},{time.time():.2f},{escala},{valor}\n")


def estado():
    st = {"borg": LIVE.borg[-60:], "uptime": round(time.time() - LIVE.status["inicio"], 1), "nos": LIVE.status["nos"], "perda": {}}
    if REC is not None:
        for (n, t) in REC.loss.received:
            st["perda"][f"no{n}-{w.TYPE_NAMES[t]}"] = round(100 * REC.loss.loss_ratio(n, t), 2)
    return st


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/borg":
            q = parse_qs(u.query)
            try:
                registrar_borg(float(q["v"][0]), q.get("e", ["cr10"])[0])
            except (KeyError, ValueError):
                pass
            body, ctype = b"ok", "text/plain"
        elif u.path == "/cal":
            ANALISE.calibrar(parse_qs(u.query).get("modo", ["repouso"])[0])
            body, ctype = b"ok", "text/plain"
        elif u.path == "/api":
            q = {k: int(v[0]) for k, v in parse_qs(u.query).items() if v[0].lstrip("-").isdigit()}
            st = estado(); st["analise"] = ANALISE.resumo()
            body = json.dumps({"status": st, "streams": LIVE.get(q)}).encode()
            ctype = "application/json"
        else:
            body = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html"), "rb").read()
            ctype = "text/html; charset=utf-8"
        self.send_response(200)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def servidor(porta):
    srv = None
    for p in [porta, 8765, 8080, 5000, 8888, 9000, 8123]:
        try:
            srv = ThreadingHTTPServer(("0.0.0.0", p), H)
            porta = p
            break
        except OSError:
            print(f"porta {p} bloqueada ou em uso, tentando outra...")
    if srv is None:
        raise SystemExit("nenhuma porta disponivel; tente --porta 9123")
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80)); ip = s.getsockname()[0]; s.close()
    except OSError:
        ip = "IP-do-PC"
    servidor.porta = porta
    print(f"\nPainel no PC:      http://localhost:{porta}")
    print(f"Painel no celular: http://{ip}:{porta}   (mesma rede Wi-Fi)\n")


def simular(rapido=0.0):
    """Dois nos falsos: braco (sEMG com fadiga + IMU) e pulso (PPG ~75 bpm + IMU)."""
    LIVE.status["nos"] = {"WBAN-N2": "simulado", "WBAN-N1": "simulado"}
    t, k = 0.0, 0
    while True:
        for _ in range(2):                       # 200 Hz sEMG
            ciclo = t % 6.0
            amp = 0.85 - 0.30 * min(1.0, t / 120.0)          # forca de pico cai com o tempo
            on = 0.0 < ciclo < 3.0
            forma = math.sin(math.pi * ciclo / 3.0) ** 0.5 if on else 0.0
            v = int(130 + 1900 * amp * forma + random.randint(-25, 25))
            LIVE.push("semg2", t, [v]); t += 0.005; k += 1
            if k % 2 == 0:                       # 100 Hz IMU e PPG
                f = min(1.0, t / 120.0)
                tr = (4 + 14 * f) * forma * random.uniform(-1, 1)
                LIVE.push("imu2", t, [int(8192 * 0.2 * forma), 40, 8192, int(65 * (10 * forma + tr)), int(65 * tr / 2), 30])
                ph = 2 * math.pi * 1.25 * t
                LIVE.push("ppg1", t, [int(50000 + 300 * math.sin(ph) + random.randint(-20, 20)),
                                      int(60000 + 600 * math.sin(ph) + random.randint(-30, 30))])
                LIVE.push("imu1", t, [10, 20, 8100, int(65 * random.uniform(-3, 3)), 0, 0])
        if not rapido:
            time.sleep(0.01)
        elif t > rapido:
            return


async def run_node(dev, rec, duracao):
    from bleak import BleakClient
    async with BleakClient(dev) as client:
        nome = dev.name or dev.address
        print(f"{nome}: conectado, MTU={client.mtu_size}")
        LIVE.status["nos"][nome] = "conectado"
        await client.start_notify(DATA_UUID, lambda _h, d: rec.on_data(d))
        await client.write_gatt_char(CTRL_UUID, CMD_START, response=True)
        await asyncio.sleep(duracao)
        await client.write_gatt_char(CTRL_UUID, CMD_STOP, response=True)
        LIVE.status["nos"][nome] = "parado"


async def main(a):
    global REC
    from bleak import BleakScanner
    nodes = {}
    for tentativa in range(1, a.tentativas + 1):
        print(f"varrendo (10 s), tentativa {tentativa}/{a.tentativas}... deixe os nos ligados e o app nRF Connect FECHADO")
        found = await BleakScanner.discover(timeout=10.0, return_adv=True)
        for addr, (d, adv) in found.items():
            nome = adv.local_name or d.name or ""
            if nome.startswith(a.prefixo) or SERVICE_UUID.lower() in [u.lower() for u in (adv.service_uuids or [])]:
                nodes[addr] = (d, nome)
        print(f"{len(found)} dispositivos vistos; nos WBAN achados: {sorted(n for _, n in nodes.values()) or 'nenhum'}")
        if len(nodes) >= a.nos:
            break
    if len(nodes) < a.nos:
        print(f"ATENCAO: esperava {a.nos} nos e achei {len(nodes)}. Siga sem o que falta; veja a dica de "
              "'no 1 nao aparece' (LED da placa, Monitor Serial, nRF Connect no celular).")
    nodes = [d for d, _ in nodes.values()]
    if not nodes:
        print("nenhum no encontrado - rode de novo")
        return
    REC = LiveRecorder(a.pasta)
    try:
        await asyncio.gather(*(run_node(d, REC, a.duracao) for d in nodes))
    finally:
        REC.close()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--duracao", type=float, default=600.0, help="segundos (Ctrl+C encerra antes)")
    ap.add_argument("--pasta", default="sessao_dash")
    ap.add_argument("--porta", type=int, default=8000)
    ap.add_argument("--prefixo", default="WBAN-")
    ap.add_argument("--simular", action="store_true")
    ap.add_argument("--nos", type=int, default=2, help="quantos nos esperar (default 2)")
    ap.add_argument("--tentativas", type=int, default=3, help="varreduras de 10 s ate achar todos")
    a = ap.parse_args()
    html = os.path.join(os.path.dirname(os.path.abspath(__file__)), "dashboard.html")
    if "analise(" not in open(html, encoding="utf-8").read():
        raise SystemExit("dashboard.html esta DESATUALIZADO: substitua pelo arquivo novo na mesma pasta do dashboard.py")
    PASTA = a.pasta
    servidor(a.porta)
    webbrowser.open(f"http://localhost:{servidor.porta}")
    threading.Thread(target=loop_analise, daemon=True).start()
    if a.simular:
        simular()
    else:
        try:
            asyncio.run(main(a))
        except KeyboardInterrupt:
            pass
