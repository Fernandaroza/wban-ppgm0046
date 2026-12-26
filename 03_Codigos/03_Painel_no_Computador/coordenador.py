"""Coordenador (gateway) da WBAN no notebook: cliente GATT BLE com bleak.

Varre nos com nome "WBAN-*", conecta a todos (ate 3), habilita notificacoes,
envia o comando de inicio, decodifica as mensagens e grava um CSV por tipo de sinal.

Uso:  python coordenador.py --duracao 60 --pasta sessao_001
Requer: pip install bleak
"""
import argparse
import asyncio
import csv
import os
import time

from bleak import BleakClient, BleakScanner

import wban_packet as w

# UUIDs do servico (mesmos do firmware)
SERVICE_UUID = "5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10"
DATA_UUID = "5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10"      # notify: dados
CTRL_UUID = "5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10"      # write: 0x01 inicia, 0x00 para

CMD_STOP, CMD_START = b"\x00", b"\x01"


class Recorder:
    """Grava os CSVs e acumula estatisticas de perda."""

    def __init__(self, pasta):
        os.makedirs(pasta, exist_ok=True)
        self.files, self.writers = {}, {}
        self.loss, self.unwrap = w.LossCounter(), w.TimeUnwrapper()
        self.pasta = pasta
        self.t_ref = time.time()

    def _writer(self, sig_type):
        if sig_type not in self.writers:
            name = w.TYPE_NAMES[sig_type]
            f = open(os.path.join(self.pasta, name + ".csv"), "w", newline="")
            cols = {w.TYPE_PPG: ["red", "ir"],
                    w.TYPE_IMU: ["ax", "ay", "az", "gx", "gy", "gz"]}.get(sig_type, ["valor"])
            wr = csv.writer(f)
            wr.writerow(["t_no_s", "t_chegada_s", "node_id", "seq"] + cols)
            self.files[sig_type], self.writers[sig_type] = f, wr
        return self.writers[sig_type]

    def on_data(self, data: bytes):
        t_rx = time.time() - self.t_ref
        try:
            p = w.unpack_packet(bytes(data))
        except ValueError as e:
            print("pacote invalido:", e)
            return
        self.loss.update(p["node_id"], p["type"], p["seq"])
        t0 = self.unwrap.unwrap(p["node_id"], p["t0_us"]) / 1e6
        fs = w.FS_HZ[p["type"]]
        wr = self._writer(p["type"])
        for i, s in enumerate(p["samples"]):
            wr.writerow([f"{t0 + i / fs:.6f}", f"{t_rx:.6f}", p["node_id"], p["seq"], *s])
        self.files[p["type"]].flush()   # permite o grafico ao vivo ler o CSV

    def close(self):
        for f in self.files.values():
            f.close()


async def run_node(dev, rec: Recorder, duracao):
    async with BleakClient(dev) as client:
        print(f"{dev.name}: conectado, MTU={client.mtu_size}")
        await client.start_notify(DATA_UUID, lambda _h, d: rec.on_data(d))
        await client.write_gatt_char(CTRL_UUID, CMD_START, response=True)
        await asyncio.sleep(duracao)
        await client.write_gatt_char(CTRL_UUID, CMD_STOP, response=True)
        await client.stop_notify(DATA_UUID)


async def main(duracao, pasta, prefixo):
    print("varrendo (10 s)... deixe os nos ligados e o app nRF Connect FECHADO")
    found = await BleakScanner.discover(timeout=10.0, return_adv=True)
    nodes = []
    for addr, (d, adv) in found.items():
        nome = adv.local_name or d.name or ""
        uuids = [u.lower() for u in (adv.service_uuids or [])]
        if nome.startswith(prefixo) or SERVICE_UUID.lower() in uuids:
            nodes.append(d)
    print(f"{len(found)} dispositivos Bluetooth vistos; {len(nodes)} sao nos WBAN")
    if not nodes:
        for addr, (d, adv) in found.items():
            print("  visto:", adv.local_name or d.name or "(sem nome)", addr)
        print("nenhum no encontrado")
        return
    rec = Recorder(pasta)
    try:
        await asyncio.gather(*(run_node(d, rec, duracao) for d in nodes))
    finally:
        rec.close()
    for (node, t), lost in sorted(rec.loss.lost.items()):
        print(f"no {node} tipo {w.TYPE_NAMES[t]}: {lost} mensagens perdidas")
    for (node, t) in sorted(rec.loss.received):
        print(f"no {node} tipo {w.TYPE_NAMES[t]}: perda = {100 * rec.loss.loss_ratio(node, t):.2f} %")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--duracao", type=float, default=60.0, help="segundos")
    ap.add_argument("--pasta", default="sessao_001")
    ap.add_argument("--prefixo", default="WBAN-")
    a = ap.parse_args()
    asyncio.run(main(a.duracao, a.pasta, a.prefixo))
