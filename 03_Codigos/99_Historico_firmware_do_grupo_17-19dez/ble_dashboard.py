"""Live BLE monitor for the WBAN-N1 (pulse) and WBAN-N2 (arm) ESP32 nodes."""

from __future__ import annotations

import asyncio
import csv
import math
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from statistics import mean
from typing import Callable

import pandas as pd
import streamlit as st
from bleak import BleakClient, BleakScanner

SERVICE_UUID = "5f2a0001-8c3e-4b1a-9d27-3c1e5a7b9f10"
DATA_UUID = "5f2a0002-8c3e-4b1a-9d27-3c1e5a7b9f10"
CONTROL_UUID = "5f2a0003-8c3e-4b1a-9d27-3c1e5a7b9f10"
NODE_NAMES = {1: "WBAN-N1 · Pulso", 2: "WBAN-N2 · Braço"}
DEFAULT_NODE_ADDRESSES = {1: "1BFEDA98-9D8F-1962-0631-DC1928189AA3"}
TYPE_NAMES = {0: "PPG", 1: "IMU", 2: "EMG", 3: "ECG", 4: "METRICS"}
SAMPLE_PERIOD_US = {0: 10_000, 1: 10_000, 2: 5_000, 3: 4_000, 4: 0}
# Keep only one PPG diagnostic window in RAM.  Every sample is persisted to CSV.
MAX_SAMPLES = 800
CAPTURE_FILE = Path(__file__).with_name("wban_capture.csv")
CSV_COLUMNS = [
    "received_at", "node_id", "stream", "type", "sequence", "sample_index",
    "timestamp_us", "red", "infrared", "ax", "ay", "az", "gx", "gy", "gz",
    "emg", "ecg", "lead_off", "heart_rate_bpm", "spo2_pct", "contact", "motion", "valid_hr", "valid_spo2", "ir_dc", "perfusion_index",
]


@dataclass
class NodeState:
    address: str = ""
    status: str = "desconectado"
    packets: int = 0
    dropped: int = 0
    last_seq: dict[int, int] = field(default_factory=dict)
    error: str = ""


def decode_packet(
    data: bytearray, ppg_byte_order: str = "little", ppg_period_us: int = 10_000
) -> list[dict]:
    """Decode the common 9-byte WBAN header and its packed sensor payload."""
    if len(data) < 9:
        raise ValueError(f"pacote curto: {len(data)} bytes")
    node_id, packet_type, sequence, t0_us, count = struct.unpack_from("<BBHIB", data)
    sample_bytes = {0: 6, 1: 12, 2: 2, 3: 2, 4: 11}.get(packet_type)
    if sample_bytes is None:
        raise ValueError(f"tipo de pacote desconhecido: {packet_type}")
    expected = 9 + count * sample_bytes
    if len(data) != expected:
        raise ValueError(f"tamanho inválido: {len(data)} bytes; esperado {expected}")

    rows = []
    for index in range(count):
        offset = 9 + index * sample_bytes
        base = {
            "received_at": time.time(), "node_id": node_id,
            "stream": TYPE_NAMES[packet_type], "type": packet_type,
            "sequence": sequence, "sample_index": index,
            "timestamp_us": (
                t0_us + index * (ppg_period_us if packet_type == 0 else SAMPLE_PERIOD_US[packet_type])
            ) & 0xFFFFFFFF,
        }
        if packet_type == 0:
            if ppg_byte_order == "little":
                red = data[offset] | (data[offset + 1] << 8) | (data[offset + 2] << 16)
                infrared = data[offset + 3] | (data[offset + 4] << 8) | (data[offset + 5] << 16)
            else:
                red = (data[offset] << 16) | (data[offset + 1] << 8) | data[offset + 2]
                infrared = (data[offset + 3] << 16) | (data[offset + 4] << 8) | data[offset + 5]
            base.update(red=red & 0x3FFFF, infrared=infrared & 0x3FFFF)
        elif packet_type == 1:
            base.update(zip(("ax", "ay", "az", "gx", "gy", "gz"), struct.unpack_from("<6h", data, offset)))
        elif packet_type == 2:
            base["emg"] = struct.unpack_from("<H", data, offset)[0]
        elif packet_type == 3:
            value = struct.unpack_from("<H", data, offset)[0]
            base.update(ecg=value & 0x0FFF, lead_off=bool(value & 0x8000))
        else:
            bpm_x10, spo2_x10, flags, ir_dc, pi_x100 = struct.unpack_from("<HHBIH", data, offset)
            base.update(heart_rate_bpm=bpm_x10 / 10.0, spo2_pct=spo2_x10 / 10.0,
                        contact=bool(flags & 0x01), motion=bool(flags & 0x02),
                        valid_hr=bool(flags & 0x04), valid_spo2=bool(flags & 0x08),
                        ir_dc=ir_dc, perfusion_index=pi_x100 / 100.0)
        rows.append(base)
    return rows


class BleMonitor:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._states = {
            node: NodeState(address=DEFAULT_NODE_ADDRESSES.get(node, ""))
            for node in NODE_NAMES
        }
        self._samples: deque[dict] = deque(maxlen=MAX_SAMPLES)
        self._capture_path = CAPTURE_FILE
        self._capture_file = None
        self._capture_writer = None
        self._capture_rows = 0
        self._discovered: list[dict[str, str]] = []
        self._clients: dict[int, BleakClient] = {}
        self._seen_packets: set[tuple[int, int, int, int]] = set()
        self._packet_history: deque[tuple[int, int, int, int]] = deque(maxlen=2048)
        self._metrics: dict[int, dict] = {}
        self._ppg_byte_order = {1: "little"}
        self._ppg_period_us = {1: 10_000}
        self._intentional_disconnects: set[int] = set()
        self._loop = asyncio.new_event_loop()
        self._thread = threading.Thread(target=self._loop.run_forever, daemon=True)
        self._thread.start()
        self._reset_capture()

    def _reset_capture(self) -> None:
        if self._capture_file:
            self._capture_file.close()
        self._capture_file = self._capture_path.open("w", newline="", encoding="utf-8")
        self._capture_writer = csv.DictWriter(self._capture_file, fieldnames=CSV_COLUMNS)
        self._capture_writer.writeheader()
        self._capture_file.flush()
        self._capture_rows = 0

    def _submit(self, coroutine):
        return asyncio.run_coroutine_threadsafe(coroutine, self._loop)

    def scan(self) -> None:
        # Set this before scheduling so Streamlit's next refresh keeps polling.
        with self._lock:
            for state in self._states.values():
                state.status = "procurando"
                state.error = ""
        self._submit(self._scan())

    async def _scan(self) -> None:
        try:
            devices = await BleakScanner.discover(timeout=5.0, return_adv=True)
            found = {}
            discovered = []
            for address, (device, advertisement) in devices.items():
                name = advertisement.local_name or device.name or ""
                service_uuids = {uuid.lower() for uuid in (advertisement.service_uuids or [])}
                discovered.append({
                    "name": name or "(sem nome)",
                    "address": address,
                    "wban_service": "sim" if SERVICE_UUID in service_uuids else "",
                })
                if name == "WBAN-N1": found[1] = address
                if name == "WBAN-N2": found[2] = address
            with self._lock:
                self._discovered = sorted(discovered, key=lambda item: item["name"].lower())
                for node, state in self._states.items():
                    if node in found:
                        state.address = found[node]
                    state.status = "encontrado" if node in found else "não encontrado"
        except Exception as error:
            with self._lock:
                for state in self._states.values():
                    state.status = "erro ao procurar"
                    state.error = str(error)

    def set_ppg_byte_order(self, node: int, byte_order: str) -> None:
        with self._lock:
            self._ppg_byte_order[node] = byte_order

    def set_ppg_period(self, node: int, period_us: int) -> None:
        with self._lock:
            self._ppg_period_us[node] = period_us

    def connect(self, node: int, address: str, start_stream: bool = True) -> None:
        self.disconnect(node, stop_stream=False)
        with self._lock:
            self._states[node].address = address
            self._states[node].status = "conectando"
            self._states[node].error = ""
        self._submit(self._connect(node, address, start_stream))

    async def _connect(self, node: int, address: str, start_stream: bool) -> None:
        with self._lock:
            self._states[node].address = address
            self._states[node].status = "conectando"
            self._states[node].error = ""
            self._intentional_disconnects.discard(node)
        client = BleakClient(address)
        try:
            await client.connect()
            await client.start_notify(DATA_UUID, self._notification_handler(node))
            if start_stream:
                await client.write_gatt_char(CONTROL_UUID, b"\x01", response=True)
            self._clients[node] = client
            with self._lock:
                self._states[node].status = "transmitindo"
            while client.is_connected:
                await asyncio.sleep(0.5)
        except Exception as error:
            with self._lock:
                if node in self._intentional_disconnects:
                    self._states[node].status = "desconectado"
                else:
                    self._states[node].status = "erro"
                    self._states[node].error = str(error)
        finally:
            self._clients.pop(node, None)
            if client.is_connected:
                await client.disconnect()
            with self._lock:
                if self._states[node].status != "erro":
                    self._states[node].status = "desconectado"

    def _notification_handler(self, expected_node: int) -> Callable:
        def handler(_: int, data: bytearray) -> None:
            try:
                if len(data) < 9:
                    raise ValueError("pacote curto")
                node_id, packet_type, sequence, timestamp_us, _ = struct.unpack_from("<BBHIB", data)
                packet_key = (node_id, packet_type, sequence, timestamp_us)
                rows = decode_packet(
                    data,
                    self._ppg_byte_order.get(expected_node, "little"),
                    self._ppg_period_us.get(expected_node, 10_000),
                )
                if rows and rows[0]["node_id"] != expected_node:
                    raise ValueError("node_id diferente do nó conectado")
                with self._lock:
                    if packet_key in self._seen_packets:
                        return
                    if len(self._packet_history) == self._packet_history.maxlen:
                        self._seen_packets.discard(self._packet_history[0])
                    self._packet_history.append(packet_key)
                    self._seen_packets.add(packet_key)
                    state = self._states[expected_node]
                    state.packets += 1
                    # Keep a full 8-second PPG window for BPM analysis.  IMU/EMG/ECG
                    # samples remain in the capture CSV but must not evict PPG data.
                    self._samples.extend(
                        row for row in rows
                        if row["node_id"] == 1 and row["stream"] == "PPG"
                    )
                    for row in rows:
                        self._capture_writer.writerow({column: row.get(column, "") for column in CSV_COLUMNS})
                    if rows and rows[0]["stream"] == "METRICS":
                        self._metrics[expected_node] = rows[0]
                    self._capture_file.flush()
                    self._capture_rows += len(rows)
            except Exception as error:
                with self._lock:
                    self._states[expected_node].error = str(error)
        return handler

    def disconnect(self, node: int, stop_stream: bool = True) -> None:
        client = self._clients.get(node)
        if client:
            with self._lock:
                self._intentional_disconnects.add(node)
                self._states[node].status = "desconectando"
            self._submit(self._disconnect(node, client, stop_stream))

    async def _disconnect(self, node: int, client: BleakClient, stop_stream: bool) -> None:
        try:
            if client.is_connected:
                if stop_stream:
                    await client.write_gatt_char(CONTROL_UUID, b"\x00", response=True)
                await client.disconnect()
        finally:
            with self._lock:
                self._states[node].status = "desconectado"

    def snapshot(self) -> tuple[dict[int, NodeState], pd.DataFrame, list[dict[str, str]], int, dict[int, dict]]:
        with self._lock:
            states = {node: NodeState(**vars(state)) for node, state in self._states.items()}
            return (states, pd.DataFrame(list(self._samples), columns=CSV_COLUMNS),
                    list(self._discovered), self._capture_rows, dict(self._metrics))

    def capture_download(self) -> bytes:
        with self._lock:
            self._capture_file.flush()
            return self._capture_path.read_bytes()

    def clear(self) -> None:
        with self._lock:
            self._samples.clear()
            self._seen_packets.clear()
            self._packet_history.clear()
            self._metrics.clear()
            self._reset_capture()
            for state in self._states.values():
                state.packets = state.dropped = 0
                state.last_seq.clear()

    def clear_n1_session(self) -> None:
        with self._lock:
            self._samples = deque((sample for sample in self._samples if sample["node_id"] != 1),
                                  maxlen=MAX_SAMPLES)
            state = self._states[1]
            state.packets = state.dropped = 0
            state.last_seq.clear()
        client = self._clients.get(1)
        if client:
            self._submit(self._write_clear(client))

    async def _write_clear(self, client: BleakClient) -> None:
        if client.is_connected:
            await client.write_gatt_char(CONTROL_UUID, b"\x02", response=True)


@st.cache_resource
def monitor() -> BleMonitor:
    return BleMonitor()


def physical_imu(data: pd.DataFrame) -> pd.DataFrame:
    """Convert the configured MPU-6050 raw counts to g and degrees per second."""
    converted = data.copy()
    converted["ax (g)"] = converted["ax"] / 8192.0
    converted["ay (g)"] = converted["ay"] / 8192.0
    converted["az (g)"] = converted["az"] / 8192.0
    converted["gx (°/s)"] = converted["gx"] / 65.5
    converted["gy (°/s)"] = converted["gy"] / 65.5
    converted["gz (°/s)"] = converted["gz"] / 65.5
    return converted


def ppg_metrics(data: pd.DataFrame) -> tuple[float | None, float | None, str]:
    """Match the firmware PPG diagnostic: detrend, filter, reject unstable peaks."""
    ppg = data.sort_values("received_at").tail(800).dropna(subset=["red", "infrared"])
    if len(ppg) < 800:
        return None, None, "Aguardando janela PPG de 8 segundos"

    def detrend(values: list[float]) -> tuple[list[float], float]:
        count = len(values)
        sum_index = (count - 1) * count / 2
        sum_index_sq = (count - 1) * count * (2 * count - 1) / 6
        slope = (count * sum(index * value for index, value in enumerate(values)) -
                 sum_index * sum(values)) / (count * sum_index_sq - sum_index ** 2)
        intercept = (sum(values) - slope * sum_index) / count
        return [value - (intercept + slope * index) for index, value in enumerate(values)], mean(values)

    def band_pass(values: list[float]) -> list[float]:
        previous = values[0]
        high_passed = low_passed = 0.0
        output = []
        for current in values:
            high_passed = 0.96954 * (high_passed + current - previous)
            previous = current
            low_passed += 0.20085 * (high_passed - low_passed)
            output.append(low_passed)
        return output

    def rms(values: list[float]) -> float:
        return math.sqrt(sum(value * value for value in values) / len(values))

    red_ac, red_dc = detrend(ppg["red"].astype(float).tolist())
    ir_ac, ir_dc = detrend(ppg["infrared"].astype(float).tolist())
    red_filtered, ir_filtered = band_pass(red_ac), band_pass(ir_ac)
    red_rms, ir_rms = rms(red_filtered), rms(ir_filtered)
    correlation_denominator = math.sqrt(sum(value * value for value in red_filtered) *
                                        sum(value * value for value in ir_filtered))
    correlation = (sum(left * right for left, right in zip(red_filtered, ir_filtered)) /
                   correlation_denominator if correlation_denominator else 0.0)
    perfusion_index = 100.0 * ir_rms / ir_dc if ir_dc > 0 else 0.0
    stable = (10_000 < ir_dc < 250_000 and 5_000 < red_dc < 250_000 and
              0.10 <= perfusion_index <= 20.0 and correlation >= 0.85)

    peaks: list[int] = []
    threshold = 0.35 * ir_rms
    for index in range(2, len(ir_filtered) - 2):
        current = ir_filtered[index]
        if current < threshold or current <= ir_filtered[index - 1] or current < ir_filtered[index + 1]:
            continue
        if peaks and index - peaks[-1] < 33:
            if current > ir_filtered[peaks[-1]]:
                peaks[-1] = index
        else:
            peaks.append(index)
    intervals = [right - left for left, right in zip(peaks, peaks[1:]) if 33 <= right - left <= 150]
    if len(intervals) < 4 or not stable:
        return None, None, "Sinal PPG instável — ajuste o sensor e mantenha a mão parada"
    median_interval = float(pd.Series(intervals).median())
    accepted = [value for value in intervals if abs(value - median_interval) <= 0.20 * median_interval]
    average_interval = mean(accepted) if len(accepted) >= 4 else 0.0
    variation = (math.sqrt(mean((value - average_interval) ** 2 for value in accepted)) /
                 average_interval if average_interval else 1.0)
    heart_rate = 6000.0 / average_interval if average_interval else 0.0
    if not (40.0 <= heart_rate <= 180.0 and variation < 0.12):
        return None, None, "Sinal PPG instável — ajuste o sensor e mantenha a mão parada"
    ratio = (red_rms / red_dc) / (ir_rms / ir_dc) if red_dc > 0 and ir_dc > 0 and ir_rms else 0.0
    spo2 = 110.0 - 25.0 * ratio
    valid_spo2 = 0.3 <= ratio <= 1.2 and 75.0 <= spo2 <= 100.0
    return heart_rate, (spo2 if valid_spo2 else None), "Sinal PPG estável"


st.set_page_config(page_title="WBAN BLE Monitor", page_icon="📡", layout="wide")
st.title("📡 WBAN BLE Monitor")
st.caption("Visualização simultânea: WBAN-N1 (pulso) e WBAN-N2 (braço).")
ble = monitor()

N1_MODE_OPTIONS = {
    "v5 READ · métricas rápidas": (False, False, "little", 10_000),
    "v5 OPERATION · métricas rápidas": (True, True, "little", 10_000),
    "v4 READ · métricas validadas": (False, False, "little", 10_000),
    "v4 OPERATION · métricas validadas": (True, True, "little", 10_000),
    "v3 READ · métricas validadas": (False, False, "little", 40_000),
    "v3 OPERATION · métricas validadas": (True, True, "little", 40_000),
    "v2 READ · contínuo": (False, False, "little", 10_000),
    "v2 OPERATION · baixo consumo": (True, True, "little", 10_000),
    "Legacy N1": (True, True, "big", 10_000),
}

controls, status = st.columns([1, 3])
with controls:
    if st.button("Procurar nós", use_container_width=True):
        ble.scan()
    if st.button("Limpar captura", use_container_width=True):
        ble.clear()
        st.session_state.pop("capture_download", None)
states, samples, discovered, captured_rows, metrics = ble.snapshot()

if discovered:
    with st.expander("Dispositivos BLE detectados"):
        st.dataframe(pd.DataFrame(discovered), use_container_width=True, hide_index=True)

with status:
    node_columns = st.columns(2)
    for node, column in zip(NODE_NAMES, node_columns):
        state = states[node]
        with column:
            st.subheader(NODE_NAMES[node])
            st.caption(f"{state.status}" + (f" · {state.address}" if state.address else ""))
            if node == 1:
                selected_mode = st.selectbox("Firmware N1", list(N1_MODE_OPTIONS), key="n1-mode")
                start_stream, stop_stream, ppg_byte_order, ppg_period_us = N1_MODE_OPTIONS[selected_mode]
                ble.set_ppg_byte_order(1, ppg_byte_order)
                ble.set_ppg_period(1, ppg_period_us)
                st.caption("READ mantém a aquisição durante STOP/desconexão; OPERATION dorme os sensores.")
            else:
                start_stream, stop_stream = True, True
            address = st.text_input("Endereço BLE", value=state.address, key=f"address-{node}", placeholder="AA:BB:CC:DD:EE:FF")
            start, stop = st.columns(2)
            connect_label = "Conectar" if node == 1 and not start_stream else "Conectar e iniciar"
            if start.button(connect_label, key=f"start-{node}", use_container_width=True):
                if address.strip(): ble.connect(node, address.strip(), start_stream=start_stream)
                else: st.warning("Procure os nós ou informe o endereço BLE.")
            stop_label = "Desconectar" if node == 1 and not stop_stream else "Parar"
            if stop.button(stop_label, key=f"stop-{node}", use_container_width=True):
                ble.disconnect(node, stop_stream=stop_stream)
            if node == 1 and st.button("Limpar / nova sessão", key="clear-n1", use_container_width=True):
                ble.clear_n1_session()
            st.metric("Pacotes recebidos", state.packets)
            if state.error: st.error(state.error)

if st.button("Preparar CSV para download"):
    st.session_state["capture_download"] = ble.capture_download()
if "capture_download" in st.session_state:
    st.download_button("Baixar CSV", st.session_state["capture_download"], "wban_capture.csv", "text/csv")
st.caption(f"{captured_rows} amostras brutas gravadas continuamente em `wban_capture.csv`; "
           "a tela mantém apenas a janela de diagnóstico PPG.")

ppg = samples[(samples["node_id"] == 1) & (samples["stream"] == "PPG")]
st.subheader("N1 · Medidas físicas")
metric = metrics.get(1)
if metric:
    heart_rate = metric["heart_rate_bpm"] if metric["valid_hr"] else None
    spo2 = metric["spo2_pct"] if metric["valid_spo2"] else None
    if not metric["contact"]:
        ppg_status = "Sem contacto confiável do dedo"
    elif metric["motion"]:
        ppg_status = "Movimento detectado — leitura descartada"
    elif metric["perfusion_index"] < 0.25:
        ppg_status = (
            f"Pulso óptico fraco · PI {metric['perfusion_index']:.2f}% "
            "— alivie a pressão e reposicione o dedo"
        )
    elif heart_rate is None:
        ppg_status = (
            f"Sinal PPG instável · PI {metric['perfusion_index']:.2f}% "
            "— mantenha a mão parada"
        )
    else:
        ppg_status = f"Sinal PPG estável · PI {metric['perfusion_index']:.2f}%"
else:
    heart_rate, spo2, ppg_status = ppg_metrics(ppg) if not ppg.empty else (None, None, "Aguardando métricas PPG")
pulse, oxygen = st.columns(2)
pulse.metric("Frequência cardíaca estimada", "—" if heart_rate is None else f"{heart_rate:.0f} bpm")
oxygen.metric("SpO₂ estimada", "—" if spo2 is None else f"{spo2:.1f} %")
st.caption(f"{ppg_status}. Estimativas indicativas; não têm uso clínico.")

st.divider()
st.caption("Protocol: header node_id:u8, type:u8, seq:u16_le, t0_us:u32_le, n:u8. "
           "N1 v2 PPG uses little-endian samples; Legacy N1 uses big-endian samples. "
           "Controls: STOP=0x00, START=0x01, CLEAR=0x02.")

# Re-run while scanner or connections are active, without rendering raw tables/charts.
if any(state.status in {"procurando", "conectando", "desconectando", "transmitindo"} for state in states.values()):
    time.sleep(1)
    st.rerun()
