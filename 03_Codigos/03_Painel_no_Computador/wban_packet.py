"""Formato de mensagens da WBAN (mesmo formato do artigo, Tabela de mensagens).

Cabecalho (9 bytes, little-endian):
    node_id (u8) | type (u8) | seq (u16) | t0_us (u32) | n (u8)
Carga util: n amostras do tipo indicado.
"""
import struct

HEADER = struct.Struct("<BBHIB")          # 1+1+2+4+1 = 9 bytes

TYPE_PPG, TYPE_IMU, TYPE_SEMG, TYPE_ECG = 0, 1, 2, 3
TYPE_NAMES = {TYPE_PPG: "ppg", TYPE_IMU: "imu", TYPE_SEMG: "semg", TYPE_ECG: "ecg"}

# bytes por amostra: PPG = vermelho+IR, 3 bytes cada (FIFO do MAX30102, 18 bits);
# IMU = 6 eixos int16; sEMG e ECG = 1 canal uint16 (ADC de 12 bits em 16 bits)
BYTES_PER_SAMPLE = {TYPE_PPG: 6, TYPE_IMU: 12, TYPE_SEMG: 2, TYPE_ECG: 2}
FS_HZ = {TYPE_PPG: 100, TYPE_IMU: 100, TYPE_SEMG: 200, TYPE_ECG: 250}

ATT_MTU = 247                              # MTU negociado
MAX_NOTIFY = ATT_MTU - 3                   # 244 bytes por notificacao
MAX_SAMPLES = {t: (MAX_NOTIFY - HEADER.size) // b for t, b in BYTES_PER_SAMPLE.items()}


def pack_packet(node_id, sig_type, seq, t0_us, samples):
    """samples: lista de tuplas (PPG: (red, ir); IMU: 6 inteiros; sEMG/ECG: (v,))."""
    n = len(samples)
    if n == 0 or n > MAX_SAMPLES[sig_type]:
        raise ValueError("n=%d fora de 1..%d para o tipo %d" % (n, MAX_SAMPLES[sig_type], sig_type))
    body = bytearray()
    for s in samples:
        if sig_type == TYPE_PPG:
            red, ir = s
            body += (red & 0x3FFFF).to_bytes(3, "big") + (ir & 0x3FFFF).to_bytes(3, "big")
        elif sig_type == TYPE_IMU:
            body += struct.pack("<6h", *s)
        else:
            body += struct.pack("<H", s[0])
    return HEADER.pack(node_id, sig_type, seq & 0xFFFF, t0_us & 0xFFFFFFFF, n) + bytes(body)


def unpack_packet(data):
    """Decodifica uma notificacao. Levanta ValueError se o tamanho nao bate."""
    if len(data) < HEADER.size:
        raise ValueError("pacote menor que o cabecalho")
    node_id, sig_type, seq, t0_us, n = HEADER.unpack_from(data, 0)
    if sig_type not in BYTES_PER_SAMPLE:
        raise ValueError("tipo desconhecido: %d" % sig_type)
    size = BYTES_PER_SAMPLE[sig_type]
    if len(data) != HEADER.size + n * size:
        raise ValueError("tamanho inconsistente: %d bytes para n=%d" % (len(data), n))
    samples, off = [], HEADER.size
    for _ in range(n):
        chunk = data[off:off + size]
        off += size
        if sig_type == TYPE_PPG:
            samples.append((int.from_bytes(chunk[:3], "big"), int.from_bytes(chunk[3:], "big")))
        elif sig_type == TYPE_IMU:
            samples.append(struct.unpack("<6h", chunk))
        else:
            samples.append(struct.unpack("<H", chunk))
    return {"node_id": node_id, "type": sig_type, "seq": seq, "t0_us": t0_us, "n": n, "samples": samples}


class LossCounter:
    """Conta mensagens perdidas por (no, tipo) a partir do numero de sequencia (u16)."""

    def __init__(self):
        self.last, self.lost, self.received = {}, {}, {}

    def update(self, node_id, sig_type, seq):
        k = (node_id, sig_type)
        self.received[k] = self.received.get(k, 0) + 1
        if k in self.last:
            gap = (seq - self.last[k] - 1) & 0xFFFF
            if gap:
                self.lost[k] = self.lost.get(k, 0) + gap
        self.last[k] = seq

    def loss_ratio(self, node_id, sig_type):
        k = (node_id, sig_type)
        lost, rec = self.lost.get(k, 0), self.received.get(k, 0)
        return lost / (lost + rec) if (lost + rec) else 0.0


class TimeUnwrapper:
    """t0_us e u32 e volta a zero em ~71,6 min; acumula as voltas."""

    def __init__(self):
        self.last, self.offset = {}, {}

    def unwrap(self, node_id, t0_us):
        last = self.last.get(node_id)
        off = self.offset.get(node_id, 0)
        if last is not None and t0_us < last - 2**31:
            off += 2**32
        self.last[node_id], self.offset[node_id] = t0_us, off
        return t0_us + off
