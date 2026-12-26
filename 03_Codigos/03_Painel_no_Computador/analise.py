"""Interpretacao dos sinais da WBAN (roda dentro do dashboard).

sEMG (no do braco): estado do músculo, % da força maxima, repetições e indicio de fadiga.
PPG (no do pulso): frequencia cardiaca e SpO₂ estimadas.
IMPORTANTE: sao indicadores heuristicos, nao diagnostico. O Muscle Sensor v3 entrega a
ENVOLTORIA do sEMG (nao o sinal bruto), entao nao da para calcular a frequencia mediana,
que e o indice de fadiga mais usado na literatura.
"""
import math
import threading
from collections import deque

ADC_V, DIV, GYR = 3.3 / 4095, 1.48, 65.5


def vsensor(c):
    return c * ADC_V * DIV


def percentil(lst, p):
    s = sorted(lst)
    return s[int((len(s) - 1) * p)] if s else 0.0


def media(l):
    return sum(l) / len(l) if l else 0.0


def desvio(l):
    if len(l) < 2:
        return 0.0
    m = media(l)
    return math.sqrt(sum((x - m) ** 2 for x in l) / len(l))


def mavg(x, n):
    out, acc = [], 0.0
    for i, v in enumerate(x):
        acc += v
        if i >= n:
            acc -= x[i - n]
        out.append(acc / min(i + 1, n))
    return out


def _borg_nome(v, escala):
    if escala == "cr10":
        nomes = [(0, "nenhum"), (0.5, "muito, muito leve"), (1, "muito leve"), (2, "leve"), (3, "moderado"),
                 (4, "um pouco forte"), (5, "forte"), (7, "muito forte"), (10, "máximo")]
    else:
        nomes = [(6, "nenhum esforço"), (9, "muito leve"), (11, "leve"), (13, "um pouco difícil"),
                 (15, "difícil"), (17, "muito difícil"), (19, "extremamente difícil"), (20, "máximo")]
    r = nomes[0][1]
    for lim, n in nomes:
        if v >= lim:
            r = n
    return r


class Analisador:
    def __init__(self, live):
        self.live = live
        self.since = {}
        self.lock = threading.Lock()
        self.reset()

    def reset(self):
        with self.lock:
            self.vs = None
            self.buf = deque(maxlen=200 * 40)
            self.cal = {}
            self.cal_req = None
            self.cal_msg = ""
            self.vmax = 0.0
            self.in_c = False
            self.cur = None
            self.cons = []
            self.ema_g = None
            self.t_semg = 0.0
            self.nsem = 0
            self.init, self.base, self.sig = [], 0.1, 0.02
            self.above = self.below = 0
            self.t_drop = None
            self.ir, self.red = deque(maxlen=100 * 12), deque(maxlen=100 * 12)
            self.mov1 = deque(maxlen=100 * 3)
            self.ppg = {"fc": None, "spo2": None, "qual": "sem dados"}

    # ---------- entrada ----------
    def calibrar(self, modo):
        with self.lock:
            if modo == "reset":
                self.cal, self.cal_req, self.cal_msg = {}, None, ""
                self.cons, self.vmax = [], 0.0
                return
            self.cal_req = {"modo": modo, "t0": None, "vals": []}
            self.cal_msg = "Fique em REPOUSO (músculo relaxado) por 5 s..." if modo == "repouso" else \
                "Faça a CONTRAÇÃO MÁXIMA e mantenha por 5 s..."

    def update(self):
        novos = self.live.get(self.since)
        with self.lock:
            nsem = next((k[4:] for k in novos if k.startswith("semg")), None)
            nppg = next((k[3:] for k in novos if k.startswith("ppg")), None)
            for k, d in novos.items():
                self.since[k] = d["i"]
                if k.startswith("semg"):
                    for t, v in zip(d["t"], d["v"]):
                        self._semg(t, v[0])
                elif k.startswith("imu") and k[3:] == nsem:
                    for t, v in zip(d["t"], d["v"]):
                        self._imu_braco(v)
                elif k.startswith("imu") and k[3:] == nppg:
                    for v in d["v"]:
                        self.mov1.append(math.sqrt(v[3] ** 2 + v[4] ** 2 + v[5] ** 2) / GYR)
                elif k.startswith("ppg"):
                    for v in d["v"]:
                        self.red.append(v[0]); self.ir.append(v[1])
            self._ppg()

    # ---------- sEMG ----------
    def _mvc(self, base):
        if "mvc" in self.cal:
            return max(self.cal["mvc"], base + 0.05)
        picos = [c["vpeak"] for c in self.cons[-20:]]
        ref = percentil(picos, 0.9) if picos else 0.0
        if self.in_c and self.cur:
            ref = max(ref, self.cur["vmax"])
        return max(ref, base + 0.3)

    def _limiares(self):
        base = self.cal.get("base", self.base)
        sig = self.cal.get("sigma", self.sig)
        mvc = self._mvc(base)
        on = base + max(min(5 * sig, 0.3 * (mvc - base)), 0.12 * (mvc - base), 0.06)
        off = base + 0.5 * (on - base)
        return base, sig, mvc, on, off

    def _semg(self, t, raw):
        v = vsensor(raw)
        self.vs = v if self.vs is None else self.vs + 0.0247 * (v - self.vs)
        vs = self.vs
        self.buf.append((t, vs))
        self.nsem += 1
        # --- inicio: 2 s para conhecer o repouso
        if self.nsem <= 400:
            self.init.append(vs)
            if self.nsem == 400:
                self.base = percentil(self.init, 0.1)
                self.sig = max(0.01, min(0.05, 1.25 * media([min(abs(x - self.base), 0.1) for x in self.init])))
            return
        # --- calibracao pedida pelo usuario
        r = self.cal_req
        if r:
            if r["t0"] is None:
                r["t0"] = t
            if t - r["t0"] >= 1.0:
                r["vals"].append(vs)
            if t - r["t0"] >= 6.0:
                vals = r["vals"]
                if r["modo"] == "repouso":
                    self.cal["base"], self.cal["sigma"] = media(vals), max(0.005, desvio(vals))
                    self.cal_msg = f"Repouso calibrado: {self.cal['base']:.2f} V. Agora calibre a força máxima."
                else:
                    self.cal["mvc"] = percentil(vals, 0.95)
                    self.cal_msg = f"Força máxima calibrada: {self.cal['mvc']:.2f} V."
                self.cal_req = None
        base, sig, mvc, on, off = self._limiares()
        # --- repouso acompanha a deriva lentamente (so fora da contracao)
        if not self.in_c and "base" not in self.cal and vs < on:
            self.base += (0.02 if vs < self.base else 0.001) * (vs - self.base)
            self.sig += 0.002 * (1.25 * min(abs(vs - self.base), 0.1) - self.sig)
            self.sig = max(0.01, min(0.15, self.sig))
        # --- maquina de estados com debounce
        if not self.in_c:
            self.above = self.above + 1 if vs > on else 0
            if self.above >= 20:                       # 0,1 s acima do limiar
                self.in_c, self.cur = True, {"t0": t - 0.1, "ps": [], "ts": [], "trem": [], "vmax": vs}
                self.below = 0; self.t_drop = None
        if self.in_c:
            c = self.cur
            p = (vs - base) / (mvc - base) * 100.0
            c["ps"].append(p); c["ts"].append(t); c["vmax"] = max(c["vmax"], vs)
            if vs < off:
                if self.below == 0:
                    self.t_drop = t
                self.below += 1
            else:
                self.below = 0
            if self.below >= 80:                       # 0,4 s abaixo do limiar de saida
                self.in_c = False
                dur = self.t_drop - c["t0"]
                if dur >= 0.4:
                    self.cons.append({"t0": c["t0"], "dur": dur, "peak": max(c["ps"]), "mean": media(c["ps"]),
                                      "vpeak": c["vmax"],
                                      "trem": math.sqrt(media(c["trem"])) if c["trem"] else None, "ps": c["ps"]})
                    del self.cons[:-300]
                self.cur = None
                self.above = 0

    def _imu_braco(self, v):
        g = math.sqrt(v[3] ** 2 + v[4] ** 2 + v[5] ** 2) / GYR
        self.ema_g = g if self.ema_g is None else self.ema_g + 0.0198 * (g - self.ema_g)
        if self.in_c and self.cur is not None:
            self.cur["trem"].append((g - self.ema_g) ** 2)

    def _fadiga(self):
        motivos, score = [], 0
        cs = [c for c in self.cons if c["dur"] >= 0.5]
        if len(cs) >= 6:
            a, b = media([c["peak"] for c in cs[:3]]), media([c["peak"] for c in cs[-3:]])
            if a > 5:
                q = (a - b) / a * 100
                if q >= 30: score += 2
                elif q >= 15: score += 1
                if q >= 15:
                    motivos.append(f"o pico das contrações caiu {q:.0f} % desde as 3 primeiras repetições (perda de força)")
            tr = [c["trem"] for c in cs if c["trem"] is not None and c["dur"] >= 1.0]
            if len(tr) >= 6:
                a, b = media(tr[:3]), media(tr[-3:])
                if a > 0.1 and b / a >= 1.5:
                    score += 2 if b / a >= 2.5 else 1
                    motivos.append(f"o tremor medido pelo giroscópio aumentou {b / a:.1f}x")
        longa = self.cur if (self.in_c and self.cur and self.cur["ts"] and self.cur["ts"][-1] - self.cur["t0"] >= 5) else (
            cs[-1] if cs and cs[-1]["dur"] >= 5 else None)
        if longa:
            ps = longa["ps"]; n = len(ps) // 3
            f, l = media(ps[:n]), media(ps[-n:])
            if f >= 10:
                s = (l - f) / f * 100
                if s >= 30: score += 2
                elif s >= 15: score += 1
                if s >= 15:
                    motivos.append(f"a amplitude subiu {s:.0f} % durante a contração mantida (compensação típica de fadiga, se a força foi constante)")
                elif s <= -25:
                    score += 1
                    motivos.append(f"a amplitude caiu {-s:.0f} % durante a contração mantida (perda de força)")
        pronto = len(cs) >= 6 or longa is not None
        if not pronto:
            return {"nivel": "coletando", "score": 0, "motivos": [f"faça ao menos 6 contrações (feitas: {len(cs)}) ou mantenha uma por 5 s"]}
        nivel = "sem sinais" if score == 0 else "baixa" if score == 1 else "moderada" if score <= 3 else "alta"
        return {"nivel": nivel, "score": score, "motivos": motivos or ["sem queda de força nem aumento de tremor"]}

    # ---------- PPG ----------
    def _ppg(self):
        n = len(self.ir)
        mov = media(list(self.mov1)) if self.mov1 else 0.0
        if n < 300:
            self.ppg = {"fc": None, "spo2": None, "qual": "sem dados" if n == 0 else "coletando"}
            return
        ir, red = list(self.ir), list(self.red)
        dc_ir, dc_red = media(ir[-500:]), media(red[-500:])
        if dc_ir < 20000:
            self.ppg = {"fc": None, "spo2": None, "qual": "sem contato com a pele"}
            return
        ma = mavg(ir, 80)
        sig = [a - b for a, b in zip(ir, ma)]
        sig = mavg(sig, 5)[80:]
        sd = desvio(sig)
        pk = []
        for i in range(2, len(sig) - 2):
            if sig[i] > 0.5 * sd and sig[i] >= max(sig[i - 2:i + 3]) and (not pk or i - pk[-1] >= 35):
                pk.append(i)
        ibis = [(b - a) / 100.0 for a, b in zip(pk, pk[1:]) if 0.33 <= (b - a) / 100.0 <= 1.5]
        fc, qual = None, "sinal fraco"
        if len(ibis) >= 4:
            md = sorted(ibis)[len(ibis) // 2]
            var = media([abs(x - md) for x in ibis]) / md
            fc = 60.0 / md
            qual = "boa" if var < 0.15 else "ruim (irregular)"
        spo2 = None
        if fc and qual == "boa" and dc_red > 0:
            sr = mavg([a - b for a, b in zip(red, mavg(red, 80))], 5)[80:]
            R = (desvio(sr) / dc_red) / (desvio(sig) / dc_ir) if desvio(sig) > 0 else 0
            if 0.2 < R < 1.5:
                spo2 = max(70.0, min(100.0, 110 - 25 * R))
        if mov > 40:
            qual, fc, spo2 = "movimento do pulso", None, None
        self.ppg = {"fc": fc, "spo2": spo2, "qual": qual}

    # ---------- saida ----------
    def resumo(self):
        with self.lock:
            out = {"cal_msg": self.cal_msg, "calibrado": {"repouso": "base" in self.cal, "maxima": "mvc" in self.cal}}
            msgs = []
            if self.buf and self.nsem > 400:
                base, sigma, mvc, on, off = self._limiares()
                v = self.vs
                p = max(0.0, (v - base) / (mvc - base) * 100.0)
                if self.in_c:
                    d = self.cur["ts"][-1] - self.cur["t0"] if self.cur["ts"] else 0
                    nivel = "leve" if p < 30 else "moderada" if p < 60 else "forte"
                    estado = f"Contraindo ({nivel}), há {d:.0f} s"
                else:
                    estado = "Músculo em repouso"
                f = self._fadiga()
                out["semg"] = {"estado": estado, "pct": round(p), "reps": len([c for c in self.cons if c["dur"] >= 0.5]),
                               "volts": round(v, 2), "fadiga": f, "base": round(base, 3), "mvc": round(mvc, 2), "lim_on": round(on, 3),
                               "modo": "calibrado" if ("mvc" in self.cal) else "automático (relativo às suas contrações)"}
                msgs.append(f"Braço: {estado.lower()}" + (f", {p:.0f} % da força maxima" if self.in_c else "") +
                            f"; {out['semg']['reps']} repetições.")
                if f["nivel"] == "coletando":
                    msgs.append("Fadiga: coletando dados para avaliar.")
                else:
                    msgs.append(f"Fadiga: {f['nivel']}" + ("" if f["score"] == 0 else " - " + "; ".join(f["motivos"]) + ".") )
            bg = self.live.borg[-1] if getattr(self.live, "borg", None) else None
            if bg:
                nome = _borg_nome(bg["v"], bg["e"])
                out["borg"] = {"valor": bg["v"], "escala": bg["e"], "texto": nome}
                msgs.append(f"Borg informado: {bg['v']:g} ({nome}).")
                alto = bg["v"] >= (7 if bg["e"] == "cr10" else 15)
                f = out.get("semg", {}).get("fadiga", {}).get("nivel")
                if alto and f in ("sem sinais", "baixa"):
                    msgs.append("O esforço percebido está alto, mas os sensores ainda não mostram queda de força. Normal no começo; confira a calibração.")
            out["ppg"] = self.ppg
            if self.ppg.get("fc"):
                msgs.append(f"Pulso: {self.ppg['fc']:.0f} bpm" + (f", SpO₂ estimada {self.ppg['spo2']:.0f} %." if self.ppg.get("spo2") else "."))
            elif self.ir:
                msgs.append(f"Pulso: {self.ppg['qual']}.")
            out["mensagens"] = msgs
            return out
