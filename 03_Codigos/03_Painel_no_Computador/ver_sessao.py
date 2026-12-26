"""Grafico da sessao gravada pelo coordenador.

Depois de gravar:   py -3.12 ver_sessao.py --pasta sessao_001
Ao vivo (2o terminal, enquanto o coordenador roda):
                    py -3.12 ver_sessao.py --pasta sessao_001 --ao-vivo
Requer: py -3.12 -m pip install matplotlib pandas
"""
import argparse
import os

import matplotlib.pyplot as plt
import pandas as pd

ACC_LSB, GYR_LSB = 8192.0, 65.5      # +-4 g e +-500 graus/s (firmware)
ADC_V = 3.3 / 4095                   # volts no pino D34
DIV = 1.48                           # divisor 3K3+6K8 -> volts na saida do sensor
COR = {"semg": "#d1495b", "ax": "#2e86ab", "ay": "#3bb273", "az": "#f6ae2d",
       "gx": "#2e86ab", "gy": "#3bb273", "gz": "#f6ae2d", "red": "#d1495b", "ir": "#6c5ce7"}


def ler(pasta, nome):
    p = os.path.join(pasta, nome + ".csv")
    if not os.path.exists(p) or os.path.getsize(p) < 30:
        return None
    try:
        df = pd.read_csv(p)
    except Exception:
        return None
    if df.empty:
        return None
    df["t"] = df["t_no_s"] - df["t_no_s"].iloc[0]
    return df


def desenhar(fig, pasta, janela=None):
    fig.clear()
    d = {n: ler(pasta, n) for n in ("semg", "imu", "ppg")}
    d = {k: v for k, v in d.items() if v is not None}
    if not d:
        fig.text(0.5, 0.5, "sem dados ainda em " + pasta, ha="center")
        return
    ax = fig.subplots(len(d), 1, sharex=True) if len(d) > 1 else [fig.subplots()]
    i = 0
    tmax = max(v["t"].iloc[-1] for v in d.values())
    for nome, df in d.items():
        if janela:
            df = df[df["t"] >= tmax - janela]
        a = ax[i]; i += 1
        if nome == "semg":
            v = df["valor"] * ADC_V * DIV
            a.plot(df["t"], v, color=COR["semg"], lw=1)
            a.set_ylabel("sEMG (V na saida\ndo sensor)")
            a.set_title(f"Envoltoria do sEMG: media {v.mean():.2f} V, pico {v.max():.2f} V", loc="left", fontsize=10)
        elif nome == "imu":
            for c in ("ax", "ay", "az"):
                a.plot(df["t"], df[c] / ACC_LSB, color=COR[c], lw=1, label=c)
            a.set_ylabel("aceleracao (g)")
            a.legend(loc="upper right", ncol=3, fontsize=8)
            mag = ((df["ax"]**2 + df["ay"]**2 + df["az"]**2) ** 0.5 / ACC_LSB).mean()
            a.set_title(f"IMU (MPU-6050): |a| medio {mag:.2f} g (parado deve ficar perto de 1,00 g)", loc="left", fontsize=10)
        else:
            a.plot(df["t"], df["ir"], color=COR["ir"], lw=1, label="IR")
            a.plot(df["t"], df["red"], color=COR["red"], lw=1, label="vermelho")
            a.set_ylabel("PPG (contagens)")
            a.legend(loc="upper right", ncol=2, fontsize=8)
            a.set_title("PPG (MAX30102)", loc="left", fontsize=10)
        a.grid(alpha=.3)
    ax[-1].set_xlabel("tempo (s)")
    fig.suptitle("WBAN - sessao " + os.path.basename(os.path.abspath(pasta)), fontweight="bold")
    fig.tight_layout()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--pasta", default="sessao_001")
    ap.add_argument("--ao-vivo", action="store_true")
    ap.add_argument("--janela", type=float, default=10.0, help="segundos mostrados ao vivo")
    a = ap.parse_args()
    fig = plt.figure(figsize=(11, 7))
    if a.ao_vivo:
        plt.ion(); plt.show(block=False)
        while plt.fignum_exists(fig.number):
            desenhar(fig, a.pasta, a.janela)
            plt.pause(0.5)
    else:
        desenhar(fig, a.pasta)
        out = os.path.join(a.pasta, "grafico.png")
        fig.savefig(out, dpi=150)
        print("salvo em", out)
        plt.show()
