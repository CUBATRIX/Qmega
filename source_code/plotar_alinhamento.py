#!/usr/bin/env python3
"""Gráfico do teste de alinhamento (teste_alinhamento_pid.ino).

Ao vivo:  python plotar_alinhamento.py --porta COM5      (ou /dev/ttyUSB0)
Arquivo:  python plotar_alinhamento.py --csv log.csv
Dependências: pip install pyserial matplotlib
Ao vivo, as teclas s (motores), m (modo V/C), z (zera yaw/PIDs), x (para) e a (teste automático) enviadas
com a janela do gráfico em foco vão direto ao robô (o monitor serial do Arduino IDE
precisa estar FECHADO, pois a porta é de uso exclusivo).
Ao vivo, fechar a janela salva o CSV e o PNG (nome com data/hora).
"""
import argparse
import time

import matplotlib.pyplot as plt

COLS = ["t_ms", "erro", "yaw", "setpoint", "erro_yaw", "saida",
        "dE", "dC", "dD", "alvo", "lock", "rodando", "modo", "passo"]
DIST_MAX = 600          # mesmo valor do sketch
JANELA_S = 15.0         # janela exibida ao vivo


def parse(linha):
    """Converte uma linha CSV em dict; ignora comentários (#) e cabeçalho."""
    p = linha.strip().split(",")
    if len(p) not in (len(COLS) - 1, len(COLS)) or not p[0].isdigit():
        return None
    try:
        v = [float(x) for x in p]
    except ValueError:
        return None
    if len(v) == len(COLS) - 1:          # CSV antigo, sem a coluna "passo"
        v.append(0.0)
    return dict(zip(COLS, v))


def coluna(dados, nome):
    return [d[nome] for d in dados]


def dist(v):
    return float("nan") if v >= DIST_MAX else v


def desenhar(fig, eixos, dados):
    if len(dados) < 2:
        return
    t = [x / 1000.0 for x in coluna(dados, "t_ms")]
    for a in eixos:
        a.clear()
    ax1, ax2, ax3, ax4 = eixos

    ax1.plot(t, coluna(dados, "erro"), label="erro de visão")
    ax1.axhspan(-0.08, 0.08, color="green", alpha=0.15, label="faixa alinhado")
    lock = coluna(dados, "lock")
    ax1.fill_between(t, -1, 1, where=[l > 0 for l in lock], color="green", alpha=0.10, step="post")
    ax1.set_ylabel("erro (-1..+1)")
    ax1.set_ylim(-1.1, 1.1)

    ax2.plot(t, coluna(dados, "yaw"), label="yaw")
    ax2.plot(t, coluna(dados, "setpoint"), "--", label="yaw alvo")
    ax2.set_ylabel("graus")

    ax3.plot(t, coluna(dados, "saida"), color="tab:red", label="saída do PID (PWM)")
    ax3.set_ylabel("PWM")

    ax4.plot(t, [dist(v) for v in coluna(dados, "dE")], label="esq")
    ax4.plot(t, [dist(v) for v in coluna(dados, "dC")], label="centro", linewidth=2)
    ax4.plot(t, [dist(v) for v in coluna(dados, "dD")], label="dir")
    ax4.set_ylabel("mm")
    ax4.set_xlabel("tempo (s)")

    for ant, d in zip(dados, dados[1:]):     # marca o instante em que o PID é solto (teste automático)
        if d["passo"] and d["passo"] != ant["passo"]:
            for a in eixos:
                a.axvline(d["t_ms"] / 1000.0, color="gray", ls=":", lw=1)

    for a in eixos:
        a.grid(alpha=0.3)
        a.legend(loc="upper right", fontsize=8)
    modo = "C (cascata)" if dados[-1]["modo"] else "V (visão direta)"
    fig.suptitle(f"Alinhamento ao oponente — modo {modo}")


def tempos_de_alinhamento(dados):
    """Tempo entre o alvo aparecer e o lock (alinhamento sustentado)."""
    res, t0 = [], None
    for ant, d in zip(dados, dados[1:]):
        if d["alvo"] and not ant["alvo"]:
            t0 = d["t_ms"]
        if t0 is not None and d["lock"] and not ant["lock"]:
            res.append((d["t_ms"] - t0) / 1000.0)
            t0 = None
    return res


def passos(dados):
    """Degraus do teste automático: do soltar do PID até o lock. Mede tempo, degrau e ultrapassagem."""
    res, ini = [], None
    for ant, d in zip(dados, dados[1:]):
        if d["passo"] and d["passo"] != ant["passo"]:
            ini = {"n": int(d["passo"]), "t0": d["t_ms"], "y0": d["yaw"], "yaws": []}
        elif not d["passo"]:
            ini = None
        if ini is None:
            continue
        ini["yaws"].append(d["yaw"])
        if d["lock"] and not ant["lock"]:
            yf, amp = d["yaw"], d["yaw"] - ini["y0"]
            ov = None
            if abs(amp) >= 2.0:
                s = 1 if amp > 0 else -1
                ov = 100.0 * max(0.0, max((y - yf) * s for y in ini["yaws"])) / abs(amp)
            res.append({"n": ini["n"], "t": (d["t_ms"] - ini["t0"]) / 1000.0, "amp": amp, "ov": ov})
            ini = None
    return res


def imprimir_resumo(dados):
    ps = passos(dados)
    if not ps:
        imprimir_resumo(dados)
        return
    for p in ps:
        ov = "n/d" if p["ov"] is None else f"{p['ov']:.0f}%"
        print(f"Passo {p['n']}: lock em {p['t']:.2f} s | degrau {abs(p['amp']):.0f}° | ultrapassagem {ov}")
    ts = [p["t"] for p in ps]
    m = sum(ts) / len(ts)
    dp = (sum((x - m) ** 2 for x in ts) / len(ts)) ** 0.5
    print(f"Média: {m:.2f} s ± {dp:.2f} s em {len(ts)} passos")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--porta")
    ap.add_argument("--csv")
    ap.add_argument("--baud", type=int, default=115200)
    args = ap.parse_args()
    if not args.porta and not args.csv:
        ap.error("informe --porta ou --csv")

    fig, eixos = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    dados, brutas = [], []

    if args.csv:
        with open(args.csv) as f:
            for linha in f:
                d = parse(linha)
                if d:
                    dados.append(d)
        desenhar(fig, eixos, dados)
        imprimir_resumo(dados)
        plt.tight_layout()
        plt.show()
        return

    import serial  # só necessário ao vivo
    ser = serial.Serial(args.porta, args.baud, timeout=0)
    plt.rcParams["keymap.save"] = []     # 's' passa a ser comando do robô, não "salvar figura"

    def tecla(ev):                       # teclas s/m/z/x na janela do gráfico vão para o robô
        if ev.key in ("s", "m", "z", "x", "a"):
            ser.write((ev.key + "\n").encode())
    fig.canvas.mpl_connect("key_press_event", tecla)
    buf = ""
    plt.ion()
    try:
        while plt.fignum_exists(fig.number):
            buf += ser.read(ser.in_waiting or 1).decode(errors="ignore")
            *linhas, buf = buf.split("\n")
            for l in linhas:
                brutas.append(l.strip())
                d = parse(l)
                if d:
                    dados.append(d)
                elif l.startswith("#"):
                    print(l.strip())
            if dados:
                tfim = dados[-1]["t_ms"]
                janela = [d for d in dados if d["t_ms"] >= tfim - JANELA_S * 1000]
                desenhar(fig, eixos, janela)
            plt.pause(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        ser.close()
        nome = time.strftime("alinhamento_%Y%m%d_%H%M%S")
        with open(nome + ".csv", "w") as f:
            f.write(",".join(COLS) + "\n")
            for d in dados:
                f.write(",".join(f"{d[c]:g}" for c in COLS) + "\n")
        desenhar(fig, eixos, dados)
        fig.savefig(nome + ".png", dpi=150)
        imprimir_resumo(dados)
        print(f"Salvo: {nome}.csv e {nome}.png")


if __name__ == "__main__":
    main()
