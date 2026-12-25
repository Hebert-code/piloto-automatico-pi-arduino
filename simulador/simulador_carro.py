"""
Piloto automatico de velocidade - simulador do carro (hardware-in-the-loop)

O carro e simulado aqui, no computador. O controlador roda no Arduino fisico,
ligado pelo cabo USB. A cada 100 ms o Arduino envia o comando e este programa
devolve a nova velocidade.

Instalar (uma vez):   pip install pyserial matplotlib
Rodar com o Arduino:  python simulador_carro.py --porta COM3        (Windows)
                      python simulador_carro.py --porta /dev/ttyUSB0 (Linux)
Rodar SEM o Arduino:  python simulador_carro.py --simulado
                      (o controlador e imitado em Python, so para testar a tela)

Na janela: dois controles deslizantes mudam a velocidade desejada e a inclinacao
da pista. Ao fechar a janela, os dados do ensaio sao salvos em ensaio.csv.
"""
import argparse
import csv
import math
import sys
import time

# ---------- Modelo do carro (igual ao do projeto) ----------
M = 1200.0     # massa [kg]
C = 0.40       # arrasto aerodinamico: F = C*v^2
G = 9.81       # gravidade [m/s^2]
KF = 40.0      # forca por 1% de comando [N/%]
TS = 0.1       # periodo de amostragem do controlador [s]
V_INICIAL_KMH = 80.0


class Carro:
    """Planta: m*dv/dt = KF*u - C*v|v| - m*g*sen(theta)."""

    def __init__(self, v_kmh=V_INICIAL_KMH):
        self.v = v_kmh / 3.6

    def comando_de_equilibrio(self):
        return C * self.v * abs(self.v) / KF

    def avanca(self, u, inclinacao, dt=TS, subpassos=10):
        """Integra um periodo com o comando u [%] e a inclinacao em fracao (0.05 = 5%)."""
        sen_theta = inclinacao / math.sqrt(1.0 + inclinacao ** 2)
        h = dt / subpassos
        for _ in range(subpassos):
            dv = (KF * u - C * self.v * abs(self.v) - M * G * sen_theta) / M
            self.v += dv * h
        return self.v * 3.6


# ---------- Ligacao com o controlador ----------
class LigacaoSerial:
    """Arduino fisico pela porta serial."""

    def __init__(self, porta):
        import serial  # pyserial
        self.ser = serial.Serial(porta, 115200, timeout=0)
        time.sleep(2.0)                 # o Arduino reinicia ao abrir a porta
        self.ser.reset_input_buffer()
        self.resto = b""

    def envia(self, texto):
        self.ser.write((texto + "\n").encode("ascii"))

    def linhas(self):
        """Devolve as linhas completas que ja chegaram, sem esperar."""
        self.resto += self.ser.read(self.ser.in_waiting or 0)
        *completas, self.resto = self.resto.split(b"\n")
        return [l.decode("ascii", "ignore").strip() for l in completas]

    def fecha(self):
        self.ser.close()


class ArduinoSimulado:
    """Imita o Arduino em Python (mesma equacao de Tustin), para testar sem a placa."""
    KP, KI = 11.556, 2.449
    Q0, Q1 = KP + KI * TS / 2, KI * TS / 2 - KP

    def __init__(self):
        self.u_ant = self.e_ant = 0.0
        self.pendente = None
        self.proximo = time.monotonic()

    def envia(self, texto):
        campos = texto.split(",")
        if campos[0] == "S":
            self.u_ant, self.e_ant, self.pendente = float(campos[1]), 0.0, None
            self.proximo = time.monotonic()
        elif campos[0] == "M":
            self.pendente = (float(campos[1]), float(campos[2]))

    def linhas(self):
        if self.pendente is None or time.monotonic() < self.proximo:
            return []
        ref, vel = self.pendente
        self.pendente = None
        self.proximo = time.monotonic() + TS
        e = (ref - vel) / 3.6
        u = min(max(self.u_ant + self.Q0 * e + self.Q1 * self.e_ant, -100.0), 100.0)
        self.u_ant, self.e_ant = u, e
        return [f"U,{u:.3f}"]

    def fecha(self):
        pass


# ---------- Ensaio: junta o carro e o controlador ----------
class Ensaio:
    def __init__(self, ligacao):
        self.lig = ligacao
        self.carro = Carro()
        self.ref = V_INICIAL_KMH       # velocidade desejada [km/h]
        self.incl = 0.0                # inclinacao [%]
        self.t = 0.0
        self.dados = []                # (t, ref, vel, comando, inclinacao)
        self.ultimo_envio = 0.0
        self.lig.envia(f"S,{self.carro.comando_de_equilibrio():.3f}")
        self._envia_medicao()

    def _envia_medicao(self):
        self.lig.envia(f"M,{self.ref:.2f},{self.carro.v * 3.6:.3f}")
        self.ultimo_envio = time.monotonic()

    def atualiza(self):
        """Processa os comandos que chegaram. Devolve quantos passos foram dados."""
        passos = 0
        for linha in self.lig.linhas():
            if not linha.startswith("U,"):
                continue
            try:
                u = float(linha[2:])
            except ValueError:
                continue
            vel = self.carro.avanca(u, self.incl / 100.0)
            self.t += TS
            self.dados.append((self.t, self.ref, vel, u, self.incl))
            self._envia_medicao()
            passos += 1
        if passos == 0 and time.monotonic() - self.ultimo_envio > 1.0:
            self._envia_medicao()      # mensagem perdida: tenta de novo
        return passos

    def salva_csv(self, arquivo="ensaio.csv"):
        with open(arquivo, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["tempo_s", "referencia_kmh", "velocidade_kmh", "comando_pct", "inclinacao_pct"])
            w.writerows(self.dados)
        return arquivo


# ---------- Tela ----------
def tela(ensaio, titulo, janela_s=60.0):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Slider

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True, height_ratios=[3, 2])
    fig.subplots_adjust(bottom=0.2, top=0.93, hspace=0.12)
    fig.suptitle(titulo, x=0.125, ha="left", fontsize=12)
    (l_ref,) = a1.plot([], [], ":", color="#666666", lw=1.5, label="Referência")
    (l_vel,) = a1.plot([], [], color="#257de0", lw=2, label="Velocidade")
    (l_u,) = a2.plot([], [], color="#f47230", lw=2)
    a1.set_ylabel("Velocidade (km/h)"); a1.set_ylim(50, 130); a1.legend(loc="upper left", frameon=False)
    a2.set_ylabel("Comando (%)  [< 0 = freio]"); a2.set_ylim(-105, 105); a2.set_xlabel("Tempo (s)")
    a2.axhline(0, color="#bbbbbb", lw=1)
    for a in (a1, a2):
        a.grid(color="#e6e6e6"); a.spines[["top", "right"]].set_visible(False)
    leitura = a1.text(0.99, 0.95, "", transform=a1.transAxes, ha="right", va="top", fontsize=11)

    s_ref = Slider(fig.add_axes([0.25, 0.08, 0.6, 0.03]), "Velocidade desejada (km/h)", 60, 120,
                   valinit=ensaio.ref, valstep=1)
    s_inc = Slider(fig.add_axes([0.25, 0.03, 0.6, 0.03]), "Inclinação da pista (%)", -10, 10,
                   valinit=0, valstep=0.5)
    s_ref.on_changed(lambda v: setattr(ensaio, "ref", float(v)))
    s_inc.on_changed(lambda v: setattr(ensaio, "incl", float(v)))

    def quadro(_):
        if ensaio.atualiza() and ensaio.dados:
            t, ref, vel, u, _inc = zip(*ensaio.dados[-int(janela_s / TS):])
            l_ref.set_data(t, ref); l_vel.set_data(t, vel); l_u.set_data(t, u)
            a1.set_xlim(max(0.0, t[-1] - janela_s), max(janela_s, t[-1]))
            leitura.set_text(f"Vel: {vel[-1]:.1f} km/h   Comando: {u[-1]:.0f}%")
        return l_ref, l_vel, l_u

    anim = FuncAnimation(fig, quadro, interval=30, cache_frame_data=False)  # noqa: F841 (manter referencia)
    plt.show()


def main():
    ap = argparse.ArgumentParser(description="Simulador do carro para o piloto automatico (hardware-in-the-loop)")
    ap.add_argument("--porta", help="porta serial do Arduino, por exemplo COM3 ou /dev/ttyUSB0")
    ap.add_argument("--simulado", action="store_true", help="roda sem Arduino, imitando o controlador em Python")
    args = ap.parse_args()
    if not args.porta and not args.simulado:
        ap.error("informe --porta COMx (Arduino fisico) ou --simulado (sem placa)")

    if args.simulado:
        ligacao, titulo = ArduinoSimulado(), "Piloto automático (controlador imitado em Python)"
    else:
        try:
            ligacao = LigacaoSerial(args.porta)
        except Exception as erro:
            sys.exit(f"Nao foi possivel abrir a porta {args.porta}: {erro}\n"
                     "Confira a porta na IDE do Arduino e feche o Monitor Serial antes de rodar.")
        titulo = f"Piloto automático com Arduino físico ({args.porta})"

    ensaio = Ensaio(ligacao)
    try:
        tela(ensaio, titulo)
    finally:
        ligacao.fecha()
        if ensaio.dados:
            print("Ensaio salvo em", ensaio.salva_csv(), f"({len(ensaio.dados)} amostras)")


if __name__ == "__main__":
    main()
