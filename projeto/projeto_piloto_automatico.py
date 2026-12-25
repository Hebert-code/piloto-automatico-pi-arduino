"""
Piloto automatico de velocidade (cruise control)
Projeto do controlador PI pelo Lugar das Raizes + discretizacao por Tustin.

Requisitos: numpy, scipy, matplotlib
Uso:        python projeto_piloto_automatico.py
Saida:      numeros do projeto no terminal e figuras fig1..fig4 (.png) na mesma pasta.
"""
import os
import numpy as np
from scipy import signal
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

PASTA = os.path.dirname(os.path.abspath(__file__))
AZUL, LARANJA, VERDE, CINZA = "#257de0", "#f47230", "#00b894", "#666666"
plt.rcParams.update({
    "font.size": 11, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "grid.color": "#e6e6e6", "grid.linewidth": 0.8,
    "axes.edgecolor": "#999999", "lines.linewidth": 2, "figure.dpi": 130,
    "legend.frameon": False,
})

# ----------------------------------------------------------------------------
# 1) MODELO DO CARRO
# ----------------------------------------------------------------------------
m = 1200.0        # massa do veiculo [kg]
c = 0.40          # arrasto aerodinamico: F_arrasto = c*v^2  [N.s^2/m^2]
g = 9.81          # gravidade [m/s^2]
Kf = 40.0         # forca por 1% de comando [N/%]  (100% = 4000 N, acelerando ou freando)
U_MIN, U_MAX = -100.0, 100.0  # comando [%]: negativo = freio, positivo = acelerador

KMH = 3.6
v0 = 80.0 / KMH               # ponto de operacao: 80 km/h = 22,22 m/s
u0 = c * v0**2 / Kf           # acelerador que mantem 80 km/h no plano [%]

# Modelo nao linear:  m*dv/dt = Kf*u - c*v^2 - m*g*sin(theta)
# Linearizando em torno de v0:  c*v^2 ~ c*v0^2 + (2*c*v0)*(v - v0)
b = 2 * c * v0                # arrasto linearizado [N.s/m]
# G(s) = V(s)/U(s) = Kf / (m*s + b)
polo_planta = -b / m
tau = m / b


def dvdt(v, u, inclinacao):
    """Dinamica nao linear do carro. inclinacao em fracao (0.05 = 5%)."""
    theta = np.arctan(inclinacao)
    return (Kf * u - c * v * abs(v) - m * g * np.sin(theta)) / m


# ----------------------------------------------------------------------------
# 2) PROJETO DO PI PELO LUGAR DAS RAIZES
# ----------------------------------------------------------------------------
# Especificacoes: amortecimento zeta = 0,7 e tempo de acomodacao (2%) de ~20 s
zeta = 0.7
ts_desejado = 20.0
sigma = 4.0 / ts_desejado                 # parte real dos polos
wn = sigma / zeta
wd = wn * np.sqrt(1 - zeta**2)
sd = complex(-sigma, wd)                  # polo dominante desejado

# C(s) = Kp*(s + z)/s. Condicao de angulo no ponto sd:
#   ang(sd + z) - ang(sd) - ang(sd - polo_planta) = -180 graus
ang_zero = -np.pi + np.angle(sd) + np.angle(sd - polo_planta)
z = sigma + wd / np.tan(ang_zero)         # posicao do zero do PI (em s = -z)
# Condicao de modulo: |Kp * (sd+z)/sd * (Kf/m)/(sd - polo_planta)| = 1
Kp = abs(sd) * abs(sd - polo_planta) / (abs(sd + z) * Kf / m)
Ki = Kp * z

# Conferencia: polos de malha fechada de  m*s^2 + (b + Kf*Kp)*s + Kf*Ki = 0
polos_mf = np.roots([m, b + Kf * Kp, Kf * Ki])

# ----------------------------------------------------------------------------
# 3) DISCRETIZACAO POR TUSTIN
# ----------------------------------------------------------------------------
Ts = 0.1          # periodo de amostragem [s]


def tustin_pi(Kp, Ki, Ts):
    """C(s) = Kp + Ki/s  com  s = (2/Ts)*(z-1)/(z+1)
    =>  u[k] = u[k-1] + q0*e[k] + q1*e[k-1]"""
    q0 = Kp + Ki * Ts / 2
    q1 = Ki * Ts / 2 - Kp
    return q0, q1


q0, q1 = tustin_pi(Kp, Ki, Ts)
# conferencia com o metodo bilinear do SciPy
numd, dend = signal.bilinear([Kp, Ki], [1, 0], fs=1 / Ts)

# ----------------------------------------------------------------------------
# 4) SIMULADORES
# ----------------------------------------------------------------------------
DT = 0.002        # passo de integracao da planta [s]


def rk4(v, u, incl):
    k1 = dvdt(v, u, incl)
    k2 = dvdt(v + DT / 2 * k1, u, incl)
    k3 = dvdt(v + DT / 2 * k2, u, incl)
    k4 = dvdt(v + DT * k3, u, incl)
    return v + DT / 6 * (k1 + 2 * k2 + 2 * k3 + k4)


def simular(t_fim, ref_fn, incl_fn, modo, Ts=Ts, v_ini=v0, anti_windup=True):
    """modo: 'aberta' (acelerador fixo em u0), 'continuo' (PI analogico)
    ou 'discreto' (PI de Tustin, atualizado a cada Ts com segurador de ordem zero)."""
    n = int(round(t_fim / DT))
    t = np.arange(n + 1) * DT
    v = np.empty(n + 1)
    u = np.empty(n + 1)
    v[0] = v_ini
    integ = u0 if modo == "continuo" else 0.0   # integrador parte do equilibrio
    u_k1, e_k1 = u0, 0.0                        # memorias do controlador discreto
    u_k1_livre = u0
    passos_ts = int(round(Ts / DT))
    u_atual = u0
    for k in range(n + 1):
        ref = ref_fn(t[k])
        e = ref - v[k]
        if modo == "aberta":
            u_atual = u0
        elif modo == "continuo":
            u_livre = Kp * e + integ
            u_atual = min(max(u_livre, U_MIN), U_MAX)
            if not (anti_windup and u_livre != u_atual):
                integ += Ki * e * DT
        elif k % passos_ts == 0:                # instante de amostragem
            if anti_windup:
                u_livre = u_k1 + q_ts[0] * e + q_ts[1] * e_k1
                u_atual = min(max(u_livre, U_MIN), U_MAX)
                u_k1 = u_atual                  # guarda o valor JA saturado
            else:
                u_k1_livre = u_k1_livre + q_ts[0] * e + q_ts[1] * e_k1
                u_atual = min(max(u_k1_livre, U_MIN), U_MAX)
            e_k1 = e
        u[k] = u_atual
        if k < n:
            v[k + 1] = rk4(v[k], u_atual, incl_fn(t[k]))
    return t, v * KMH, u


def metricas(t, v_kmh, v_ini, v_fim, t_degrau):
    """Sobressinal [%] e tempo de acomodacao 2% [s] de um degrau v_ini -> v_fim."""
    amp = v_fim - v_ini
    trecho = t >= t_degrau
    mp = (v_kmh[trecho].max() - v_fim) / amp * 100
    fora = np.where(trecho & (np.abs(v_kmh - v_fim) > 0.02 * abs(amp)))[0]
    ts = t[fora[-1]] - t_degrau if len(fora) else 0.0
    return mp, ts


# ----------------------------------------------------------------------------
# 5) RESULTADOS
# ----------------------------------------------------------------------------
if __name__ == "__main__":
    print("=== MODELO ===")
    print(f"v0 = {v0:.3f} m/s (80 km/h)   u0 = {u0:.2f} %   b = {b:.2f} N.s/m")
    print(f"G(s) = {Kf:.0f} / ({m:.0f} s + {b:.2f})   polo = {polo_planta:.4f}   tau = {tau:.1f} s")
    print("=== PROJETO (lugar das raizes) ===")
    print(f"polos desejados: {-sigma:.3f} +/- j{wd:.3f}   (zeta={zeta}, wn={wn:.3f} rad/s)")
    print(f"zero do PI em s = {-z:.4f}")
    print(f"Kp = {Kp:.3f} %/(m/s)    Ki = {Ki:.3f} %/(m/s.s)")
    print(f"polos de malha fechada obtidos: {polos_mf}")
    print("=== TUSTIN ===")
    print(f"Ts = {Ts} s  ->  u[k] = u[k-1] + {q0:.4f} e[k] + ({q1:.4f}) e[k-1]")
    print(f"scipy.signal.bilinear: num = {numd}, den = {dend}")

    # ---- Figura 1: lugar das raizes -------------------------------------
    # 1 + K * (Kf/m)*(s+z) / (s*(s - polo_planta)) = 0
    ganhos = np.concatenate([np.linspace(0, 3 * Kp, 3000), np.linspace(3 * Kp, 12 * Kp, 2000)])
    ramos = np.array([np.roots([m, b + Kf * K, Kf * K * z]) for K in ganhos])
    ramos = np.sort_complex(ramos)
    fig, ax = plt.subplots(figsize=(7.5, 5))
    ax.plot(ramos.real, ramos.imag, ".", ms=2.5, color=AZUL)
    ax.plot([], [], color=AZUL, label="Lugar das raízes")
    ax.plot([0, polo_planta], [0, 0], "x", ms=9, mew=2, color=CINZA, label="Polos de malha aberta")
    ax.plot([-z], [0], "o", ms=9, mfc="white", mew=2, color=CINZA, label="Zero do PI")
    ax.plot(polos_mf.real, polos_mf.imag, "s", ms=8, color=LARANJA, label=f"Polos escolhidos (Kp = {Kp:.1f})")
    r = 1.4
    ax.plot([0, -r * zeta], [0, r * np.sqrt(1 - zeta**2)], "--", lw=1, color=CINZA)
    ax.plot([0, -r * zeta], [0, -r * np.sqrt(1 - zeta**2)], "--", lw=1, color=CINZA)
    ax.annotate("ζ = 0,7", (-0.62, 0.66), color=CINZA)
    ax.set_xlim(-1.35, 0.1); ax.set_ylim(-0.75, 0.75)
    ax.set_xlabel("Eixo real (1/s)"); ax.set_ylabel("Eixo imaginário (rad/s)")
    ax.set_title("Lugar das raízes de C(s)G(s) com o zero do PI em s = −%.3f" % z, loc="left")
    ax.legend(loc="lower left")
    fig.tight_layout(); fig.savefig(os.path.join(PASTA, "fig1_lugar_das_raizes.png")); plt.close(fig)

    # ---- Figura 2: degrau 80->100 km/h e subida de 5% --------------------
    T_DEGRAU, T_SUBIDA, T_FIM = 5.0, 60.0, 120.0
    ref_fn = lambda t: (100.0 if t >= T_DEGRAU else 80.0) / KMH
    incl_fn = lambda t: 0.05 if t >= T_SUBIDA else 0.0
    q_ts = (q0, q1)
    t, v_ab, u_ab = simular(T_FIM, lambda t: v0, incl_fn, "aberta")
    _, v_c, u_c = simular(T_FIM, ref_fn, incl_fn, "continuo")
    _, v_d, u_d = simular(T_FIM, ref_fn, incl_fn, "discreto")
    mp_c, ts_c = metricas(t[t < T_SUBIDA], v_c[t < T_SUBIDA], 80, 100, T_DEGRAU)
    mp_d, ts_d = metricas(t[t < T_SUBIDA], v_d[t < T_SUBIDA], 80, 100, T_DEGRAU)
    queda_c = 100 - v_c[t >= T_SUBIDA].min()
    print("=== DEGRAU 80 -> 100 km/h (planta nao linear) ===")
    print(f"continuo : sobressinal = {mp_c:.1f} %   ts(2%) = {ts_c:.1f} s")
    print(f"discreto : sobressinal = {mp_d:.1f} %   ts(2%) = {ts_d:.1f} s")
    print(f"diferenca maxima continuo x discreto: {np.abs(v_c - v_d).max():.3f} km/h")
    print(f"subida de 5%: queda maxima com PI = {queda_c:.2f} km/h ; sem controle, v apos 15 s de subida = {v_ab[t >= T_SUBIDA + 15][0]:.1f} km/h")

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 6.5), sharex=True, height_ratios=[3, 2])
    a1.plot(t, [ref_fn(x) * KMH for x in t], ":", lw=1.5, color=CINZA, label="Referência")
    a1.plot(t, v_ab, color=VERDE, label="Sem controle (acelerador fixo)")
    a1.plot(t, v_c, color=AZUL, label="PI contínuo")
    a1.plot(t, v_d, "--", color=LARANJA, label=f"PI discreto (Tustin, Ts = {Ts} s)")
    a1.axvline(T_SUBIDA, color="#bbbbbb", lw=1)
    a1.annotate("início da subida de 5%", (T_SUBIDA + 1, 107), color=CINZA)
    a1.set_ylabel("Velocidade (km/h)"); a1.set_ylim(55, 111)
    a1.set_title("Resposta ao degrau de 80 para 100 km/h e a uma subida de 5%", loc="left")
    a1.legend(loc="lower left")
    a2.plot(t, u_ab, color=VERDE); a2.plot(t, u_c, color=AZUL); a2.plot(t, u_d, "--", color=LARANJA)
    a2.axvline(T_SUBIDA, color="#bbbbbb", lw=1)
    a2.set_ylabel("Acelerador (%)"); a2.set_xlabel("Tempo (s)"); a2.set_ylim(0, 100)
    fig.tight_layout(); fig.savefig(os.path.join(PASTA, "fig2_degrau_e_subida.png")); plt.close(fig)

    # ---- Figura 3: efeito do periodo de amostragem -----------------------
    sem_subida = lambda t: 0.0
    T3 = 45.0
    t3, v_c3, _ = simular(T3, ref_fn, sem_subida, "continuo")
    fig, ax = plt.subplots(figsize=(8.5, 4.6))
    ax.plot(t3, v_c3, color=CINZA, lw=3, alpha=0.55, label="PI contínuo")
    print("=== EFEITO DE Ts ===")
    for Ts_i, cor, est in [(0.1, AZUL, "-"), (1.0, VERDE, "--"), (2.5, LARANJA, "-.")]:
        q_ts = tustin_pi(Kp, Ki, Ts_i)
        _, v_i, _ = simular(T3, ref_fn, sem_subida, "discreto", Ts=Ts_i)
        mp_i, ts_i = metricas(t3, v_i, 80, 100, T_DEGRAU)
        print(f"Ts = {Ts_i:>4} s : sobressinal = {mp_i:5.1f} %   ts(2%) = {ts_i:5.1f} s   "
              f"erro max. vs continuo = {np.abs(v_i - v_c3).max():.2f} km/h")
        ax.plot(t3, v_i, est, color=cor, label=f"Tustin, Ts = {Ts_i} s")
    ax.set_xlabel("Tempo (s)"); ax.set_ylabel("Velocidade (km/h)")
    ax.set_title("Efeito do período de amostragem na resposta ao degrau", loc="left")
    ax.legend(loc="lower right")
    fig.tight_layout(); fig.savefig(os.path.join(PASTA, "fig3_periodo_de_amostragem.png")); plt.close(fig)

    # ---- Figura 4: saturacao e anti-windup -------------------------------
    q_ts = (q0, q1)
    T4 = 80.0
    ref4 = lambda t: (120.0 if t >= T_DEGRAU else 60.0) / KMH
    u_ini = c * (60 / KMH) ** 2 / Kf
    u0_bkp = u0
    u0 = u_ini                       # equilibrio inicial em 60 km/h
    t4, v_aw, u_aw = simular(T4, ref4, sem_subida, "discreto", v_ini=60 / KMH, anti_windup=True)
    _, v_sw, u_sw = simular(T4, ref4, sem_subida, "discreto", v_ini=60 / KMH, anti_windup=False)
    u0 = u0_bkp
    mp_aw, _ = metricas(t4, v_aw, 60, 120, T_DEGRAU)
    mp_sw, _ = metricas(t4, v_sw, 60, 120, T_DEGRAU)
    print("=== SATURACAO (60 -> 120 km/h) ===")
    print(f"com anti-windup: sobressinal = {mp_aw:.1f} %   sem anti-windup: {mp_sw:.1f} %")
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.5, 6.2), sharex=True, height_ratios=[3, 2])
    a1.plot(t4, [ref4(x) * KMH for x in t4], ":", lw=1.5, color=CINZA, label="Referência")
    a1.plot(t4, v_sw, color=LARANJA, label="Sem anti-windup")
    a1.plot(t4, v_aw, color=AZUL, label="Com anti-windup")
    a1.set_ylabel("Velocidade (km/h)")
    a1.set_title("Degrau grande (60 para 120 km/h): acelerador satura em 100%", loc="left")
    a1.legend(loc="lower right")
    a2.plot(t4, u_sw, color=LARANJA); a2.plot(t4, u_aw, color=AZUL)
    a2.set_ylabel("Comando (%)  [< 0 = freio]"); a2.set_xlabel("Tempo (s)"); a2.set_ylim(-20, 105)
    fig.tight_layout(); fig.savefig(os.path.join(PASTA, "fig4_anti_windup.png")); plt.close(fig)
    print("Figuras salvas em", PASTA)
