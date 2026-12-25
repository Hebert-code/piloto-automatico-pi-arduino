"""
Roda os quatro ensaios do relatorio com a placa ligada, sem precisar mexer em nada.

Deixe este arquivo na MESMA pasta do simulador_carro.py.

Com a placa (ESP32 ou Arduino):  python rodar_ensaios.py --porta COM5
Sem a placa (so para testar):    python rodar_ensaios.py --simulado

Cada ensaio parte de 80 km/h em pista plana, aplica UMA mudanca em t = 5 s e
termina em t = 50 s (500 amostras). Os quatro levam cerca de 3 min e meio.

Saida, na pasta atual:
  ensaio_E1.csv ... ensaio_E4.csv   mesmas colunas do simulador, mais intervalo_real_s
  resumo_ensaios.txt                resultados principais e o periodo real medido
"""
import argparse
import csv
import statistics
import sys
import time

import simulador_carro as sc

ENSAIOS = [  # (nome, descricao, referencia apos 5 s [km/h], inclinacao apos 5 s [%])
    ("E1", "Referencia de 80 para 100 km/h", 100.0, 0.0),
    ("E2", "Subida de 5%", 80.0, 5.0),
    ("E3", "Referencia de 80 para 120 km/h", 120.0, 0.0),
    ("E4", "Descida de 10%", 80.0, -10.0),
]
T_MUDANCA, T_FIM = 5.0, 50.0


def roda(ligacao, ref_final, incl_final):
    """Executa um ensaio. Devolve (dados, intervalos reais entre comandos)."""
    ensaio = sc.Ensaio(ligacao)          # envia S (reinicia o controlador) e a 1a medicao
    intervalos, ultimo = [], None
    inicio = time.monotonic()
    while ensaio.t < T_FIM - 1e-9:
        if ensaio.t >= T_MUDANCA - 1e-9:
            ensaio.ref, ensaio.incl = ref_final, incl_final
        if ensaio.atualiza():
            agora = time.monotonic()
            intervalos.append(agora - ultimo if ultimo is not None else float("nan"))
            ultimo = agora
        else:
            time.sleep(0.001)
        if time.monotonic() - inicio > 3 * T_FIM:
            raise RuntimeError("a placa parou de responder (confira o cabo e o codigo carregado)")
    return ensaio.dados, intervalos


def resumo(nome, dados, intervalos, ref_final, incl_final):
    depois = [d for d in dados if d[0] > T_MUDANCA]
    vel = [d[2] for d in depois]
    validos = [x for x in intervalos if x == x]
    linhas = []
    if ref_final != 80.0:
        pico = max(vel)
        linhas.append(f"velocidade maxima {pico:.1f} km/h, ultrapassagem {(pico - ref_final) / (ref_final - 80.0) * 100:.1f}%")
    else:
        desvio = max(vel, key=lambda v: abs(v - 80.0)) - 80.0
        linhas.append(f"maior desvio {desvio:+.2f} km/h")
    linhas.append(f"comando final {dados[-1][3]:.1f}%, erro final {abs(dados[-1][1] - dados[-1][2]):.4f} km/h")
    linhas.append(f"periodo real entre comandos: media {statistics.mean(validos) * 1000:.1f} ms, "
                  f"minimo {min(validos) * 1000:.1f} ms, maximo {max(validos) * 1000:.1f} ms")
    return f"{nome}: " + "; ".join(linhas)


def main():
    ap = argparse.ArgumentParser(description="Roda os ensaios E1 a E4 do relatorio")
    ap.add_argument("--porta", help="porta serial da placa, por exemplo COM5")
    ap.add_argument("--simulado", action="store_true", help="sem placa: controlador imitado em Python")
    args = ap.parse_args()
    if not args.porta and not args.simulado:
        ap.error("informe --porta COMx (placa) ou --simulado (sem placa)")

    if args.simulado:
        ligacao, modo = sc.ArduinoSimulado(), "SIMULADO (sem placa)"
    else:
        try:
            ligacao = sc.LigacaoSerial(args.porta)
        except Exception as erro:
            sys.exit(f"Nao foi possivel abrir a porta {args.porta}: {erro}")
        modo = f"PLACA FISICA em {args.porta}"

    texto = [f"Ensaios do piloto automatico - controlador: {modo}"]
    try:
        for nome, descricao, ref_final, incl_final in ENSAIOS:
            print(f"{nome}: {descricao} ... ", end="", flush=True)
            dados, intervalos = roda(ligacao, ref_final, incl_final)
            with open(f"ensaio_{nome}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["tempo_s", "referencia_kmh", "velocidade_kmh", "comando_pct", "inclinacao_pct", "intervalo_real_s"])
                for linha, dt in zip(dados, intervalos):
                    w.writerow([f"{linha[0]:.1f}", *linha[1:], "" if dt != dt else f"{dt:.4f}"])
            texto.append(resumo(nome, dados, intervalos, ref_final, incl_final))
            print("ok")
    finally:
        ligacao.fecha()

    with open("resumo_ensaios.txt", "w", encoding="utf-8") as f:
        f.write("\n".join(texto) + "\n")
    print("\n" + "\n".join(texto))
    print("\nArquivos salvos: ensaio_E1.csv a ensaio_E4.csv e resumo_ensaios.txt")


if __name__ == "__main__":
    main()
