# Piloto automático de velocidade com controlador PI digital

Projeto da disciplina Controles II (Engenharia da Computação, UNIVASF).

Um controlador PI, projetado pelo lugar geométrico das raízes e discretizado pela
transformação de Tustin, mantém a velocidade de um carro em subidas e descidas.
O controlador roda em um **Arduino Uno físico** e o carro é **simulado no computador**
em Python (arranjo hardware-in-the-loop). Os dois se comunicam pelo cabo USB.

**Autores:** Hebert Henrique, Gabriel Menezes e Gabriel Rocha
**Professor:** Juracy Magalhães

## Vídeo de demonstração

▶️ [Assistir ao vídeo](video/demonstracao_piloto_automatico.mp4) (`video/demonstracao_piloto_automatico.mp4`)

## Estrutura

| Pasta | Conteúdo |
|---|---|
| `controlador_arduino/` | Código gravado no Arduino: controlador PI discreto (Tustin) |
| `controlador_arduino_IP/` | Variante opcional (estrutura I-P), que reduz a ultrapassagem |
| `simulador/` | `simulador_carro.py` (carro simulado com gráfico ao vivo) e `rodar_ensaios.py` (quatro ensaios automáticos) |
| `projeto/` | `projeto_piloto_automatico.py`: cálculo dos ganhos pelo lugar das raízes e gráficos de projeto |
| `docs/` | Relatório (PDF e Word) e apresentação |
| `video/` | Vídeo de demonstração do Arduino controlando o carro simulado |

## Como funciona

A cada 100 ms:

1. O computador envia ao Arduino a velocidade desejada e a velocidade atual (`M,ref,vel`).
2. O Arduino calcula o comando com a equação de diferenças
   `u[k] = u[k-1] + 11,678·e[k] − 11,433·e[k-1]` e responde (`U,u`).
3. O computador aplica o comando no modelo do carro e calcula a nova velocidade.

O comando vai de −100% (freio) a +100% (acelerador). Ganhos: Kp = 11,556 e Ki = 2,449.

## Como executar

Requisitos: Python 3 e a IDE do Arduino.

```
pip install -r requirements.txt
```

1. Abra `controlador_arduino/controlador_arduino.ino` na IDE do Arduino, selecione a
   placa (Arduino Uno) e a porta, e clique em Carregar.
2. Feche o Monitor Serial da IDE.
3. Descubra a porta da placa:

```
python -m serial.tools.list_ports -v
```

4. Simulação ao vivo, com gráfico (troque `COM8` pela sua porta):

```
cd simulador
python simulador_carro.py --porta COM8
```

5. Quatro ensaios automáticos (cerca de 3 min e meio):

```
python rodar_ensaios.py --porta COM8
```

Para testar sem a placa, use `--simulado` no lugar de `--porta COM8`.

## Resultados com o Arduino físico

| Ensaio | Resultado |
|---|---|
| Referência de 80 para 100 km/h | Pico de 103,9 km/h; comando final de 7,7% |
| Subida de 5% | Queda máxima de 2,86 km/h; comando final de 19,6% |
| Referência de 80 para 120 km/h | Pico de 124,2 km/h; comando final de 11,1% |
| Descida de 10% | Aumento máximo de 5,69 km/h; freio final de 24,3% |

Período real entre comandos: 100,0 ms em média. Os valores coincidem com os da
simulação. Os detalhes estão no relatório, em `docs/`.
