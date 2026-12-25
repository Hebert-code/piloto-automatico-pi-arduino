/*
  Piloto automatico de velocidade - Arduino FISICO como controlador
  (hardware-in-the-loop: o carro e simulado no computador, em Python)

  O Arduino executa SOMENTE o controlador PI discretizado por Tustin.
  A cada 100 ms, se chegou uma medicao nova, calcula o comando e o envia.

  Ligacao: apenas o cabo USB. Nenhum componente externo e necessario.
  O LED da placa (pino 13) acende quando o comando esta saturado.

  Protocolo serial (115200 baud, uma mensagem por linha):
    PC -> Arduino   S,<u0>          reinicia o controlador com comando inicial u0 [%]
    PC -> Arduino   M,<ref>,<vel>   referencia e velocidade medida [km/h]
    Arduino -> PC   U,<u>           comando calculado [%] (negativo = freio)
*/

// ---------- Controlador (projeto no dominio continuo) ----------
const float KP = 11.556;   // [%/(m/s)]
const float KI = 2.449;    // [%/(m/s.s)]
const float TS = 0.1;      // periodo de amostragem [s]

// ---------- Tustin: u[k] = u[k-1] + Q0*e[k] + Q1*e[k-1] ----------
const float Q0 = KP + KI * TS / 2.0;   //  11.678
const float Q1 = KI * TS / 2.0 - KP;   // -11.434

const float U_MIN = -100.0, U_MAX = 100.0;
const unsigned long TS_MS = 100;
const int PINO_LED = 13;

float u_ant = 0.0;          // u[k-1]
float e_ant = 0.0;          // e[k-1]
float ref_kmh = 0.0;        // ultima referencia recebida
float vel_kmh = 0.0;        // ultima velocidade recebida
bool medicao_nova = false;  // chegou medicao desde o ultimo calculo?
unsigned long proximo = 0;

char linha[40];
int n_linha = 0;

// interpreta uma linha completa recebida do computador
void trataLinha() {
  if (linha[0] == 'S' && linha[1] == ',') {          // reinicio
    u_ant = atof(linha + 2);
    e_ant = 0.0;
    medicao_nova = false;
    proximo = millis();
  } else if (linha[0] == 'M' && linha[1] == ',') {   // medicao
    char *virgula = strchr(linha + 2, ',');
    if (virgula != NULL) {
      ref_kmh = atof(linha + 2);
      vel_kmh = atof(virgula + 1);
      medicao_nova = true;
    }
  }
}

// le os caracteres disponiveis na serial, sem travar o programa
void leSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\n') {
      linha[n_linha] = '\0';
      trataLinha();
      n_linha = 0;
    } else if (c != '\r' && n_linha < 39) {
      linha[n_linha++] = c;
    }
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PINO_LED, OUTPUT);
  proximo = millis();
}

void loop() {
  leSerial();

  if ((long)(millis() - proximo) < 0) return;   // ainda nao e o instante de amostragem
  if (!medicao_nova) return;                    // sem medicao nova, espera
  proximo = millis() + TS_MS;
  medicao_nova = false;

  // Controlador PI discreto (Tustin)
  float e = (ref_kmh - vel_kmh) / 3.6;          // erro em m/s
  float u = u_ant + Q0 * e + Q1 * e_ant;
  bool saturou = false;
  if (u > U_MAX) { u = U_MAX; saturou = true; }
  if (u < U_MIN) { u = U_MIN; saturou = true; }
  u_ant = u;                                    // guarda o valor saturado (anti-windup)
  e_ant = e;

  digitalWrite(PINO_LED, saturou ? HIGH : LOW);
  Serial.print("U,");
  Serial.println(u, 3);
}
