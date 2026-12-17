#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// ---------------- OLED (Franzininho WiFi LAB01) ----------------
#define OLED_SDA 8
#define OLED_SCL 9
#define I2C_HZ   1000000UL   // 1 MHz = ~2x mais fps. Se a tela falhar/piscar, volte para 400000UL
Adafruit_SSD1306 display(128, 64, &Wire, -1, I2C_HZ, I2C_HZ);

// ============ ENCODER BLDC (3 fases, 6 passos por ciclo eletrico) ============
// Ligacao: fase U -> PIN_U ; fase V -> PIN_V ; fase W -> PIN_W ; COM -> PIN_COM (DAC)
// A media de U,V,W e o nivel comum (ruido); subtrai-la deixa so o sinal do motor.
// Cada fase vira 0/1 (comparada com 0 +- HISTERESE) e os 3 bits formam um "Hall virtual":
// a sequencia 101>100>110>010>011>001 da posicao e sentido, 6 passos por ciclo.
#define PIN_U        1
#define PIN_V        2
#define PIN_W        3
#define BIAS_DAC     1       // 1 = DAC no PIN_COM ; 0 = divisor externo
#define PIN_COM      17
#define DAC_COM      128

#define HISTERESE    15      // contagens do ADC
#define AMOSTRAS     16      // leituras por pino (menos = mais fps, mais ruido)
#define PERIODO_ENC  2       // ms entre leituras do encoder (menos = mais resposta, menos fps)
#define PASSOS_POR_CICLO 6.0f
#define INVERTER     false
#define DERIVA       0.001f

volatile long     g_passos = 0;
volatile float    g_ciclos = 0;
volatile int      g_u = 0, g_v = 0, g_w = 0, g_cm = 0;   // depuracao
volatile uint32_t g_iter = 0;                              // leituras do encoder (depuracao)
volatile bool     g_pronto = false;

static int lerADC(int pino) {
  long soma = 0;
  for (int i = 0; i < AMOSTRAS; i++) soma += analogRead(pino);
  return soma / AMOSTRAS;
}

static void tarefaEncoder(void *) {
  // calibracao com o motor parado
  float cm0 = 0, oU = 0, oV = 0, oW = 0;
  const int N = 100;
  for (int i = 0; i < N; i++) {
    float u = lerADC(PIN_U), v = lerADC(PIN_V), w = lerADC(PIN_W);
    float cm = (u + v + w) / 3.0f;
    cm0 += cm; oU += u - cm; oV += v - cm; oW += w - cm;
    vTaskDelay(2);
  }
  cm0 /= N; oU /= N; oV /= N; oW /= N;

  // codigo (U<<2|V<<1|W) -> posicao na sequencia 101,100,110,010,011,001 (-1 = invalido)
  static const int8_t IDX[8] = { -1, 5, 3, 4, 1, 0, 2, -1 };
  int bU = 0, bV = 0, bW = 0, ult = -1;
  long pos = 0;
  g_pronto = true;

  for (;;) {
    float u = lerADC(PIN_U), v = lerADC(PIN_V), w = lerADC(PIN_W);
    float cm = (u + v + w) / 3.0f;
    float eU = u - cm - oU, eV = v - cm - oV, eW = w - cm - oW;
    g_u = (int)eU; g_v = (int)eV; g_w = (int)eW; g_cm = (int)(cm - cm0);

    if (eU > HISTERESE) bU = 1; else if (eU < -HISTERESE) bU = 0;
    if (eV > HISTERESE) bV = 1; else if (eV < -HISTERESE) bV = 0;
    if (eW > HISTERESE) bW = 1; else if (eW < -HISTERESE) bW = 0;

    int idx = IDX[(bU << 2) | (bV << 1) | bW];
    if (idx >= 0 && idx != ult) {
      if (ult >= 0) {
        int d = (idx - ult + 6) % 6;
        if (d == 1) pos += 1; else if (d == 5) pos -= 1;       // passo normal
        else if (d == 2) pos += 2; else if (d == 4) pos -= 2;   // pulou um (giro rapido)
      }
      ult = idx;
    }

    oU += eU * DERIVA; oV += eV * DERIVA; oW += eW * DERIVA;

    g_passos = INVERTER ? -pos : pos;
    g_ciclos = g_passos / PASSOS_POR_CICLO;
    g_iter = g_iter + 1;
    vTaskDelay(PERIODO_ENC);
  }
}

static void iniciaEncoder() {
#if BIAS_DAC
  dacWrite(PIN_COM, DAC_COM);
  delay(200);
#endif
  analogReadResolution(12);
  xTaskCreate(tarefaEncoder, "enc", 4096, NULL, 2, NULL);   // prioridade maior que o loop()
}

// ============ ANIMACAO ============
// Mola criticamente amortecida (SmoothDamp): segue o alvo de forma suave e estavel,
// independente do fps. "tempo" = quanto demora, aprox., para chegar (menor = mais firme).
static float suaviza(float atual, float alvo, float &vel, float tempo, float dt) {
  float w = 2.0f / tempo;
  float x = w * dt;
  float ex = 1.0f / (1.0f + x + 0.48f * x * x + 0.235f * x * x * x);
  float delta = atual - alvo;
  float tmp = (vel + w * delta) * dt;
  vel = (vel - w * tmp) * ex;
  return alvo + (delta + tmp) * ex;
}

static float calcDt() {                  // segundos desde o ultimo quadro
  static uint32_t t0 = micros();
  uint32_t t = micros();
  float dt = (t - t0) * 1e-6f;
  t0 = t;
  if (dt > 0.05f) dt = 0.05f;
  if (dt < 0.0005f) dt = 0.0005f;
  return dt;
}

static void debugEncoder() {             // chamar 1x por quadro; imprime a cada 0,5 s
  static uint32_t t = 0, quadros = 0, itAnt = 0;
  quadros++;
  uint32_t agora = millis();
  if (agora - t >= 500) {
    float seg = (agora - t) / 1000.0f;
    uint32_t it = g_iter;
    Serial.printf("U=%4d V=%4d W=%4d comum=%4d passos=%ld | %.0f fps, encoder %.0f Hz\n",
                  g_u, g_v, g_w, g_cm, g_passos, quadros / seg, (it - itAnt) / seg);
    t = agora; quadros = 0; itAnt = it;
  }
}

static void iniciaOLEDeEncoder() {
  Serial.begin(115200);
  Wire.begin(OLED_SDA, OLED_SCL);
  Wire.setClock(I2C_HZ);
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) { for (;;) delay(1000); }
  display.clearDisplay();
  display.setTextColor(WHITE);
  display.setTextSize(1);
  display.setCursor(24, 22); display.print("Calibrando...");
  display.setCursor(7, 34);  display.print("(nao mexa no motor)");
  display.display();
  iniciaEncoder();
  while (!g_pronto) delay(10);
}
// ===================== fim do encoder =====================

/*  PROJETO 2 - Menu rolante (estilo iOS)
    A lista segue o giro de forma continua, com mola, e "imanta" no item mais
    proximo quando voce para. Botao 3 (IO5) seleciona.                      */

#define CICLOS_POR_ITEM  2.0f   // ciclos eletricos para andar um item
#define TEMPO_SUAVE      0.11f  // s: menor = mais firme, maior = mais "macio"
#define TEMPO_PARADO_MS  140    // parou de girar ha tanto tempo -> imanta no item
#define PIN_BTN          5      // botao 3 (ativo em LOW)
#define LINHA            20     // altura de cada linha (px)

const char *itens[] = {"Brilho", "Volume", "Wi-Fi", "Tema", "Sobre"};
const int N = sizeof(itens) / sizeof(itens[0]);

float base = 0, rolagem = 0, velR = 0;
long passosAnt = 0;
uint32_t ultMov = 0, msgAte = 0;
bool btnAntes = false;

void setup() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  iniciaOLEDeEncoder();
  base = g_ciclos;
  passosAnt = g_passos;
}

void loop() {
  float dt = calcDt();
  uint32_t agora = millis();

  long ps = g_passos;
  if (ps != passosAnt) { passosAnt = ps; ultMov = agora; }

  float c = g_ciclos;
  float x = (c - base) / CICLOS_POR_ITEM;                 // posicao continua, em "itens"
  if (x < 0)     { base = c; x = 0; }
  if (x > N - 1) { base = c - (N - 1) * CICLOS_POR_ITEM; x = N - 1; }

  float alvo = x;                                          // enquanto gira: segue o dedo
  if (agora - ultMov > TEMPO_PARADO_MS) alvo = roundf(x);  // parou: imanta no item mais proximo
  rolagem = suaviza(rolagem, alvo, velR, TEMPO_SUAVE, dt);
  int sel = (int)roundf(rolagem);
  if (sel < 0) sel = 0;
  if (sel > N - 1) sel = N - 1;

  bool btn = (digitalRead(PIN_BTN) == LOW);
  if (btn && !btnAntes) msgAte = agora + 900;
  btnAntes = btn;

  display.clearDisplay();
  display.setTextSize(2);
  for (int i = 0; i < N; i++) {
    float d = i - rolagem;
    int y = 22 + (int)roundf(d * LINHA);
    if (y < -LINHA || y > 64) continue;
    float ad = fabsf(d);
    int xt = 10 + (int)(5.0f * (ad > 2.0f ? 2.0f : ad));   // itens longe do centro recuam (efeito de roda)
    display.setCursor(xt, y + 2);
    display.print(itens[i]);
  }
  display.fillRect(4, 22, 112, LINHA, INVERSE);            // barra de selecao

  int th = 64 / N;                                         // barra de rolagem
  int ty = (int)roundf((rolagem / (N - 1)) * (64 - th));
  display.drawFastVLine(125, 0, 64, WHITE);
  display.fillRect(123, ty, 5, th, WHITE);

  if (agora < msgAte) {                                    // aviso ao apertar o botao
    display.fillRect(8, 20, 108, 26, BLACK);
    display.drawRect(8, 20, 108, 26, WHITE);
    display.setTextSize(1);
    display.setCursor(14, 24); display.print("Selecionado:");
    display.setCursor(14, 34); display.print(itens[sel]);
  }
  display.display();
  debugEncoder();
}
