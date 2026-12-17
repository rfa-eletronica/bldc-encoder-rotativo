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

/*  PROJETO 1 - Volume em meia lua (0 a 100%)
    Gire o motor: a barra acompanha com uma mola suave e um "botao" na ponta.
    Botao 3 (IO5) zera.                                                    */

#define CICLOS_0_100  6.0f   // ciclos eletricos para ir de 0% a 100%
#define TEMPO_SUAVE   0.09f  // s: menor = mais firme, maior = mais "macio"
#define PIN_BTN       5      // botao 3 (ativo em LOW)

float base = 0, mostrado = 0, vel = 0;

static void arco(int cx, int cy, int r0, int r1, float aIni, float aFim) {   // graus: 180 = esquerda, 0 = direita
  for (float a = aIni; a >= aFim; a -= 0.75f) {
    float c = cosf(a * DEG_TO_RAD), s = sinf(a * DEG_TO_RAD);
    display.drawLine(cx + r0 * c, cy - r0 * s, cx + r1 * c, cy - r1 * s, WHITE);
  }
}

static void desenha(float x) {
  const int cx = 64, cy = 54;
  display.clearDisplay();

  for (int a = 0; a <= 180; a += 3) {                     // contorno pontilhado
    float r = a * DEG_TO_RAD;
    display.drawPixel(cx + 48 * cosf(r), cy - 48 * sinf(r), WHITE);
  }
  for (int i = 0; i <= 10; i++) {                         // marcas a cada 10%
    float r = (180 - i * 18) * DEG_TO_RAD;
    int t = (i % 5 == 0) ? 54 : 51;
    display.drawLine(cx + 48 * cosf(r), cy - 48 * sinf(r), cx + t * cosf(r), cy - t * sinf(r), WHITE);
  }

  float ang = 180.0f - 180.0f * x;
  if (x > 0.003f) arco(cx, cy, 34, 44, 180.0f, ang);      // barra preenchida

  float r = ang * DEG_TO_RAD;                             // "botao" na ponta (com um respiro em volta)
  int tx = cx + 39 * cosf(r), ty = cy - 39 * sinf(r);
  display.fillCircle(tx, ty, 6, BLACK);
  display.fillCircle(tx, ty, 4, WHITE);

  char txt[8];
  snprintf(txt, sizeof(txt), "%d%%", (int)(x * 100 + 0.5f));
  int16_t x1, y1; uint16_t w, h;
  display.setTextSize(2);
  display.getTextBounds(txt, 0, 0, &x1, &y1, &w, &h);
  display.setCursor(cx - w / 2, cy - 24);
  display.print(txt);

  display.setTextSize(1);
  display.setCursor(22, 56);  display.print("0");
  display.setCursor(94, 56);  display.print("100");
  display.display();
}

void setup() {
  pinMode(PIN_BTN, INPUT_PULLUP);
  iniciaOLEDeEncoder();
  base = g_ciclos;
}

void loop() {
  float dt = calcDt();
  float c = g_ciclos;
  if (digitalRead(PIN_BTN) == LOW) base = c;              // zera

  float x = (c - base) / CICLOS_0_100;
  if (x < 0) { base = c; x = 0; }                         // batente em 0%
  if (x > 1) { base = c - CICLOS_0_100; x = 1; }          // batente em 100%

  mostrado = suaviza(mostrado, x, vel, TEMPO_SUAVE, dt);
  if (mostrado < 0) mostrado = 0;
  if (mostrado > 1) mostrado = 1;
  desenha(mostrado);
  debugEncoder();
}
