/*
 * cam_diag - diagnostico isolado da ESP32-CAM (AI-Thinker) com OV2640.
 *
 * Sem Wi-Fi, sem HTTP, sem UART: apenas a camera e a instrumentacao.
 *
 * Saida: linhas "D ..." (eventos), "F ..." (quadro) e "S ..." (resumo de rodada).
 * O script de host firmware/esp32cam/scripts/cam-diag.ps1 faz o parse das linhas "S".
 *
 * Ordem das fases (importa: a fase 6 usa os pinos do SCCB e porem vem no fim):
 *   0 - identidade do chip, da placa e do sensor
 *   1 - validacao do metodo de medicao (controle positivo e piso de ruido)
 *   2 - matriz do SCCB com o driver da camera (porta I2C 1)
 *   3 - ciclagem do XCLK (intermitencia do caminho relogio -> sensor)
 *   4 - matriz de rodadas da camera (relogio x formato x forca de drive)
 *   5 - caracterizacao de sinal com pull-up (nivel DC e bordas)
 *   6 - contraprova do SCCB com o Wire do Arduino (porta I2C 0)
 */

#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>

#include <esp_camera.h>
#include <esp_arduino_version.h>
#include <esp_log.h>
#include <esp_mac.h>
#include <esp_system.h>
#include <esp_timer.h>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <driver/pulse_cnt.h>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "cam_diag_types.h"

// O driver da camera e distribuido como biblioteca pre-compilada. Estes simbolos
// sao exportados por libespressif__esp32-camera.a e permitem medir o SCCB com
// o mesmo controlador usado pelo driver (porta I2C 1, 100 kHz) e configurar o
// XCLK exatamente como o driver faz.
extern "C" {
int SCCB_Init(int pin_sda, int pin_scl);
int SCCB_Deinit(void);
int SCCB_Probe(uint8_t slv_addr);
uint8_t SCCB_Read(uint8_t slv_addr, uint8_t reg);
int SCCB_Write(uint8_t slv_addr, uint8_t reg, uint8_t data);
esp_err_t camera_enable_out_clock(const camera_config_t *config);
void camera_disable_out_clock(void);
}

#ifndef DIAG_SCCB_READS
#define DIAG_SCCB_READS 40
#endif
#ifndef DIAG_FB_ATTEMPTS
#define DIAG_FB_ATTEMPTS 2
#endif
#ifndef DIAG_ONLY_ROUND
#define DIAG_ONLY_ROUND (-1)
#endif

// Pinagem AI-Thinker ESP32-CAM (mesma de firmware/esp32cam/include/camera_pins.h).
static const int PIN_PWDN = 32;
static const int PIN_XCLK = 0;
static const int PIN_SDA = 26;
static const int PIN_SCL = 27;
static const int PIN_D0 = 5, PIN_D1 = 18, PIN_D2 = 19, PIN_D3 = 21;
static const int PIN_D4 = 36, PIN_D5 = 39, PIN_D6 = 34, PIN_D7 = 35;
static const int PIN_VSYNC = 25, PIN_HREF = 23, PIN_PCLK = 22;

// GPIOs livres usados so como controle positivo do metodo de medicao.
// GPIO14 e GPIO20 nao tem ligacao com a camera. GPIO32 e o PWDN da camera:
// so e excitado na fase 1, antes de qualquer inicializacao do driver.
static const int PIN_CTRL_A = 14;
static const int PIN_CTRL_B = 20;
static const int PIN_CTRL_C = 32;

static const uint8_t SENSOR_ADDR = 0x30;  // OV2640: 0x60 >> 1

// Registros do OV2640 (valores de sensors/private_include/ov2640_regs.h).
static const uint8_t REG_COM2 = 0x09;
static const uint8_t REG_COM8 = 0x13;
static const uint8_t REG_CLKRC = 0x11;
static const uint8_t REG_COM7 = 0x12;
static const uint8_t REG_PID = 0x0A;
static const uint8_t REG_VER = 0x0B;
static const uint8_t REG_MIDH = 0x1C;
static const uint8_t REG_MIDL = 0x1D;
// Banco 1 (DSP).
static const uint8_t REG_QS = 0x44;
static const uint8_t REG_HSIZE = 0x51;
static const uint8_t REG_VSIZE = 0x52;
static const uint8_t REG_ZMOW = 0x5A;
static const uint8_t REG_ZMOH = 0x5B;
static const uint8_t REG_CTRL3 = 0x87;
static const uint8_t REG_IMAGE_MODE = 0xDA;
static const uint8_t REG_R_BYPASS = 0x05;
static const uint8_t REG_RESET = 0xE0;
static const uint8_t REG_R_DVP_SP = 0xD3;
static const uint8_t REG_YAVG = 0x2F;  // luminancia media: muda se o nucleo de imagem roda

// Bancos de registro do OV2640. Em sensors/private_include/ov2640_regs.h:
// "DSP register bank FF=0x00" e "Sensor register bank FF=0x01", com o enum
// ov2640_bank_t { BANK_DSP, BANK_SENSOR, BANK_MAX }. O get_reg do driver usa
// (reg >> 8) & 0x01 como indice de banco, logo sensor = 1 e DSP = 0.
static const uint8_t BANK_DSP_IDX = 0;
static const uint8_t BANK_SENSOR_IDX = 1;

// --------------------------------------------------------------------------
// Instrumentacao de bordas
// --------------------------------------------------------------------------

static const int PCNT_LIMIT = 32767;
static const int32_t PCNT_SPAN = 65536;

static void IRAM_ATTR pcntPollTask(void *arg) {
  EdgeCounter *c = (EdgeCounter *)arg;
  while (c->running) {
    int value = 0;
    if (pcnt_unit_get_count(c->unit, &value) == ESP_OK) {
      int32_t delta = value - c->last;
      if (delta < 0) {
        delta += PCNT_SPAN;
        c->wrapped = true;
      }
      c->last = value;
      c->total += delta;
    }
    delayMicroseconds(500);
  }
  c->task = nullptr;
  vTaskDelete(nullptr);
}

// Contagem por interrupcao de GPIO: caminho independente do PCNT, com
// marcacao de tempo. Usado em VSYNC (mesma aresta que o driver usa) e HREF.
static const uint32_t ISR_MAX_EDGES = 200000;

static void IRAM_ATTR edgeIsr(void *arg) {
  EdgeStat *s = (EdgeStat *)arg;
  int64_t now = esp_timer_get_time();
  int64_t delta = now - s->lastUs;
  s->lastUs = now;
  if (s->firstUs == 0) s->firstUs = now;
  if (delta > 0) {
    if (s->minUs == 0 || delta < s->minUs) s->minUs = delta;
    if (delta > s->maxUs) s->maxUs = delta;
    s->sumUs += (uint32_t)delta;
    s->count++;
  }
  if (s->count > ISR_MAX_EDGES) s->saturated = true;
}

// ---------------------------------------------------------------------------
// Utilidades
// ---------------------------------------------------------------------------

static const char *resetReasonName(esp_reset_reason_t reason) {
  switch (reason) {
    case ESP_RST_POWERON: return "POWERON";
    case ESP_RST_EXT: return "EXT";
    case ESP_RST_SW: return "SW";
    case ESP_RST_PANIC: return "PANIC";
    case ESP_RST_INT_WDT: return "INT_WDT";
    case ESP_RST_TASK_WDT: return "TASK_WDT";
    case ESP_RST_WDT: return "WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_SDIO: return "SDIO";
    default: return "UNKNOWN";
  }
}

static camera_config_t makeConfig(uint32_t clock, pixformat_t format,
                                 framesize_t size, int fbCount) {
  camera_config_t c = {};
  c.pin_pwdn = PIN_PWDN;
  c.pin_reset = -1;
  c.pin_xclk = PIN_XCLK;
  c.pin_sccb_sda = PIN_SDA;
  c.pin_sccb_scl = PIN_SCL;
  c.pin_d0 = PIN_D0; c.pin_d1 = PIN_D1; c.pin_d2 = PIN_D2; c.pin_d3 = PIN_D3;
  c.pin_d4 = PIN_D4; c.pin_d5 = PIN_D5; c.pin_d6 = PIN_D6; c.pin_d7 = PIN_D7;
  c.pin_vsync = PIN_VSYNC; c.pin_href = PIN_HREF; c.pin_pclk = PIN_PCLK;
  c.xclk_freq_hz = clock;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = format;
  c.frame_size = size;
  c.jpeg_quality = 15;
  c.fb_count = fbCount;
  // No ESP32 original o driver ignora fb_location (cam_hal.c fixa psram_mode
  // em false fora de S2/S3/S31). O campo fica aqui so para documentar.
  c.fb_location = CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  return c;
}

static const char *formatName(pixformat_t f) {
  switch (f) {
    case PIXFORMAT_JPEG: return "jpeg";
    case PIXFORMAT_YUV422: return "yuv422";
    case PIXFORMAT_RGB565: return "rgb565";
    case PIXFORMAT_GRAYSCALE: return "gray";
    default: return "other";
  }
}

static const char *sizeName(framesize_t s) {
  switch (s) {
    case FRAMESIZE_QQVGA: return "qqvga";
    case FRAMESIZE_QCIF: return "qcif";
    case FRAMESIZE_QVGA: return "qvga";
    case FRAMESIZE_CIF: return "cif";
    default: return "other";
  }
}

static bool startCounter(EdgeCounter *c, int pin, bool loopback) {
  c->pin = pin;
  c->total = 0;
  c->last = 0;
  c->wrapped = false;
  pcnt_unit_config_t uc = {};
  uc.high_limit = PCNT_LIMIT;
  uc.low_limit = -PCNT_LIMIT;
  if (pcnt_new_unit(&uc, &c->unit) != ESP_OK) return false;
  pcnt_chan_config_t cc = {};
  cc.edge_gpio_num = pin;
  cc.level_gpio_num = -1;
  cc.flags.io_loop_back = loopback;
  if (pcnt_new_channel(c->unit, &cc, &c->channel) != ESP_OK) {
    pcnt_del_unit(c->unit);
    c->unit = nullptr;
    return false;
  }
  // pcnt_new_channel liga um pull-up no pino. O driver deixa PCLK, HREF e
  // VSYNC flutuantes; um pull-up nesses pinos muda o interface da camera.
  // Restaura a configuracao do driver logo apos criar o canal.
  gpio_set_pull_mode((gpio_num_t)pin, GPIO_FLOATING);
  if (pcnt_channel_set_edge_action(c->channel, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                   PCNT_CHANNEL_EDGE_ACTION_HOLD) != ESP_OK) {
    pcnt_del_channel(c->channel);
    pcnt_del_unit(c->unit);
    c->channel = nullptr;
    c->unit = nullptr;
    return false;
  }
  if (pcnt_unit_enable(c->unit) != ESP_OK) return false;
  if (pcnt_unit_start(c->unit) != ESP_OK) return false;
  c->running = true;
  if (xTaskCreatePinnedToCore(pcntPollTask, "pcnt_poll", 3072, c, 1, &c->task, 1) != pdPASS) {
    c->running = false;
    return false;
  }
  return true;
}

static int32_t stopCounter(EdgeCounter *c) {
  if (!c->unit) return -1;
  c->running = false;
  if (c->task) {
    for (int i = 0; i < 50 && c->task; ++i) delay(10);
  }
  pcnt_unit_stop(c->unit);
  pcnt_unit_disable(c->unit);
  pcnt_del_channel(c->channel);
  pcnt_del_unit(c->unit);
  c->channel = nullptr;
  c->unit = nullptr;
  // pcnt_del_channel deixa pull-down no pino; restaura o estado do driver.
  gpio_set_pull_mode((gpio_num_t)c->pin, GPIO_FLOATING);
  return c->total;
}

// ---------------------------------------------------------------------------
// Fase 0 - identidade
// ---------------------------------------------------------------------------

static void phaseIdentity() {
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_WIFI_STA);
  Serial.printf(
      "D id chip=%s rev=%u cores=%u flash=%lu psram=%lu freeheap=%lu reset=%s "
      "mac=%02X:%02X:%02X:%02X:%02X:%02X\n",
      ESP.getChipModel(), (unsigned)ESP.getChipRevision(), (unsigned)ESP.getChipCores(),
      (unsigned long)ESP.getFlashChipSize(), (unsigned long)ESP.getPsramSize(),
      (unsigned long)ESP.getFreeHeap(), resetReasonName(esp_reset_reason()),
      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  Serial.printf("D id arduino=%s fqbn=%s sdk=%s\n", ESP_ARDUINO_VERSION_STR,
                ARDUINO_FQBN, ESP.getSdkVersion());
  Serial.printf(
      "S phase=0 chip=%s rev=%u flash=%lu psram=%lu reset=%s ok=1\n",
      ESP.getChipModel(), (unsigned)ESP.getChipRevision(),
      (unsigned long)ESP.getFlashChipSize(), (unsigned long)ESP.getPsramSize(),
      resetReasonName(esp_reset_reason()));
}

// ---------------------------------------------------------------------------
// Fase 1 - validacao do metodo de medicao
// ---------------------------------------------------------------------------

// Controle positivo: injeta uma onda quadrada conhecida num GPIO livre e
// mede com exatamente o mesmo codigo usado nos sinais da camera. Se a
// frequencia medida nao bater com a programada, o metodo esta errado.
static bool measureKnownSignal(int pin, uint32_t freq, uint8_t resolution,
                               uint32_t duty, uint32_t windowMs, bool useIsr,
                               int32_t *edgesPcnt, int32_t *edgesIsr) {
  *edgesPcnt = -1;
  *edgesIsr = -1;
  if (!ledcAttachChannel(pin, freq, resolution, 0)) return false;
  ledcWrite(pin, duty);

  EdgeCounter counter;
  EdgeStat stat;
  bool pcntOk = startCounter(&counter, pin, false);
  bool isrOk = false;
  if (useIsr) {
    gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_POSEDGE);
    gpio_isr_handler_add((gpio_num_t)pin, edgeIsr, &stat);
    isrOk = true;
  }
  uint32_t t0 = millis();
  while (millis() - t0 < windowMs) delay(5);
  int32_t total = pcntOk ? stopCounter(&counter) : -1;
  if (isrOk) {
    gpio_isr_handler_remove((gpio_num_t)pin);
    gpio_set_intr_type((gpio_num_t)pin, GPIO_INTR_DISABLE);
  }
  ledcDetach(pin);
  *edgesPcnt = total;
  *edgesIsr = isrOk ? (int32_t)stat.count : -1;
  return pcntOk;
}

// Mede a frequencia real do XCLK com a configuracao do driver. A leitura usa o
// PCNT em modo direto (sem io_loop_back), que foi validado pelos controles
// positivos de 1 kHz.
static double measureDriverXclk(uint32_t clockHz, int32_t *edgesOut) {
  camera_config_t cfg = makeConfig(clockHz, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  esp_err_t res = camera_enable_out_clock(&cfg);
  EdgeCounter counter;
  bool started = startCounter(&counter, PIN_XCLK, false);
  uint32_t t0 = millis();
  while (millis() - t0 < 200) delay(5);
  int32_t edges = started ? stopCounter(&counter) : -1;
  camera_disable_out_clock();
  if (edgesOut) *edgesOut = edges;
  if (res != ESP_OK) return -1.0;
  return edges > 0 ? (double)edges * 5.0 : -1.0;
}

static void phaseMethodValidation() {
  // 1a - GPIO14: valida o caminho de contagem (PCNT) e o de interrupcao.
  int32_t pcntEdges = -1, isrEdges = -1;
  bool ok = measureKnownSignal(PIN_CTRL_A, 1000, 8, 128, 1000, true, &pcntEdges, &isrEdges);
  double pcntHz = pcntEdges > 0 ? (double)pcntEdges : -1.0;
  double isrHz = isrEdges > 0 ? (double)isrEdges : -1.0;
  Serial.printf(
      "D ctrl gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f isr_edges=%d isr_hz=%.1f ok=%d\n",
      PIN_CTRL_A, pcntEdges, pcntHz, isrEdges, isrHz, ok ? 1 : 0);
  Serial.printf(
      "S phase=1a gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f isr_edges=%d isr_hz=%.1f ok=%d\n",
      PIN_CTRL_A, pcntEdges, pcntHz, isrEdges, isrHz, ok ? 1 : 0);

  // 1b - GPIO20: mesmo bloco de 8 pinos do PCLK (22) e do HREF (23).
  pcntEdges = -1; isrEdges = -1;
  ok = measureKnownSignal(PIN_CTRL_B, 1000, 8, 128, 500, false, &pcntEdges, &isrEdges);
  pcntHz = pcntEdges > 0 ? (double)pcntEdges * 2.0 : -1.0;
  Serial.printf("D ctrl gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f ok=%d\n",
                PIN_CTRL_B, pcntEdges, pcntHz, ok ? 1 : 0);
  Serial.printf("S phase=1b gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f ok=%d\n",
                PIN_CTRL_B, pcntEdges, pcntHz, ok ? 1 : 0);

  // 1c - GPIO32 (PWDN da camera): mesmo bloco de 8 pinos do VSYNC (25).
  // Roda antes de qualquer inicializacao do driver e por tempo curto.
  pcntEdges = -1; isrEdges = -1;
  ok = measureKnownSignal(PIN_CTRL_C, 1000, 8, 128, 300, false, &pcntEdges, &isrEdges);
  pcntHz = pcntEdges > 0 ? (double)pcntEdges * 3.0 : -1.0;
  Serial.printf("D ctrl gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f ok=%d\n",
                PIN_CTRL_C, pcntEdges, pcntHz, ok ? 1 : 0);
  Serial.printf("S phase=1c gpio=%d expect_hz=1000 pcnt_edges=%d pcnt_hz=%.1f ok=%d\n",
                PIN_CTRL_C, pcntEdges, pcntHz, ok ? 1 : 0);

  // 1d - XCLK no GPIO0: mede a frequencia real do relogio que vai para a
  // camera com a configuracao de producao do driver.
  // A medicao e feita duas vezes: com e sem io_loop_back, para verificar se o
  // loopback do PCNT altera a contagem.
  camera_config_t xclkCfg = makeConfig(20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  esp_err_t xclkRes = camera_enable_out_clock(&xclkCfg);
  uint32_t reported = ledcReadFreq(PIN_XCLK);
  int32_t edgesLoop = -1, edgesDirect = -1;
  {
    EdgeCounter counter;
    bool started = startCounter(&counter, PIN_XCLK, true);
    uint32_t t0 = millis();
    while (millis() - t0 < 200) delay(5);
    edgesLoop = started ? stopCounter(&counter) : -1;
  }
  {
    EdgeCounter counter;
    bool started = startCounter(&counter, PIN_XCLK, false);
    uint32_t t0 = millis();
    while (millis() - t0 < 200) delay(5);
    edgesDirect = started ? stopCounter(&counter) : -1;
  }
  camera_disable_out_clock();
  double hzLoop = edgesLoop > 0 ? (double)edgesLoop * 5.0 : -1.0;
  double hzDirect = edgesDirect > 0 ? (double)edgesDirect * 5.0 : -1.0;
  Serial.printf(
      "D ctrl xclk source=driver expect_hz=20000000 reported_hz=%lu loopback_edges=%d "
      "loopback_hz=%.0f direct_edges=%d direct_hz=%.0f setup=%d\n",
      (unsigned long)reported, edgesLoop, hzLoop, edgesDirect, hzDirect, (int)xclkRes);
  Serial.printf("S phase=1d xclk_reported_hz=%lu xclk_loopback_hz=%.0f xclk_direct_hz=%.0f ok=1\n",
                (unsigned long)reported, hzLoop, hzDirect);

  // 1f - depois de usar a API de LEDC do Arduino, o driver continua gerando a
  // mesma frequencia de XCLK? A API do Arduino escolhe a fonte de relogio do
  // LEDC (XTAL) e pode deixar o timer do driver em outra base de calculo.
  int32_t edgesAfter = -1;
  double hzAfter = measureDriverXclk(20000000, &edgesAfter);
  Serial.printf(
      "D ctrl xclk_after_arduino_ledc expect_hz=20000000 edges=%d hz=%.0f\n", edgesAfter, hzAfter);
  Serial.printf("S phase=1f xclk_after_arduino_ledc_hz=%.0f edges=%d ok=1\n", hzAfter, edgesAfter);

  // 1e - piso de ruido: com a camera ociosa e sem pull-up, quantas bordas os
  // pinos de sincronismo produzem sozinhos? E a referencia para dizer se o que
  // aparece durante a captura e sinal ou ruido.
  EdgeCounter v, h, p;
  bool vOk = startCounter(&v, PIN_VSYNC, false);
  bool hOk = startCounter(&h, PIN_HREF, false);
  bool pOk = startCounter(&p, PIN_PCLK, false);
  uint32_t t0 = millis();
  while (millis() - t0 < 300) delay(5);
  int32_t vEdges = vOk ? stopCounter(&v) : -1;
  int32_t hEdges = hOk ? stopCounter(&h) : -1;
  int32_t pEdges = pOk ? stopCounter(&p) : -1;
  Serial.printf(
      "D noise vsync=%d href=%d pclk=%d window_ms=300 vsync_lvl=%d href_lvl=%d pclk_lvl=%d\n",
      vEdges, hEdges, pEdges, digitalRead(PIN_VSYNC),
      digitalRead(PIN_HREF), digitalRead(PIN_PCLK));
  Serial.printf("S phase=1e noise_vsync=%d noise_href=%d noise_pclk=%d ok=1\n",
                vEdges, hEdges, pEdges);
}

// ---------------------------------------------------------------------------
// Fase 2 - matriz do SCCB com o driver
// ---------------------------------------------------------------------------

// Mede a taxa de falha por transacao do SCCB. Cada iteracao repete exatamente
// o par write+read que o driver usa para ler a identificacao do OV2640.
static SccbStats sccbMeasure(int reads, int abortAfter) {
  SccbStats st;
  int iterations = 0;
  for (int i = 0; i < reads; ++i) {
    if (st.probe < 0) {
      st.probe = SCCB_Probe(SENSOR_ADDR);
      if (st.probe != 0) break;  // sem dispositivo instalado: leituras nao valeriam
    }
    int w = SCCB_Write(SENSOR_ADDR, 0xFF, 0x01);  // banco 1 (identificacao)
    st.writes++;
    if (w == 0) st.writeOk++;
    uint8_t pid = SCCB_Read(SENSOR_ADDR, REG_PID);
    uint8_t ver = SCCB_Read(SENSOR_ADDR, REG_VER);
    st.reads += 2;
    iterations++;
    bool good = (w == 0) && (pid == 0x26) && (ver == 0x42);
    if (pid == 0x26) st.pidOk++;
    if (ver == 0x42) st.verOk++;
    if (good) {
      st.consecutiveFails = 0;
    } else {
      st.consecutiveFails++;
      if (st.consecutiveFails > st.maxConsecutiveFails) st.maxConsecutiveFails = st.consecutiveFails;
      if (st.consecutiveFails >= abortAfter) {
        st.aborted = true;
        break;
      }
    }
    delay(2);
  }
  st.transactions = iterations;
  return st;
}

static void sccbPhase(const char *tag, bool xclkOn, uint32_t xclkHz, bool powerDown) {
  // PWDN e ativo em nivel alto (o driver faz 1 -> 0 para ligar a camera).
  pinMode(PIN_PWDN, OUTPUT);
  digitalWrite(PIN_PWDN, powerDown ? HIGH : LOW);
  delay(50);
  camera_config_t xclkCfg = makeConfig(xclkHz, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  if (xclkOn) {
    camera_enable_out_clock(&xclkCfg);
    delay(20);
  }
  int initRes = SCCB_Init(PIN_SDA, PIN_SCL);
  SccbStats st = sccbMeasure(DIAG_SCCB_READS, 5);
  int fails = st.transactions - st.pidOk;
  Serial.printf(
      "D sccb tag=%s pwdn=%d xclk=%d xclk_hz=%lu init=%d probe=%d transactions=%d writes=%d "
      "write_ok=%d reads=%d pid_ok=%d ver_ok=%d fails=%d max_consec_fails=%d aborted=%d\n",
      tag, powerDown ? 1 : 0, xclkOn ? 1 : 0, (unsigned long)(xclkOn ? xclkHz : 0),
      initRes, st.probe, st.transactions, st.writes, st.writeOk, st.reads, st.pidOk, st.verOk, fails,
      st.maxConsecutiveFails, st.aborted ? 1 : 0);
  Serial.printf(
      "S phase=2 tag=%s pwdn=%d xclk=%d xclk_hz=%lu probe=%d transactions=%d write_ok=%d reads=%d "
      "pid_ok=%d ver_ok=%d fails=%d aborted=%d ok=1\n",
      tag, powerDown ? 1 : 0, xclkOn ? 1 : 0, (unsigned long)(xclkOn ? xclkHz : 0),
      st.probe, st.transactions, st.writeOk, st.reads, st.pidOk, st.verOk, fails,
      st.aborted ? 1 : 0);
  SCCB_Deinit();
  if (xclkOn) {
    camera_disable_out_clock();
    delay(10);
  }
}

// ---------------------------------------------------------------------------
// Fase 3 - ciclagem do XCLK
// ---------------------------------------------------------------------------

// Com o XCLK ligado o OV2640 responde no SCCB; sem XCLK ele nao responde
// (ver fase 2). Clicar o XCLK N vezes mede a estabilidade do caminho
// relogio -> sensor -> SCCB, que e o mesmo caminho que o driver usa.
static void phaseXclkCycling(int cycles) {
  pinMode(PIN_PWDN, OUTPUT);
  digitalWrite(PIN_PWDN, LOW);
  delay(50);
  camera_config_t xclkCfg = makeConfig(20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  // O probe precisa do XCLK: sem ele o OV2640 nao responde (ver fase 2).
  camera_enable_out_clock(&xclkCfg);
  delay(20);
  SCCB_Init(PIN_SDA, PIN_SCL);
  int probe = SCCB_Probe(SENSOR_ADDR);
  int ok = 0, fail = 0;
  for (int i = 0; i < cycles && probe == 0; ++i) {
    camera_enable_out_clock(&xclkCfg);
    delay(3);
    int w = SCCB_Write(SENSOR_ADDR, 0xFF, 0x01);
    uint8_t pid = SCCB_Read(SENSOR_ADDR, REG_PID);
    if (w == 0 && pid == 0x26) ++ok; else ++fail;
    camera_disable_out_clock();
    delay(3);
  }
  Serial.printf("D cycle cycles=%d probe=%d ok=%d fail=%d\n", cycles, probe, ok, fail);
  Serial.printf("S phase=3 cycles=%d probe=%d ok=%d fail=%d ok=1\n", cycles, probe, ok, fail);
  SCCB_Deinit();
  camera_disable_out_clock();
  delay(10);
}

// ---------------------------------------------------------------------------
// Fase 4 - rodadas da camera
// ---------------------------------------------------------------------------

static int readSensorReg(sensor_t *sensor, uint8_t bank, uint8_t reg) {
  if (!sensor) return -1;
  return sensor->get_reg(sensor, (int)((bank << 8) | reg), 0xFF);
}

static void runRound(int roundIndex, uint32_t clock, pixformat_t format,
                     framesize_t size, int driveCap, bool colorBar, bool dspBypass) {
  RoundResult r;
  Serial.printf("D round=%d begin clock=%lu fmt=%s size=%s drive=%d colorbar=%d bypass=%d\n", roundIndex,
                (unsigned long)clock, formatName(format), sizeName(size), driveCap,
                colorBar ? 1 : 0, dspBypass ? 1 : 0);

  camera_config_t cfg = makeConfig(clock, format, size, 1);
  if (driveCap > 0) {
    gpio_set_drive_capability((gpio_num_t)PIN_XCLK, (gpio_drive_cap_t)driveCap);
  }
  // O driver falha esporadicamente com timeout de escrita no SCCB. A rodada
  // tenta de novo para nao perder a medicao por causa dessa intermitencia.
  esp_err_t err = ESP_FAIL;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    uint32_t t0 = millis();
    err = esp_camera_init(&cfg);
    r.initMs = millis() - t0;
    r.initAttempts++;
    Serial.printf("D round=%d init attempt=%d result=%s ms=%lu heap=%lu\n", roundIndex, attempt,
                  esp_err_to_name(err), (unsigned long)r.initMs,
                  (unsigned long)ESP.getFreeHeap());
    if (err == ESP_OK) break;
    r.initFailures++;
    esp_camera_deinit();
    delay(250);
  }
  r.initErr = err;
  r.initOk = (err == ESP_OK);

  sensor_t *sensor = esp_camera_sensor_get();
  if (sensor) {
    r.pid = sensor->id.PID;
    r.ver = sensor->id.VER;
    r.midh = sensor->id.MIDH;
    r.midl = sensor->id.MIDL;
    // Releitura dos registros que o driver gravou. Os valores esperados vem
    // de sensors/private_include/ov2640_settings.h e de set_window() em
    // sensors/ov2640.c (max/4 e size/4).
    r.com7 = readSensorReg(sensor, BANK_SENSOR_IDX, REG_COM7);
    r.com8 = readSensorReg(sensor, BANK_SENSOR_IDX, REG_COM8);
    r.clkrc = readSensorReg(sensor, BANK_SENSOR_IDX, REG_CLKRC);
    r.com2 = readSensorReg(sensor, BANK_SENSOR_IDX, REG_COM2);
    r.hsize = readSensorReg(sensor, BANK_DSP_IDX, REG_HSIZE);
    r.vsize = readSensorReg(sensor, BANK_DSP_IDX, REG_VSIZE);
    r.zmow = readSensorReg(sensor, BANK_DSP_IDX, REG_ZMOW);
    r.zmoh = readSensorReg(sensor, BANK_DSP_IDX, REG_ZMOH);
    r.qs = readSensorReg(sensor, BANK_DSP_IDX, REG_QS);
    r.ctrl3 = readSensorReg(sensor, BANK_DSP_IDX, REG_CTRL3);
    r.imagemode = readSensorReg(sensor, BANK_DSP_IDX, REG_IMAGE_MODE);
    // Registros que ligam a saida de video do OV2640.
    r.rbypass = readSensorReg(sensor, BANK_DSP_IDX, REG_R_BYPASS);
    r.dspReset = readSensorReg(sensor, BANK_DSP_IDX, REG_RESET);
    r.dvpSp = readSensorReg(sensor, BANK_DSP_IDX, REG_R_DVP_SP);
    r.cfgOk = (r.pid == 0x26 && r.ver == 0x42 && r.zmow > 0 && r.zmoh > 0) ? 1 : 0;
    Serial.printf(
        "D round=%d sensor pid=0x%02X ver=0x%02X mid=0x%02X/0x%02X cfg com7=0x%02X com8=0x%02X "
        "clkrc=0x%02X com2=0x%02X hsize=0x%02X vsize=0x%02X zmow=0x%02X zmoh=0x%02X qs=0x%02X "
        "ctrl3=0x%02X image_mode=0x%02X r_bypass=0x%02X dsp_reset=0x%02X dvp_sp=0x%02X ok=%d\n",
        roundIndex, r.pid, r.ver, r.midh, r.midl, r.com7, r.com8, r.clkrc, r.com2,
        r.hsize, r.vsize, r.zmow, r.zmoh, r.qs, r.ctrl3, r.imagemode, r.rbypass, r.dspReset,
        r.dvpSp, r.cfgOk);
  } else {
    Serial.printf("D round=%d sensor none\n", roundIndex);
  }

  if (r.initOk) {
    // Frequencia real do XCLK com a configuracao de producao do driver.
    {
      EdgeCounter xclk;
      bool started = startCounter(&xclk, PIN_XCLK, false);
      uint32_t tx = millis();
      while (millis() - tx < 200) delay(5);
      r.xclkEdges = started ? stopCounter(&xclk) : -1;
      r.xclkHz = r.xclkEdges > 0 ? (double)r.xclkEdges * 5.0 : -1.0;
      Serial.printf("D round=%d xclk edges=%d hz=%.0f\n", roundIndex, r.xclkEdges, r.xclkHz);
    }
    if (dspBypass && sensor) {
      // Bypass do DSP: a saida analogica do sensor vai direto para os pinos
      // DVP. Se ainda assim nao houver VSYNC/HREF/PCLK, o caminho de saida do
      // modulo esta morto; se houver, o problema esta na configuracao JPEG.
      int res = sensor->set_reg(sensor, (int)((BANK_DSP_IDX << 8) | REG_R_BYPASS), 0xFF, 0x01);
      Serial.printf("D round=%d dsp_bypass set=%d r_bypass=0x%02X\n", roundIndex, res,
                    readSensorReg(sensor, BANK_DSP_IDX, REG_R_BYPASS));
      delay(300);
    }
    if (colorBar && sensor) {
      // Teste de barra de cores: o OV2640 passa a emitir um padrao interno. Se
      // ainda assim nao houver VSYNC, o nucleo de imagem nao esta produzindo.
      int cb = sensor->set_colorbar(sensor, 1);
      Serial.printf("D round=%d colorbar set=%d com7=0x%02X\n", roundIndex, cb,
                    readSensorReg(sensor, BANK_SENSOR_IDX, REG_COM7));
      delay(200);
    }

    // Instrumentacao durante a tentativa de captura. Os contadores do PCNT e as
    // interrupcoes de GPIO sao instalados antes da chamada e lidos depois, de
    // modo que nenhum pulso relevante escape da janela.
    EdgeCounter v, h, p;
    EdgeStat vStat, hStat;
    bool vOk = startCounter(&v, PIN_VSYNC, false);
    bool hOk = startCounter(&h, PIN_HREF, false);
    bool pOk = startCounter(&p, PIN_PCLK, false);
    // VSYNC mantem a aresta de descida que o driver usa (o driver trata o
    // OV2640 com vsync_invert = true). HREF recebe aresta dupla porque o
    // driver nao usa esse pino como fonte de interrupcao.
    gpio_isr_handler_add((gpio_num_t)PIN_VSYNC, edgeIsr, &vStat);
    gpio_set_intr_type((gpio_num_t)PIN_HREF, GPIO_INTR_ANYEDGE);
    gpio_isr_handler_add((gpio_num_t)PIN_HREF, edgeIsr, &hStat);

    for (int attempt = 1; attempt <= DIAG_FB_ATTEMPTS; ++attempt) {
      uint32_t start = millis();
      // YAVG e a luminancia media do OV2640: so muda se o nucleo de imagem
      // estiver produzindo quadros.
      int yavgBefore = sensor ? readSensorReg(sensor, BANK_SENSOR_IDX, REG_YAVG) : -1;
      camera_fb_t *fb = esp_camera_fb_get();
      int yavgAfter = sensor ? readSensorReg(sensor, BANK_SENSOR_IDX, REG_YAVG) : -1;
      int64_t elapsed = (int64_t)(millis() - start);
      r.attempts++;
      r.fbMs += elapsed;
      size_t len = fb ? fb->len : 0;
      bool jpeg = false;
      if (fb && fb->len >= 4) {
        jpeg = fb->buf[0] == 0xFF && fb->buf[1] == 0xD8 &&
               fb->buf[fb->len - 2] == 0xFF && fb->buf[fb->len - 1] == 0xD9;
      }
      Serial.printf(
          "F round=%d attempt=%d ms=%lld bytes=%u jpeg=%d width=%u height=%u format=%d "
          "yavg_before=%d yavg_after=%d\n",
          roundIndex, attempt, (long long)elapsed, (unsigned)len, jpeg ? 1 : 0,
          fb ? fb->width : 0, fb ? fb->height : 0, fb ? (int)fb->format : -1,
          yavgBefore, yavgAfter);
      if (fb) {
        r.bytes = len;
        if (jpeg) {
          r.jpegOk = true;
          r.framesOk++;
          // Envia o JPEG para o host: marcador, tamanho e bytes crus.
          Serial.printf("JDG1 %u %u %u\n", (unsigned)len, fb->width, fb->height);
          Serial.write(fb->buf, len);
          Serial.print("\nJDG1_END\n");
        }
        esp_camera_fb_return(fb);
      }
    }

    gpio_isr_handler_remove((gpio_num_t)PIN_VSYNC);
    gpio_isr_handler_remove((gpio_num_t)PIN_HREF);
    gpio_set_intr_type((gpio_num_t)PIN_HREF, GPIO_INTR_DISABLE);

    r.vsyncPcnt = vOk ? stopCounter(&v) : -1;
    r.hrefPcnt = hOk ? stopCounter(&h) : -1;
    r.pclkPcnt = pOk ? stopCounter(&p) : -1;
    r.vsyncIsr = vStat.count;
    r.hrefIsr = hStat.count;
    r.vsyncMinUs = vStat.minUs; r.vsyncMaxUs = vStat.maxUs;
    r.vsyncAvgUs = vStat.count ? (int64_t)vStat.sumUs / vStat.count : 0;
    r.hrefMinUs = hStat.minUs; r.hrefMaxUs = hStat.maxUs;
    r.hrefAvgUs = hStat.count ? (int64_t)hStat.sumUs / hStat.count : 0;
    r.vsyncSat = vStat.saturated; r.hrefSat = hStat.saturated;
    r.vsyncLevel = digitalRead(PIN_VSYNC);
    r.hrefLevel = digitalRead(PIN_HREF);
    r.pclkLevel = digitalRead(PIN_PCLK);

    Serial.printf(
        "D round=%d edges vsync_pcnt=%d vsync_isr=%u vsync_min_us=%lld vsync_max_us=%lld "
        "vsync_avg_us=%lld href_pcnt=%d href_isr=%u href_min_us=%lld href_max_us=%lld href_avg_us=%lld "
        "pclk_pcnt=%d lvl_vsync=%d lvl_href=%d lvl_pclk=%d sat=%d/%d\n",
        roundIndex, r.vsyncPcnt, r.vsyncIsr, (long long)r.vsyncMinUs,
        (long long)r.vsyncMaxUs, (long long)r.vsyncAvgUs, r.hrefPcnt, r.hrefIsr,
        (long long)r.hrefMinUs, (long long)r.hrefMaxUs, (long long)r.hrefAvgUs,
        r.pclkPcnt, r.vsyncLevel, r.hrefLevel, r.pclkLevel, r.vsyncSat ? 1 : 0,
        r.hrefSat ? 1 : 0);

    esp_camera_deinit();
  } else {
    esp_camera_deinit();
  }

  Serial.printf(
      "S round=%d clock=%lu fmt=%s size=%s drive=%d init=%s init_err=%d init_ms=%lu sensor_ok=%d "
      "pid=0x%02X ver=0x%02X cfg_ok=%d com8=0x%02X clkrc=0x%02X hsize=0x%02X vsize=0x%02X "
      "zmow=0x%02X zmoh=0x%02X qs=0x%02X ctrl3=0x%02X image_mode=0x%02X attempts=%d fb_ms=%lld "
      "bytes=%u frames_ok=%d jpeg_ok=%d vsync_pcnt=%d vsync_isr=%u vsync_min_us=%lld "
      "vsync_avg_us=%lld href_pcnt=%d href_isr=%u href_min_us=%lld href_avg_us=%lld "
      "pclk_pcnt=%d lvl_vsync=%d lvl_href=%d lvl_pclk=%d xclk_hz=%.0f init_attempts=%d init_failures=%d psram=%lu\n",
      roundIndex, (unsigned long)clock, formatName(format), sizeName(size), driveCap,
      esp_err_to_name(r.initErr), (int)r.initErr, (unsigned long)r.initMs,
      sensor ? 1 : 0, r.pid, r.ver, r.cfgOk, r.com8, r.clkrc, r.hsize, r.vsize,
      r.zmow, r.zmoh, r.qs, r.ctrl3, r.imagemode, r.attempts, (long long)r.fbMs,
      (unsigned)r.bytes, r.framesOk, r.jpegOk ? 1 : 0, r.vsyncPcnt, r.vsyncIsr,
      (long long)r.vsyncMinUs, (long long)r.vsyncAvgUs, r.hrefPcnt, r.hrefIsr,
      (long long)r.hrefMinUs, (long long)r.hrefAvgUs, r.pclkPcnt, r.vsyncLevel,
      r.hrefLevel, r.pclkLevel, r.xclkHz, r.initAttempts, r.initFailures, (unsigned long)ESP.getPsramSize());
}

// ---------------------------------------------------------------------------
// Fase 5 - caracterizacao de sinal com pull-up
// ---------------------------------------------------------------------------

static void phaseSignalLevels(uint32_t clock) {
  camera_config_t cfg = makeConfig(clock, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  esp_err_t err = esp_camera_init(&cfg);
  Serial.printf("D signal init=%s\n", esp_err_to_name(err));
  if (err != ESP_OK) {
    esp_camera_deinit();
    return;
  }
  // Com pull-up, um pino desconectado le alto de forma deterministica; um pino
  // que o sensor mantem em nivel baixo le baixo. Isso separa "linha solta"
  // de "sensor presente e ocioso".
  gpio_set_pull_mode((gpio_num_t)PIN_VSYNC, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)PIN_HREF, GPIO_PULLUP_ONLY);
  gpio_set_pull_mode((gpio_num_t)PIN_PCLK, GPIO_PULLUP_ONLY);
  delay(200);
  int vLvl = digitalRead(PIN_VSYNC);
  int hLvl = digitalRead(PIN_HREF);
  int pLvl = digitalRead(PIN_PCLK);

  EdgeCounter v, h, p;
  bool vOk = startCounter(&v, PIN_VSYNC, false);
  bool hOk = startCounter(&h, PIN_HREF, false);
  bool pOk = startCounter(&p, PIN_PCLK, false);
  EdgeStat vStat, hStat;
  gpio_isr_handler_add((gpio_num_t)PIN_VSYNC, edgeIsr, &vStat);
  gpio_set_intr_type((gpio_num_t)PIN_HREF, GPIO_INTR_ANYEDGE);
  gpio_isr_handler_add((gpio_num_t)PIN_HREF, edgeIsr, &hStat);
  uint32_t t0 = millis();
  while (millis() - t0 < 500) delay(5);
  gpio_isr_handler_remove((gpio_num_t)PIN_VSYNC);
  gpio_isr_handler_remove((gpio_num_t)PIN_HREF);
  int32_t vEdges = vOk ? stopCounter(&v) : -1;
  int32_t hEdges = hOk ? stopCounter(&h) : -1;
  int32_t pEdges = pOk ? stopCounter(&p) : -1;
  Serial.printf(
      "D signal pullup lvl_vsync=%d lvl_href=%d lvl_pclk=%d edges_vsync=%d edges_href=%d "
      "edges_pclk=%d vsync_isr=%u vsync_avg_us=%lld href_isr=%u href_avg_us=%lld\n",
      vLvl, hLvl, pLvl, vEdges, hEdges, pEdges, vStat.count,
      (long long)(vStat.count ? (int64_t)vStat.sumUs / vStat.count : 0), hStat.count,
      (long long)(hStat.count ? (int64_t)hStat.sumUs / hStat.count : 0));
  Serial.printf(
      "S phase=5 clock=%lu pullup_lvl_vsync=%d pullup_lvl_href=%d pullup_lvl_pclk=%d "
      "pullup_vsync=%d pullup_href=%d pullup_pclk=%d pullup_vsync_isr=%u pullup_href_isr=%u ok=1\n",
      (unsigned long)clock, vLvl, hLvl, pLvl, vEdges, hEdges, pEdges, vStat.count,
      hStat.count);
  esp_camera_deinit();
}

// ---------------------------------------------------------------------------
// Fase 6 - contraprova do SCCB com o Wire do Arduino (porta I2C 0)
// ---------------------------------------------------------------------------

static void wirePhase(uint32_t xclkHz) {
  pinMode(PIN_PWDN, OUTPUT);
  digitalWrite(PIN_PWDN, LOW);
  delay(50);
  camera_config_t xclkCfg = makeConfig(xclkHz, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 1);
  camera_enable_out_clock(&xclkCfg);
  delay(20);
  bool begun = Wire.begin(PIN_SDA, PIN_SCL, 100000);
  Wire.setTimeOut(50);
  int ackProbe = -1, reads = 0, pidOk = 0, verOk = 0;
  uint8_t lastPid = 0, lastVer = 0;
  for (int i = 0; i < DIAG_SCCB_READS; ++i) {
    Wire.beginTransmission(SENSOR_ADDR);
    ackProbe = Wire.endTransmission(true);
    if (ackProbe != 0) break;
    Wire.beginTransmission(SENSOR_ADDR);
    Wire.write(0xFF);
    Wire.write(0x01);
    int w = Wire.endTransmission(true);
    if (w != 0) break;
    if (Wire.requestFrom(SENSOR_ADDR, (uint8_t)1) != 1) break;
    uint8_t pid = Wire.read();
    lastPid = pid;
    if (pid == 0x26) ++pidOk;
    if (Wire.requestFrom(SENSOR_ADDR, (uint8_t)1) != 1) break;
    uint8_t ver = Wire.read();
    lastVer = ver;
    if (ver == 0x42) ++verOk;
    ++reads;
    delay(2);
  }
  Serial.printf(
      "D wire port=0 xclk_hz=%lu begun=%d ack=%d reads=%d pid_ok=%d ver_ok=%d last_pid=0x%02X last_ver=0x%02X\n",
      (unsigned long)xclkHz, begun ? 1 : 0, ackProbe, reads, pidOk, verOk, lastPid, lastVer);
  Serial.printf("S phase=6 port=0 xclk_hz=%lu ack=%d reads=%d pid_ok=%d ver_ok=%d ok=1\n",
                (unsigned long)xclkHz, ackProbe, reads, pidOk, verOk);
  Wire.end();
  camera_disable_out_clock();
  delay(10);
}

// ---------------------------------------------------------------------------
// Fase 4b - integridade da configuracao do sensor
// ---------------------------------------------------------------------------

// O driver grava a configuracao do OV2640 a 100 kHz e so confere o codigo de
// retorno das escritas. Se o barramento corromper o dado mas ainda devolver
// ACK, o sensor fica com uma configuracao invalida e nunca transmite. Este
// teste rele os mesmos registros muitas vezes, primeiro a 100 kHz (velocidade
// do driver) e depois a 10 kHz no mesmo barramento e com os mesmos pinos.
struct RegCheck {
  const char *name;
  uint8_t bank;
  uint8_t reg;
  int expect;
};

static int readRegViaDevice(i2c_master_dev_handle_t dev, uint8_t bank, uint8_t reg) {
  uint8_t bankTx[2] = {0xFF, bank};
  uint8_t rx[1] = {0};
  if (i2c_master_transmit(dev, bankTx, 2, 200) != ESP_OK) return -1;
  uint8_t regTx[1] = {reg};
  if (i2c_master_transmit_receive(dev, regTx, 1, rx, 1, 200) != ESP_OK) return -1;
  return rx[0];
}

static void phaseConfigIntegrity(uint32_t clock, framesize_t size, int samples) {
  camera_config_t cfg = makeConfig(clock, PIXFORMAT_JPEG, size, 1);
  esp_err_t err = esp_camera_init(&cfg);
  Serial.printf("D cfginit result=%s\n", esp_err_to_name(err));
  if (err != ESP_OK) {
    esp_camera_deinit();
    return;
  }
  sensor_t *sensor = esp_camera_sensor_get();

  // Valores esperados: ov2640_settings.h (COM8/COM2) e set_window() em
  // sensors/ov2640.c, que divide a janela e o tamanho por 4.
  uint16_t w = (size == FRAMESIZE_QQVGA) ? 160 : 320;
  uint16_t h = (size == FRAMESIZE_QQVGA) ? 120 : 240;
  RegCheck checks[] = {
      {"COM8", BANK_SENSOR_IDX, REG_COM8, 0xE5},
      {"COM2", BANK_SENSOR_IDX, REG_COM2, 0x02},
      {"CLKRC", BANK_SENSOR_IDX, REG_CLKRC, 0x00},
      {"HSIZE", BANK_DSP_IDX, REG_HSIZE, 0x64},
      {"VSIZE", BANK_DSP_IDX, REG_VSIZE, 0x4A},
      {"ZMOW", BANK_DSP_IDX, REG_ZMOW, (int)((w / 4) & 0xFF)},
      {"ZMOH", BANK_DSP_IDX, REG_ZMOH, (int)((h / 4) & 0xFF)},
      {"QS", BANK_DSP_IDX, REG_QS, 15},
      {"CTRL3", BANK_DSP_IDX, REG_CTRL3, 0x40},
      {"IMAGE_MODE", BANK_DSP_IDX, REG_IMAGE_MODE, 0x12},
  };
  const int checkCount = sizeof(checks) / sizeof(checks[0]);

  // 100 kHz: caminho do driver.
  for (int c = 0; c < checkCount; ++c) {
    int match = 0, other = 0, zero = 0, errs = 0;
    int lastOther = -1;
    for (int i = 0; i < samples; ++i) {
      int v = readSensorReg(sensor, checks[c].bank, checks[c].reg);
      if (v < 0) { ++errs; continue; }
      if (v == checks[c].expect) ++match;
      else if (v == 0) ++zero;
      else { ++other; lastOther = v; }
    }
    Serial.printf(
        "D cfg100 reg=%s expect=0x%02X match=%d zero=%d other=%d last_other=0x%02X errs=%d\n",
        checks[c].name, checks[c].expect, match, zero, other,
        lastOther < 0 ? 0 : lastOther, errs);
    Serial.printf(
        "S phase=4b speed=100000 reg=%s expect=0x%02X match=%d zero=%d other=%d errs=%d ok=1\n",
        checks[c].name, checks[c].expect, match, zero, other, errs);
  }

  // 10 kHz: mesmo barramento, mesma conexao, velocidade menor.
  i2c_master_bus_handle_t bus = nullptr;
  esp_err_t busRes = i2c_master_get_bus_handle(1, &bus);
  i2c_master_dev_handle_t slow = nullptr;
  bool slowOk = false;
  if (busRes == ESP_OK) {
    i2c_device_config_t devCfg = {};
    devCfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    devCfg.device_address = SENSOR_ADDR;
    devCfg.scl_speed_hz = 10000;
    slowOk = (i2c_master_bus_add_device(bus, &devCfg, &slow) == ESP_OK);
  }
  Serial.printf("D cfg10 bus=%d device=%d\n", (int)busRes, slowOk ? 1 : 0);
  if (slowOk) {
    for (int c = 0; c < checkCount; ++c) {
      int match = 0, other = 0, zero = 0, errs = 0;
      int lastOther = -1;
      for (int i = 0; i < samples; ++i) {
        int v = readRegViaDevice(slow, checks[c].bank, checks[c].reg);
        if (v < 0) { ++errs; continue; }
        if (v == checks[c].expect) ++match;
        else if (v == 0) ++zero;
        else { ++other; lastOther = v; }
      }
      Serial.printf(
          "D cfg10 reg=%s expect=0x%02X match=%d zero=%d other=%d last_other=0x%02X errs=%d\n",
          checks[c].name, checks[c].expect, match, zero, other,
          lastOther < 0 ? 0 : lastOther, errs);
      Serial.printf(
          "S phase=4b speed=10000 reg=%s expect=0x%02X match=%d zero=%d other=%d errs=%d ok=1\n",
          checks[c].name, checks[c].expect, match, zero, other, errs);
    }
    i2c_master_bus_rm_device(slow);
  }
  esp_camera_deinit();
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(1500);
  WiFi.mode(WIFI_OFF);
  esp_log_level_set("*", ESP_LOG_VERBOSE);

  Serial.println("DIAG_BEGIN");
  phaseIdentity();

  // O driver da camera instala o servico de interrupcao do GPIO. Instalar o
  // mesmo servico antes, com as mesmas flags, evita a mensagem de erro e nao
  // muda o comportamento do driver.
  gpio_install_isr_service(ESP_INTR_FLAG_LOWMED | ESP_INTR_FLAG_IRAM);

  // ---------------------------------------------------------------------
  // Ordem importante: as rodadas da camera rodam ANTES de qualquer uso da
  // API de LEDC do Arduino. A API do Arduino escolhe a fonte de relogio do
  // LEDC (XTAL) e reconfigura o timer; se ela rodar antes, o driver pode
  // calcular o divisor do XCLK sobre outra base e gerar o dobro do relogio
  // pedido. A fase 1f mede o XCLK de novo depois da API do Arduino para
  // tornar essa contaminacao visivel.
  // ---------------------------------------------------------------------
  {
    int32_t edgesBefore = -1;
    double hzBefore = measureDriverXclk(20000000, &edgesBefore);
    Serial.printf("D ctrl xclk_before_arduino_ledc expect_hz=20000000 edges=%d hz=%.0f\n",
                  edgesBefore, hzBefore);
    Serial.printf("S phase=0b xclk_before_arduino_ledc_hz=%.0f edges=%d ok=1\n",
                  hzBefore, edgesBefore);
  }

  struct RoundSpec {
    uint32_t clock;
    pixformat_t format;
    framesize_t size;
    int driveCap;
    bool colorBar;
    bool dspBypass;
  };
  const RoundSpec rounds[] = {
      {20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 0, false, false},
      {20000000, PIXFORMAT_JPEG, FRAMESIZE_QQVGA, 0, false, false},
      {16000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 0, false, false},
      {10000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 0, false, false},
      {20000000, PIXFORMAT_YUV422, FRAMESIZE_QQVGA, 0, false, false},
      {10000000, PIXFORMAT_YUV422, FRAMESIZE_QQVGA, 0, false, false},
      {20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 3, false, false},
      {20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 0, true, false},
      {20000000, PIXFORMAT_JPEG, FRAMESIZE_QVGA, 0, false, true},
  };
  const int roundCount = sizeof(rounds) / sizeof(rounds[0]);
  for (int i = 0; i < roundCount; ++i) {
    if (DIAG_ONLY_ROUND >= 0 && i != DIAG_ONLY_ROUND) continue;
    runRound(i, rounds[i].clock, rounds[i].format, rounds[i].size, rounds[i].driveCap,
             rounds[i].colorBar, rounds[i].dspBypass);
  }

  phaseSignalLevels(20000000);

  // Integridade da configuracao gravada pelo driver, a 100 kHz e a 10 kHz.
  phaseConfigIntegrity(20000000, FRAMESIZE_QVGA, 30);

  // Controle do PWDN: com o sensor em power-down o SCCB nao pode responder.
  // As combinacoes separam "falha de barramento" de "falta de XCLK".
  sccbPhase("pwdn_hi_xclk_off", false, 0, true);
  sccbPhase("pwdn_lo_xclk_off", false, 0, false);
  sccbPhase("pwdn_lo_xclk_20m", true, 20000000, false);
  sccbPhase("pwdn_lo_xclk_16m", true, 16000000, false);
  sccbPhase("pwdn_lo_xclk_12m", true, 12000000, false);
  sccbPhase("pwdn_lo_xclk_10m", true, 10000000, false);
  sccbPhase("pwdn_lo_xclk_07m", true, 7000000, false);
  sccbPhase("pwdn_lo_xclk_05m", true, 5000000, false);
  sccbPhase("pwdn_lo_xclk_02m", true, 2000000, false);

  phaseXclkCycling(30);

  // A instrumentacao com a API de LEDC do Arduino vem por ultimo, para nao
  // contaminar a configuracao de producao do driver.
  phaseMethodValidation();

  // Por ultimo: o Wire reconfigura os pinos 26/27 para a porta I2C 0 e pode
  // deixar o barramento SCCB em estado inutilizavel para o driver.
  wirePhase(20000000);

  Serial.println("DIAG_END");
}

void loop() { delay(1000); }
