/*
 * Tipos compartilhados do diagnostico cam_diag.
 *
 * Ficam num cabecalho proprio porque o preprocessador do Arduino insere
 * prototipos de funcao logo apos a ultima diretiva #include/#define do .ino.
 * Com os tipos em um cabecalho, eles ja estao definidos nesse ponto.
 */
#pragma once

#include <Arduino.h>
#include <driver/pulse_cnt.h>

// Contador de bordas por PCNT. O contador do hardware tem 16 bits e satura;
// a tarefa de leitura acumula as diferencas e corrige o reboteamento.
struct EdgeCounter {
  pcnt_unit_handle_t unit = nullptr;
  pcnt_channel_handle_t channel = nullptr;
  TaskHandle_t task = nullptr;
  volatile int32_t total = 0;
  int32_t last = 0;
  volatile bool wrapped = false;
  volatile bool running = false;
  int pin = -1;
};

// Contador de bordas por interrupcao de GPIO, com marcacao de tempo.
struct EdgeStat {
  volatile uint32_t count = 0;
  volatile int64_t lastUs = 0;
  volatile int64_t firstUs = 0;
  volatile int64_t minUs = 0;
  volatile int64_t maxUs = 0;
  volatile uint32_t sumUs = 0;
  volatile bool saturated = false;
};

// Estatisticas de uma campanha de leitura do SCCB.
struct SccbStats {
  int probe = -1;
  int reads = 0;
  int writes = 0;
  int transactions = 0;
  int writeOk = 0;
  int pidOk = 0;
  int verOk = 0;
  int consecutiveFails = 0;
  int maxConsecutiveFails = 0;
  bool aborted = false;
};

// Resultado de uma rodada da camera.
struct RoundResult {
  bool initOk = false;
  esp_err_t initErr = ESP_FAIL;
  uint32_t initMs = 0;
  int initAttempts = 0;
  int initFailures = 0;
  int pid = -1, ver = -1, midh = -1, midl = -1;
  int com7 = -1, com8 = -1, clkrc = -1, com2 = -1;
  int hsize = -1, vsize = -1, zmow = -1, zmoh = -1, qs = -1, ctrl3 = -1, imagemode = -1;
  int rbypass = -1, dspReset = -1, dvpSp = -1;
  int cfgOk = 0;
  int attempts = 0;
  int framesOk = 0;
  int64_t fbMs = 0;
  size_t bytes = 0;
  bool jpegOk = false;
  int32_t vsyncPcnt = -1, hrefPcnt = -1, pclkPcnt = -1;
  uint32_t vsyncIsr = 0, hrefIsr = 0;
  int64_t vsyncMinUs = 0, vsyncMaxUs = 0, vsyncAvgUs = 0;
  int64_t hrefMinUs = 0, hrefMaxUs = 0, hrefAvgUs = 0;
  bool vsyncSat = false, hrefSat = false;
  int vsyncLevel = -1, hrefLevel = -1, pclkLevel = -1;
  double xclkHz = -1.0;
  int32_t xclkEdges = -1;
};
