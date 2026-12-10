// ============================================================
// LEVITA — ESP32  (versão com download por Wi-Fi)
// Hall GPIO32 | PWM GPIO25
// PWM: 5 kHz / 10 bits | PID: aproximadamente 1 kHz
// Gravação: RAM -> flash (LittleFS) -> download pelo navegador
// ============================================================

#include <Arduino.h>
#include <esp_arduino_version.h>
#include <LittleFS.h>
#include <WiFi.h>
#include <WebServer.h>

// ======================= PINOS ===============================

constexpr uint8_t ANA_PIN = 32;   // ADC1 (funciona normalmente com Wi-Fi ligado)
constexpr uint8_t PWM_PIN = 25;

// ======================== PWM ================================

constexpr uint8_t PWM_CH = 0;
constexpr uint32_t PWM_FREQ = 5000;
constexpr uint8_t PWM_RES = 10;

constexpr int MAX_PWM = 1023;
constexpr bool PWM_INVERTED = true;

// =================== AJUSTES INICIAIS =========================

float setpoint = 600.0f;

float Kp = 5.5f;
float Ki = 0.5f;
float Kd = 0.05f;

float PWM_BIAS = 810.0f;

constexpr float I_TERM_MAX = 100.0f;

// Compensação da interferência eletromagnética no Hall
constexpr float HALL_COMP_FULL_PWM = 4.0f;

// ======================== TEMPO ==============================

constexpr uint32_t PID_PERIOD_US = 1000;
constexpr uint32_t START_DELAY_MS = 1000;
constexpr uint32_t LOG_PERIOD_MS = 20; // Log do Serial Plotter

// ======================= FILTROS =============================

constexpr float HALL_ALPHA = 0.40f;
constexpr float DERIV_TAU_S = 0.001f;

// ======================= PROTEÇÃO ============================

constexpr bool USE_HALL_GUARD = true;

constexpr float GUARD_STOP_OFFSET = 120.0f;
constexpr float GUARD_RESUME_OFFSET = 80.0f;

// ======================== WI-FI ==============================

const char* WIFI_SSID = "LEVITA";
const char* WIFI_PASS = "INSERIR_SENHA_LOCAL";        // mínimo 8 caracteres

// true = pausa o PID com Wi-Fi ligado. Com PWM invertido, writePWM(0.0f) comanda condução máxima do TIP122.
// Evita que o ruído do rádio e as pausas do servidor atrapalhem o PID.
constexpr bool WIFI_PAUSA_PID = true;

WebServer server(80);
bool wifiOn = false;

// ===================== GRAVAÇÃO CSV ==========================

constexpr uint32_t CSV_PERIOD_MS = 100;     // intervalo entre amostras gravadas
constexpr uint16_t LOG_MAX = 2400;          // 2400 x 100 ms = 4 minutos (máximo desejado)
const char* CSV_FILE = "/dados.csv";

struct Amostra {
  uint32_t t;
  float sp, hall;
  uint16_t pwm;
  float kp, ki, kd;
};

Amostra *logBuf = nullptr;                  // alocado no setup() (heap, não DRAM estática)
uint16_t logMax = 0;                        // capacidade real obtida
uint16_t logCount = 0;
bool gravando = false;
uint32_t lastCsv = 0;
uint32_t gravaInicio = 0;

// ===================== VARIÁVEIS GLOBAIS =====================

float hallRaw = 0.0f;
float hallVal = 0.0f;
float hallComp = 0.0f;

float previousHall = 0.0f;
float derivativeFiltered = 0.0f;

float errorVal = 0.0f;

float pTerm = 0.0f;
float iTerm = 0.0f;
float dTerm = 0.0f;

float pwmOut = 0.0f;
float pwmRequested = 0.0f;

uint32_t lastPID = 0;
uint32_t startTime = 0;
uint32_t lastLog = 0;

bool pidActive = false;
bool hallGuard = false;

// ====================== CONFIGURA PWM ========================

bool setupPWM() {
  pinMode(PWM_PIN, OUTPUT);
  digitalWrite(PWM_PIN, PWM_INVERTED ? HIGH : LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  return ledcAttach(PWM_PIN, PWM_FREQ, PWM_RES);
#else
  double actualFrequency = ledcSetup(PWM_CH, PWM_FREQ, PWM_RES);
  if (actualFrequency <= 0) return false;
  ledcAttachPin(PWM_PIN, PWM_CH);
  return true;
#endif
}

// ======================= ESCREVE PWM =========================

void writePWM(float command) {
  command = constrain(command, 0.0f, float(MAX_PWM));
  int duty = int(command + 0.5f);
  pwmOut = float(duty);

  int hardwareDuty = PWM_INVERTED ? MAX_PWM - duty : duty;

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PWM_PIN, hardwareDuty);
#else
  ledcWrite(PWM_CH, hardwareDuty);
#endif
}

// ====================== REINICIA PID ==========================

void resetPID() {
  iTerm = 0.0f;
  derivativeFiltered = 0.0f;
  previousHall = hallVal;
  pTerm = 0.0f;
  dTerm = 0.0f;
  pwmRequested = 0.0f;
}

// ======================= SALVAR CSV ===========================

void salvarCSV() {
  File f = LittleFS.open(CSV_FILE, "w");
  if (!f) { Serial.println("ERRO: nao abriu o arquivo"); return; }

  f.println("tempo_ms,setpoint,hall,pwm,erro,kp,ki,kd");
  char line[96];
  for (uint16_t i = 0; i < logCount; i++) {
    const Amostra &a = logBuf[i];
    int n = snprintf(line, sizeof(line), "%lu,%.1f,%.1f,%u,%.1f,%.2f,%.3f,%.3f\n",
                     (unsigned long)a.t, a.sp, a.hall, a.pwm,
                     a.sp - a.hall, a.kp, a.ki, a.kd);
    f.write((const uint8_t*)line, n);
  }
  f.close();
  Serial.printf("Salvo %s: %u amostras\n", CSV_FILE, logCount);
}

void pararGravacao() {
  if (!gravando) return;
  gravando = false;
  salvarCSV();
}

// ========================= WI-FI ==============================

void paginaInicial() {
  size_t tamanho = 0;
  bool existe = LittleFS.exists(CSV_FILE);
  if (existe) {
    File f = LittleFS.open(CSV_FILE, "r");
    tamanho = f.size();
    f.close();
  }

  String html = "<!DOCTYPE html><html><head><meta charset='utf-8'>"
                "<meta name='viewport' content='width=device-width,initial-scale=1'>"
                "<title>LEVITA</title>"
                "<style>body{font-family:sans-serif;max-width:420px;margin:30px auto;padding:0 16px}"
                "a.b{display:block;padding:14px;margin:12px 0;border-radius:8px;"
                "text-align:center;text-decoration:none;color:#fff;font-size:18px}"
                "</style></head><body><h2>LEVITA</h2>";

  if (existe) {
    html += "<p>Arquivo salvo: <b>" + String(tamanho) + " bytes</b></p>"
            "<a class='b' style='background:#1a7f37' href='/baixar'>Baixar dados.csv</a>"
            "<a class='b' style='background:#b42318' href='/apagar' "
            "onclick=\"return confirm('Apagar o arquivo?')\">Apagar arquivo</a>";
  } else {
    html += "<p>Nenhum arquivo salvo ainda.<br>Grave com R1 / R0 no Serial Monitor.</p>";
  }
  html += "</body></html>";
  server.send(200, "text/html", html);
}

void iniciarWifi() {
  if (wifiOn) { Serial.println("Wi-Fi ja esta ligado"); return; }
  if (gravando) { Serial.println("Pare a gravacao (R0) antes de ligar o Wi-Fi"); return; }

  WiFi.mode(WIFI_AP);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);

  server.on("/", paginaInicial);

  server.on("/baixar", []() {
    File f = LittleFS.open(CSV_FILE, "r");
    if (!f) { server.send(404, "text/plain", "Sem arquivo"); return; }
    server.sendHeader("Content-Disposition", "attachment; filename=dados.csv");
    server.streamFile(f, "text/csv");
    f.close();
  });

  server.on("/apagar", []() {
    LittleFS.remove(CSV_FILE);
    server.sendHeader("Location", "/");
    server.send(303);
  });

  server.begin();
  wifiOn = true;

  Serial.print("Wi-Fi ligado. Rede: "); Serial.print(WIFI_SSID);
  Serial.print(" | senha: "); Serial.println(WIFI_PASS);
  Serial.print("Abra no navegador: http://"); Serial.println(WiFi.softAPIP());
}

void desligarWifi() {
  if (!wifiOn) return;
  server.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  wifiOn = false;
  resetPID();
  Serial.println("Wi-Fi desligado");
}

// ==================== LEITURA SERIAL (COMANDOS) ===============

void lerComandosSerial() {
  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();

    if (input.length() > 1) {
      char comando = input.charAt(0);
      float valor = input.substring(1).toFloat();

      switch (comando) {
        case 'P': case 'p':
          Kp = valor;
          Serial.print("Kp alterado: "); Serial.println(Kp);
          break;
        case 'I': case 'i':
          Ki = valor;
          Serial.print("Ki alterado: "); Serial.println(Ki);
          break;
        case 'D': case 'd':
          Kd = valor;
          Serial.print("Kd alterado: "); Serial.println(Kd, 3);
          break;
        case 'B': case 'b':
          PWM_BIAS = valor;
          Serial.print("PWM_BIAS alterado: "); Serial.println(PWM_BIAS);
          break;
        case 'S': case 's':
          setpoint = valor;
          Serial.print("Setpoint alterado: "); Serial.println(setpoint);
          break;
        case 'R': case 'r':          // R1 = inicia gravação, R0 = para e salva
          if (valor != 0.0f) {
            if (wifiOn) { Serial.println("Desligue o Wi-Fi (W0) antes de gravar"); break; }
            if (logBuf == nullptr) { Serial.println("Sem buffer de gravacao"); break; }
            logCount = 0;
            gravaInicio = millis();
            lastCsv = gravaInicio;
            gravando = true;
            Serial.println("Gravando...");
          } else {
            pararGravacao();
          }
          break;
        case 'W': case 'w':          // W1 = liga Wi-Fi, W0 = desliga
          if (valor != 0.0f) iniciarWifi();
          else desligarWifi();
          break;
        case 'X': case 'x':          // X1 = apaga o arquivo salvo
          LittleFS.remove(CSV_FILE);
          Serial.println("Arquivo apagado");
          break;
      }
    }
  }
}

// ========================= SETUP =============================

void setup() {
  Serial.begin(115200);

  if (!LittleFS.begin(true)) Serial.println("ERRO: LittleFS");

  // Aloca o buffer de gravação no heap. Se não couber, tenta metade do tamanho.
  logMax = LOG_MAX;
  while (logMax >= 100 && (logBuf = (Amostra*)malloc(sizeof(Amostra) * logMax)) == nullptr) {
    logMax /= 2;
  }
  if (logBuf == nullptr) {
    logMax = 0;
    Serial.println("ERRO: sem RAM para o buffer de gravacao");
  } else {
    Serial.printf("Buffer de gravacao: %u amostras (%lu s)\n",
                  logMax, (unsigned long)(logMax * CSV_PERIOD_MS / 1000));
  }

  if (!setupPWM()) {
    Serial.println("ERRO: nao foi possivel configurar o PWM.");
    while (true) delay(1000);
  }

  writePWM(0.0f);
  analogReadResolution(12);
  pinMode(ANA_PIN, INPUT);

  hallRaw = float(analogRead(ANA_PIN));
  hallVal = hallRaw;
  hallComp = hallVal;
  resetPID();

  Serial.println("\nLEVITA — Inicializado (Modo de Sintonia em Tempo Real)");
  Serial.println("Comandos: P3.5, I0.1, D0.15, B700, S610");
  Serial.println("Gravar: R1 inicia, R0 para e salva | Wi-Fi: W1 liga, W0 desliga | X1 apaga");
  delay(1000);

  startTime = millis();
  lastLog = startTime;
  lastCsv = startTime;
  lastPID = micros();
}

// ========================== LOOP =============================

void loop() {
  lerComandosSerial();
  if (wifiOn) server.handleClient();

  uint32_t now = micros();
  uint32_t elapsedUs = now - lastPID;

  if (elapsedUs < PID_PERIOD_US) return;
  lastPID = now;

  float dt = float(elapsedUs) * 0.000001f;
  uint32_t nowMs = millis();

  // -------------------- LEITURA ------------------------------

  hallRaw = float(analogRead(ANA_PIN));

  float hallAlpha = 1.0f - powf(1.0f - HALL_ALPHA, dt / 0.001f);
  hallVal += hallAlpha * (hallRaw - hallVal);

  hallComp = hallVal + HALL_COMP_FULL_PWM * (pwmOut / MAX_PWM);
  errorVal = setpoint - hallComp;

  // -------------------- ATIVAÇÃO -----------------------------

  if (!pidActive && (nowMs - startTime >= START_DELAY_MS)) {
    resetPID();
    pidActive = true;
  }

  // ---------------- PROTEÇÃO COM HISTERESE -------------------

  if (USE_HALL_GUARD) {
    if (hallComp > setpoint + GUARD_STOP_OFFSET) {
      hallGuard = true;
    } else if (hallComp < setpoint + GUARD_RESUME_OFFSET) {
      hallGuard = false;
    }
  } else {
    hallGuard = false;
  }

  // ------------------------ PID ------------------------------

  bool wifiPausa = WIFI_PAUSA_PID && wifiOn;

  if (!pidActive || hallGuard || wifiPausa) {
    writePWM(0.0f);
    resetPID();
  } else {
    pTerm = Kp * errorVal;

    float derivative = -(hallVal - previousHall) / dt;
    previousHall = hallVal;

    float derivativeAlpha = dt / (DERIV_TAU_S + dt);
    derivativeFiltered += derivativeAlpha * (derivative - derivativeFiltered);
    dTerm = Kd * derivativeFiltered;

    if (Ki > 0.0f) {
      float deltaI = Ki * errorVal * dt;
      float candidateI = constrain(iTerm + deltaI, -I_TERM_MAX, I_TERM_MAX);
      float candidateOutput = PWM_BIAS + pTerm + candidateI + dTerm;

      bool saturatingHigh = candidateOutput > MAX_PWM && deltaI > 0.0f;
      bool saturatingLow = candidateOutput < 0.0f && deltaI < 0.0f;

      if (!saturatingHigh && !saturatingLow) {
        iTerm = candidateI;
      }
    } else {
      iTerm = 0.0f;
    }

    pwmRequested = PWM_BIAS + pTerm + iTerm + dTerm;
    writePWM(pwmRequested);
  }

  // ---------------- LOG PARA O SERIAL PLOTTER ----------------

  if (nowMs - lastLog >= LOG_PERIOD_MS) {
    lastLog = nowMs;

    char line[128];
    int length = snprintf(
        line, sizeof(line),
        "Setpoint:%.1f Hall:%.1f PWM:%.0f Error:%.1f Kp:%.2f Ki:%.3f Kd:%.3f\n",
        setpoint, hallComp, pwmOut, errorVal, Kp, Ki, Kd
    );

    if (length > 0 && length < int(sizeof(line)) && Serial.availableForWrite() >= length) {
      Serial.write(reinterpret_cast<const uint8_t *>(line), size_t(length));
    }
  }

  // ---------------- GRAVAÇÃO NA RAM A CADA 100 ms ------------

  if (gravando && (nowMs - lastCsv >= CSV_PERIOD_MS)) {
    lastCsv += CSV_PERIOD_MS;

    logBuf[logCount++] = { nowMs - gravaInicio, setpoint, hallComp,
                           (uint16_t)pwmOut, Kp, Ki, Kd };

    if (logCount >= logMax) pararGravacao();    // buffer cheio: salva sozinho
  }
}



