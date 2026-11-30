#include <Arduino.h>
#include <math.h>

// ==========================================
// 1. CONFIGURACIÓN DE PINES
// ==========================================
// 6 salidas PWM (frecuencias fijas simultáneas)
const int PWM_PIN_60HZ   = 16;
const int PWM_PIN_200HZ  = 17;
const int PWM_PIN_1KHZ   = 18;
const int PWM_PIN_2KHZ   = 19;
const int PWM_PIN_8KHZ   = 21;
const int PWM_PIN_22KHZ  = 22;

// 2 salidas DAC nativas del ESP32
const int DAC_SIN_PIN    = 25; // DAC1 -> Onda sinusoidal
const int DAC_TRI_PIN    = 26; // DAC2 -> Onda triangular

// ==========================================
// 2. FRECUENCIAS DE PRUEBA (CAMBIO BRUSCO)
// ==========================================
const uint32_t TEST_FREQS[] = {60, 200, 1000, 2000, 8000, 22000};
const size_t NUM_FREQS = sizeof(TEST_FREQS) / sizeof(TEST_FREQS[0]);

const uint8_t PWM_RESOLUTION_BITS = 8;     // 8 bits (0..255)
const uint32_t PWM_DUTY_50 = 128;          // 50% duty cycle
const unsigned long STEP_INTERVAL_MS = 5000; // 5 segundos entre frecuencias

// Frecuencia de muestreo del timer DAC (Hz)
// 250 kHz permite representar hasta 22 kHz (~11 muestras/ciclo) y 60 Hz (~4166 muestras/ciclo)
const uint32_t DAC_SAMPLE_RATE_HZ = 250000;

// ==========================================
// 3. TABLA LUT SENOIDAL (256 MUESTRAS, 0..255)
// ==========================================
uint8_t sineLUT[256];

// Variables compartidas con la ISR del timer DAC
volatile uint32_t phaseAcc = 0;
volatile uint32_t phaseStep = 0;
volatile uint32_t currentDacFreq = 60;

hw_timer_t *dacTimer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void IRAM_ATTR onDacTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  phaseAcc += phaseStep;
  // Los 8 bits superiores del acumulador de 32 bits dan el índice (0..255)
  uint8_t idx = (uint8_t)(phaseAcc >> 24);
  portEXIT_CRITICAL_ISR(&timerMux);

  // Salida sinusoidal en GPIO25 (DAC1)
  dacWrite(DAC_SIN_PIN, sineLUT[idx]);

  // Salida triangular en GPIO26 (DAC2) a partir del mismo ángulo de fase
  uint8_t triVal;
  if (idx < 128) {
    triVal = idx * 2;          // Subida: 0 -> 254
  } else {
    triVal = (255 - idx) * 2;  // Bajada: 254 -> 0
  }
  dacWrite(DAC_TRI_PIN, triVal);
}

// Calcula el incremento de fase de 32 bits para una frecuencia dada
uint32_t calcPhaseStep(uint32_t freqHz) {
  // phaseStep = (freqHz * 2^32) / DAC_SAMPLE_RATE_HZ
  uint64_t num = ((uint64_t)freqHz) << 32;
  return (uint32_t)(num / DAC_SAMPLE_RATE_HZ);
}

void setDacFrequency(uint32_t freqHz) {
  uint32_t step = calcPhaseStep(freqHz);
  portENTER_CRITICAL(&timerMux);
  currentDacFreq = freqHz;
  phaseStep = step;
  portEXIT_CRITICAL(&timerMux);
}

void buildSineLUT() {
  for (int i = 0; i < 256; i++) {
    float angle = (2.0f * (float)M_PI * (float)i) / 256.0f;
    // Centrado en 127.5 con amplitud pico de 127.5 -> rango 0..255
    float val = 127.5f + 127.5f * sinf(angle);
    if (val < 0.0f) val = 0.0f;
    if (val > 255.0f) val = 255.0f;
    sineLUT[i] = (uint8_t)(val + 0.5f);
  }
}

void initPwmOutputs() {
  // Cada pin PWM queda fijo en su frecuencia asignada
  ledcAttach(PWM_PIN_60HZ,  60,    PWM_RESOLUTION_BITS);
  ledcAttach(PWM_PIN_200HZ, 200,   PWM_RESOLUTION_BITS);
  ledcAttach(PWM_PIN_1KHZ,  1000,  PWM_RESOLUTION_BITS);
  ledcAttach(PWM_PIN_2KHZ,  2000,  PWM_RESOLUTION_BITS);
  ledcAttach(PWM_PIN_8KHZ,  8000,  PWM_RESOLUTION_BITS);
  ledcAttach(PWM_PIN_22KHZ, 22000, PWM_RESOLUTION_BITS);

  ledcWrite(PWM_PIN_60HZ,  PWM_DUTY_50);
  ledcWrite(PWM_PIN_200HZ, PWM_DUTY_50);
  ledcWrite(PWM_PIN_1KHZ,  PWM_DUTY_50);
  ledcWrite(PWM_PIN_2KHZ,  PWM_DUTY_50);
  ledcWrite(PWM_PIN_8KHZ,  PWM_DUTY_50);
  ledcWrite(PWM_PIN_22KHZ, PWM_DUTY_50);
}

void initDacTimer() {
  // Arduino-ESP32 v3.x: timerBegin(frecuencia_timer_hz)
  dacTimer = timerBegin(DAC_SAMPLE_RATE_HZ);
  timerAttachInterrupt(dacTimer, &onDacTimer);
  timerAlarm(dacTimer, 1, true, 0); // Dispara cada 1 tick (250 kHz)
}

void setup() {
  Serial.begin(115200);
  delay(300);

  buildSineLUT();
  initPwmOutputs();

  // Inicia ambos DAC en la primera frecuencia (60 Hz)
  size_t freqIndex = 0;
  setDacFrequency(TEST_FREQS[freqIndex]);
  initDacTimer();

  Serial.println("=== Generador de Prueba para Preamplificador Valvular ===");
  Serial.println("PWM fijos: GPIO16(60Hz), GPIO17(200Hz), GPIO18(1kHz), GPIO19(2kHz), GPIO21(8kHz), GPIO22(22kHz)");
  Serial.println("DAC1 (GPIO25): Senoidal | DAC2 (GPIO26): Triangular");
  Serial.printf("Cambio brusco cada %lu ms entre frecuencias establecidas...\n", STEP_INTERVAL_MS);
  Serial.printf("DAC actual -> %lu Hz\n", (unsigned long)TEST_FREQS[freqIndex]);
}

void loop() {
  static size_t currentIndex = 0;
  static unsigned long lastSwitchMs = millis();

  unsigned long now = millis();
  if (now - lastSwitchMs >= STEP_INTERVAL_MS) {
    lastSwitchMs = now;

    // Avanza de forma escalonada (cambio brusco) al siguiente valor establecido
    currentIndex = (currentIndex + 1) % NUM_FREQS;
    uint32_t nextFreq = TEST_FREQS[currentIndex];

    setDacFrequency(nextFreq);

    Serial.printf("Cambio brusco DAC (Sin + Tri) -> %lu Hz\n", (unsigned long)nextFreq);
  }
}
