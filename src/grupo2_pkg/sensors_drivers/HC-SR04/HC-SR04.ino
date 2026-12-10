// Sensor de proximidad para Arduino UNO R4
// Soporta HC-SR04 (NewPing) y URM37 (UART).
// Ambos imprimen por USB: "distancia_cm\n" (o "-1.0" si la lectura es invalida)

#define SENSOR_HCSR04 0
#define SENSOR_URM37  1

// ---- Elige el sensor aqui ----
#define SENSOR SENSOR_HCSR04

const unsigned long PERIOD_MS = 25;   // 40 Hz (eco maximo de 400 cm ~23 ms: cabe)

// ============================================================
//  HC-SR04
// ============================================================
#if SENSOR == SENSOR_HCSR04

#include <NewPing.h>

const int TRIG_PIN = 8;
const int ECHO_PIN = 9;    // directo, el R4 es 5 V
const int MAX_CM   = 400;

NewPing sonar(TRIG_PIN, ECHO_PIN, MAX_CM);

void sensorBegin() {
  // NewPing configura los pines por su cuenta
}

float readDistanceCm() {
  unsigned int cm = sonar.ping_cm();   // 0 si no hay eco
  return cm == 0 ? -1.0f : (float)cm;
}

// ============================================================
//  URM37 (UART en Serial1: D0 = RX, D1 = TX)
//  Cableado cruzado: TX del URM37 -> D0, RX del URM37 -> D1
// ============================================================
#elif SENSOR == SENSOR_URM37

const uint32_t URM_BAUD             = 9600;    // baud de fabrica
const uint8_t  URM_CMD_READ_DISTANCE = 0x22;
const uint16_t URM_OUT_OF_RANGE     = 0xFFFF;
const unsigned long URM_TIMEOUT_MS  = 100;

uint8_t urmChecksum(uint8_t b0, uint8_t b1, uint8_t b2) {
  return (b0 + b1 + b2) & 0xFF;
}

void urmSendCommand(uint8_t cmd, uint8_t data0 = 0, uint8_t data1 = 0) {
  uint8_t frame[4] = { cmd, data0, data1, urmChecksum(cmd, data0, data1) };
  Serial1.write(frame, 4);
}

void sensorBegin() {
  Serial1.begin(URM_BAUD);
}

float readDistanceCm() {
  while (Serial1.available()) Serial1.read();   // limpiar buffer
  urmSendCommand(URM_CMD_READ_DISTANCE);

  uint8_t r[4];
  int n = 0;
  unsigned long t0 = millis();
  while (n < 4 && millis() - t0 < URM_TIMEOUT_MS) {
    if (Serial1.available()) r[n++] = Serial1.read();
  }

  if (n < 4) return -1.0f;                                 // timeout
  if (r[0] != URM_CMD_READ_DISTANCE) return -1.0f;         // trama inesperada
  if (r[3] != urmChecksum(r[0], r[1], r[2])) return -1.0f; // checksum malo

  uint16_t d = ((uint16_t)r[1] << 8) | r[2];
  return d == URM_OUT_OF_RANGE ? -1.0f : (float)d;
}

#else
  #error "SENSOR debe ser SENSOR_HCSR04 o SENSOR_URM37"
#endif

// ============================================================
//  Programa principal
// ============================================================
void setup() {
  Serial.begin(115200);   // USB hacia el PC (sin while(!Serial) para no bloquear)
  sensorBegin();
}

void loop() {
  static unsigned long last = 0;
  if (millis() - last >= PERIOD_MS) {
    last = millis();
    Serial.println(readDistanceCm(), 1);
  }
}
