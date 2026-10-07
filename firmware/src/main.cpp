#include <Arduino.h>
#include <Wire.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <initializer_list>

// Native USB CDC; radio is never started. GPIO8 SDA, GPIO9 SCL, GPIO10 INT.
#ifndef IMU_SAMPLE_HZ
#define IMU_SAMPLE_HZ 1000
#endif
static_assert(IMU_SAMPLE_HZ == 500 || IMU_SAMPLE_HZ == 1000, "Use 500 or 1000 Hz");
constexpr int SDA_PIN = 8, SCL_PIN = 9, INT_PIN = 10;
constexpr uint32_t PERIOD_US = 1000000 / IMU_SAMPLE_HZ;
enum Flags : uint16_t {
  VALID = 1, INTERRUPT_TS = 2, POLLED = 4, I2C_ERROR = 8,
  SENSOR_OK = 16, OVERRUN = 32, STALE = 64
};
uint8_t address = 0x68, whoami = 0;
bool sensor_ok = false;
uint32_t sample_seq = 0, dropped = 0, i2c_errors = 0, consecutive_errors = 0;
uint64_t last_sample_us = 0;
uint16_t last_flags = 0;
portMUX_TYPE irq_mux = portMUX_INITIALIZER_UNLOCKED;
volatile uint64_t irq_time_us = 0;
volatile uint32_t irq_pending = 0, irq_total = 0;
TaskHandle_t acquisition_task = nullptr;

void ARDUINO_ISR_ATTR dataReady() {
  const uint64_t now = esp_timer_get_time();
  portENTER_CRITICAL_ISR(&irq_mux);
  irq_time_us = now;
  ++irq_pending;
  ++irq_total;
  portEXIT_CRITICAL_ISR(&irq_mux);
  if (acquisition_task) {
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(acquisition_task, &wake);
    if (wake) portYIELD_FROM_ISR();
  }
}

uint32_t crc32(const uint8_t *data, size_t size) {
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int k = 0; k < 8; ++k)
      crc = (crc >> 1) ^ ((0u - (crc & 1u)) & 0xedb88320u);
  }
  return ~crc;
}
template <class T> void put(uint8_t *p, T value) { memcpy(p, &value, sizeof(value)); }
void header(uint8_t *p, uint8_t type, uint16_t flags, uint32_t sequence, uint64_t us) {
  memset(p, 0, 40);
  memcpy(p, "IMU1", 4);
  p[4] = 1; p[5] = type;
  put(p + 6, flags); put(p + 8, sequence); put(p + 12, us);
}
bool sendPacket(uint8_t *p) {
  static uint64_t blocked_since_us = 0;
  put(p + 36, crc32(p, 36));
  // Keep complete writes: pinned HWCDC's partial-write retry counter can
  // underflow at timeout=0. A full TX ring can also remain stuck after COM
  // close/reopen; bounded recovery below drops it and kicks the USB endpoint.
  if (!Serial || Serial.availableForWrite() < 40) {
    const uint64_t now = esp_timer_get_time();
    if (!blocked_since_us) blocked_since_us = now;
    if (now - blocked_since_us >= 10000) {
      // With espressif32@6.10 HWCDC and timeout=0 this does NOT wait: it
      // empties the software TX ring and rearms connection detection.
      Serial.flush();
      blocked_since_us = now;
    }
    return false;
  }
  blocked_since_us = 0;
  return Serial.write(p, 40) == 40;
}
bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address); Wire.write(reg); Wire.write(value);
  if (Wire.endTransmission() == 0) return true;
  ++i2c_errors; return false;
}
bool readRegisters(uint8_t reg, uint8_t *out, size_t size) {
  Wire.beginTransmission(address); Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address, size, true) != size) {
    while (Wire.available()) Wire.read();
    ++i2c_errors; return false;
  }
  for (size_t i = 0; i < size; ++i) out[i] = Wire.read();
  return true;
}
bool initializeSensor() {
  bool found = false;
  for (uint8_t candidate : {uint8_t(0x68), uint8_t(0x69)}) {
    address = candidate;
    if (readRegisters(0x75, &whoami, 1) && whoami == 0x68) { found = true; break; }
  }
  if (!found) return false;
  if (!writeRegister(0x6b, 0x80)) return false;
  delay(100);
  // PLL X gyro, all axes enabled, FIFO/DMP disabled; freshest sample only.
  if (!writeRegister(0x6b, 0x01) || !writeRegister(0x6c, 0x00) ||
      !writeRegister(0x6a, 0x00) || !writeRegister(0x23, 0x00) ||
      !writeRegister(0x1a, 0x02) || // gyro 98 Hz / 2.8 ms, accel 94 Hz / 3 ms
      !writeRegister(0x19, 1000 / IMU_SAMPLE_HZ - 1) ||
      !writeRegister(0x1b, 0x18) || // gyro +/-2000 deg/s, 16.4 LSB/(deg/s)
      !writeRegister(0x1c, 0x08) || // accel +/-4 g, 8192 LSB/g
      !writeRegister(0x37, 0x00) || // active high, push pull, 50 us pulse
      !writeRegister(0x38, 0x01)) return false;
  delay(30);
  // Read back the timing/scales: silently accepting bad writes corrupts fusion.
  uint8_t cfg[4]{};
  if (!readRegisters(0x19, cfg, sizeof(cfg)) ||
      cfg[0] != 1000 / IMU_SAMPLE_HZ - 1 || cfg[1] != 2 || cfg[2] != 0x18 || cfg[3] != 8)
    return false;
  portENTER_CRITICAL(&irq_mux); irq_pending = 0; portEXIT_CRITICAL(&irq_mux);
  consecutive_errors = 0;
  last_sample_us = esp_timer_get_time();
  return true;
}
int16_t be16(const uint8_t *p) { return int16_t(uint16_t(p[0]) << 8 | p[1]); }
void sample(uint64_t timestamp, uint32_t events, uint16_t flags) {
  if (events > 1) { dropped += events - 1; flags |= OVERRUN; }
  sample_seq += events;
  uint8_t raw[14], p[40];
  if (!readRegisters(0x3b, raw, sizeof(raw))) {
    ++dropped; ++consecutive_errors; last_flags = I2C_ERROR;
    if (consecutive_errors >= 3) sensor_ok = false;
    return;
  }
  consecutive_errors = 0;
  header(p, 1, flags | VALID | SENSOR_OK, sample_seq, timestamp);
  for (int i = 0; i < 3; ++i) {
    put(p + 20 + 2 * i, be16(raw + 2 * i));
    put(p + 26 + 2 * i, be16(raw + 8 + 2 * i));
  }
  put(p + 32, be16(raw + 6));
  put(p + 34, uint16_t(dropped));
  if (!sendPacket(p)) ++dropped;
  last_sample_us = timestamp; last_flags = flags | VALID | SENSOR_OK;
}
void commands() {
  static uint8_t command[8]; static size_t used = 0;
  // Bounded input handling prevents host traffic starving the IMU acquisition.
  for (int n = 0; n < 32 && Serial.available(); ++n) {
    const uint8_t b = Serial.read();
    if (used < 4 && b != uint8_t("SYNC"[used])) { used = b == 'S' ? 1 : 0; continue; }
    command[used++] = b;
    if (used == sizeof(command)) {
      const uint64_t receive_us = esp_timer_get_time();
      uint32_t nonce; memcpy(&nonce, command + 4, 4);
      uint8_t p[40];
      header(p, 2, sensor_ok ? SENSOR_OK : I2C_ERROR, nonce, receive_us);
      put(p + 20, uint64_t(esp_timer_get_time()));
      sendPacket(p); used = 0;
    }
  }
}
void status() {
  uint8_t p[40]; uint32_t interrupts;
  portENTER_CRITICAL(&irq_mux); interrupts = irq_total; portEXIT_CRITICAL(&irq_mux);
  const uint64_t now = esp_timer_get_time();
  const uint16_t stale = now - last_sample_us > 10 * PERIOD_US ? STALE : 0;
  header(p, 3, (sensor_ok ? SENSOR_OK : I2C_ERROR) | last_flags | stale, sample_seq, now);
  p[20] = whoami; p[21] = address; put(p + 22, uint16_t(IMU_SAMPLE_HZ));
  put(p + 24, i2c_errors); put(p + 28, interrupts); put(p + 32, dropped);
  sendPacket(p);
}
void acquisitionWorker(void *);
void setup() {
  // Byte ring: two whole 40-byte frames, rather than 256 bytes of stale IMU
  // history. USB endpoint FIFO is separate. SYNC/status share the same budget.
  Serial.setTxBufferSize(80);
  Serial.begin(921600);
  Serial.setTxTimeoutMs(0);
  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  Wire.setTimeOut(2);
  pinMode(INT_PIN, INPUT);
  attachInterrupt(digitalPinToInterrupt(INT_PIN), dataReady, RISING);
  sensor_ok = initializeSensor();
  // The Arduino unicore loopTask deliberately sleeps 5 ticks every 2 seconds.
  // Acquisition must not live in loop(): that pause loses 1-2 samples at 500 Hz.
  xTaskCreate(acquisitionWorker, "imu-acquire", 4096, nullptr, 4, &acquisition_task);
}
void acquisitionStep() {
  static uint64_t last_status = 0, last_retry = 0, last_poll = 0;
  uint64_t timestamp; uint32_t events;
  portENTER_CRITICAL(&irq_mux);
  timestamp = irq_time_us; events = irq_pending; irq_pending = 0;
  portEXIT_CRITICAL(&irq_mux);
  const uint64_t now = esp_timer_get_time();
  if (sensor_ok && events) sample(timestamp, events, INTERRUPT_TS);
  // Missing INT wire still gives diagnostic data, explicitly flagged POLLED.
  else if (sensor_ok && now - timestamp > 4 * PERIOD_US && now - last_poll >= PERIOD_US) {
    last_poll = now;
    uint8_t ready = 0;
    if (readRegisters(0x3a, &ready, 1) && (ready & 1)) sample(now, 1, POLLED);
  }
  commands();
  if (sensor_ok && now - last_sample_us > 1000000) {
    sensor_ok = false; last_flags = STALE;
  }
  if (now - last_status >= 1000000) { status(); last_status = now; }
  if (!sensor_ok && now - last_retry >= 1000000) {
    last_retry = now; sensor_ok = initializeSensor();
  }
  ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1));
}
void acquisitionWorker(void *) {
  acquisition_task = xTaskGetCurrentTaskHandle();
  for (;;) acquisitionStep();
}
void loop() { delay(1000); }
