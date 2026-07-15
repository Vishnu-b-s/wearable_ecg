/*
 * ECG + IMU BLE Firmware
 * Board  : Adafruit Feather nRF52840 Express
 * Sensor : ProtoCentral ADS1293 (3-lead, CON1 only)
 *          MPU6050 (6-axis accel + gyro via I2C)
 * BLE    : Custom GATT Service, Notify-based
 *
 * ECG Packet format (13 bytes per notification):
 *   [CH1: 3 bytes][CH2: 3 bytes][CH3: 3 bytes][timestamp_ms: 4 bytes]
 *
 * IMU Packet format (12 bytes per notification):
 *   [ax: 2 bytes][ay: 2 bytes][az: 2 bytes][gx: 2 bytes][gy: 2 bytes][gz: 2 bytes]
 *   All values are big-endian signed 16-bit integers.
 *
 * Pin connections:
 *   ADS1293 VDD  -> 5V
 *   ADS1293 GND  -> GND
 *   ADS1293 MOSI -> MO
 *   ADS1293 MISO -> MI
 *   ADS1293 SCLK -> SCK
 *   ADS1293 CS   -> D10
 *   ADS1293 DRDY -> D9
 *
 *   MPU6050 VCC  -> 3V
 *   MPU6050 GND  -> GND
 *   MPU6050 SDA  -> SDA (D25)
 *   MPU6050 SCL  -> SCL (D26)
 *   MPU6050 AD0  -> GND (address 0x68)
 */

#include <bluefruit.h>
#include "protocentral_ads1293.h"
#include <SPI.h>
#include <Wire.h>

// ── Pin definitions ──────────────────────────────────────────────────────────
#define DRDY_PIN  9
#define CS_PIN    10

// ── MPU6050 definitions ─────────────────────────────────────────────────────
#define MPU6050_ADDR        0x68
#define MPU6050_REG_PWR_MGMT_1   0x6B
#define MPU6050_REG_SMPLRT_DIV   0x19
#define MPU6050_REG_CONFIG       0x1A
#define MPU6050_REG_GYRO_CONFIG  0x1B
#define MPU6050_REG_ACCEL_CONFIG 0x1C
#define MPU6050_REG_WHO_AM_I     0x75
#define MPU6050_REG_ACCEL_XOUT_H 0x3B   // Start of 14-byte burst read

// ── BLE UUIDs (128-bit custom) ───────────────────────────────────────────────
// Service:        ECG-0001-1000-8000-00805F9B34FB
// ECG Char:       ECG-0002-1000-8000-00805F9B34FB
// IMU Char:       ECG-0003-1000-8000-00805F9B34FB
const uint8_t ECG_SERVICE_UUID[] = {
  0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00,
  0x00, 0x80, 0x00, 0x10, 0x00, 0x10,
  0x01, 0x00, 0xCE, 0xEC
};
const uint8_t ECG_CHAR_UUID[] = {
  0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00,
  0x00, 0x80, 0x00, 0x10, 0x00, 0x10,
  0x02, 0x00, 0xCE, 0xEC
};
const uint8_t IMU_CHAR_UUID[] = {
  0xFB, 0x34, 0x9B, 0x5F, 0x80, 0x00,
  0x00, 0x80, 0x00, 0x10, 0x00, 0x10,
  0x03, 0x00, 0xCE, 0xEC
};

// ── BLE objects ──────────────────────────────────────────────────────────────
BLEService        ecgService(ECG_SERVICE_UUID);
BLECharacteristic ecgChar(ECG_CHAR_UUID);
BLECharacteristic imuChar(IMU_CHAR_UUID);

// ── ADS1293 ──────────────────────────────────────────────────────────────────
ADS1293 ecg(DRDY_PIN, CS_PIN);

// ── State ────────────────────────────────────────────────────────────────────
bool bleConnected   = false;
bool mpuInitialised = false;

// ── IMU timing (~100 Hz) ────────────────────────────────────────────────────
static const uint32_t IMU_INTERVAL_MS = 10;   // 100 Hz
static uint32_t lastIMURead = 0;

// ── MPU6050 I2C helpers ─────────────────────────────────────────────────────
void mpuWriteReg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission(true);
}

uint8_t mpuReadReg(uint8_t reg) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)1, (uint8_t)true);
  return Wire.read();
}

void mpuReadBurst(uint8_t startReg, uint8_t* buf, uint8_t len) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(startReg);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_ADDR, len, (uint8_t)true);
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
}

bool mpuInit() {
  // Check WHO_AM_I register (should return 0x68)
  uint8_t whoAmI = mpuReadReg(MPU6050_REG_WHO_AM_I);
  Serial.print("[IMU] WHO_AM_I: 0x");
  Serial.println(whoAmI, HEX);
  if (whoAmI != 0x68) {
    Serial.println("[IMU] ERROR: MPU6050 not found! Check wiring.");
    return false;
  }

  // Wake up: clear sleep bit in PWR_MGMT_1, use internal 8 MHz oscillator
  mpuWriteReg(MPU6050_REG_PWR_MGMT_1, 0x00);
  delay(50);

  // Sample rate divider: gyro output rate = 1 kHz (DLPF enabled)
  // Sample rate = 1000 / (1 + SMPLRT_DIV) → 1000 / (1 + 9) = 100 Hz
  mpuWriteReg(MPU6050_REG_SMPLRT_DIV, 9);

  // DLPF config: bandwidth ~44 Hz (CONFIG register bits [2:0] = 3)
  mpuWriteReg(MPU6050_REG_CONFIG, 0x03);

  // Gyro config: ±250 °/s (FS_SEL = 0)
  mpuWriteReg(MPU6050_REG_GYRO_CONFIG, 0x00);

  // Accel config: ±2 g (AFS_SEL = 0)
  mpuWriteReg(MPU6050_REG_ACCEL_CONFIG, 0x00);

  Serial.println("[IMU] MPU6050 initialised at 100 Hz (±2g, ±250°/s)");
  return true;
}

// ── Helpers ──────────────────────────────────────────────────────────────────
void pack24bit(uint8_t* buf, int offset, int32_t value) {
  buf[offset]     = (value >> 16) & 0xFF;
  buf[offset + 1] = (value >> 8)  & 0xFF;
  buf[offset + 2] =  value        & 0xFF;
}

void packTimestamp(uint8_t* buf, int offset, uint32_t ms) {
  buf[offset]     = (ms >> 24) & 0xFF;
  buf[offset + 1] = (ms >> 16) & 0xFF;
  buf[offset + 2] = (ms >> 8)  & 0xFF;
  buf[offset + 3] =  ms        & 0xFF;
}

// ── BLE callbacks ────────────────────────────────────────────────────────────
void onConnect(uint16_t connHandle) {
  bleConnected = true;
  digitalWrite(LED_RED, LOW);   // Red LED on = connected
  Serial.println("[BLE] Client connected");
}

void onDisconnect(uint16_t connHandle, uint8_t reason) {
  bleConnected = false;
  digitalWrite(LED_RED, HIGH);  // LED off
  Serial.println("[BLE] Client disconnected, advertising...");
  Bluefruit.Advertising.start(0);
}

// ── Setup ────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(115200);
    while (!Serial) delay(10);  // Wait for Serial to open
  delay(500); 
  pinMode(LED_RED, OUTPUT);
  digitalWrite(LED_RED, HIGH);  // Start with LED off

  // ── ADS1293 init ──
  SPI.begin();

pinMode(CS_PIN, OUTPUT);
digitalWrite(CS_PIN, HIGH);

pinMode(DRDY_PIN, INPUT);

delay(10);

ecg.begin();
Serial.print("DRDY = ");
Serial.println(digitalRead(DRDY_PIN));

  // 1. Stop conversions first (ADS1293 must be in standby to accept config)
  ecg.applyGlobalConfig(static_cast<GlobalConfig>(0x00));   // CONFIG = 0x00 = standby
  delay(10);

  // 2. Read device ID to verify SPI communication
  uint8_t devID = ecg.readDeviceID();
  Serial.print("[ECG] Device ID: 0x");
  Serial.println(devID, HEX);
  if (devID == 0x00 || devID == 0xFF) {
    Serial.println("[ECG] ERROR: SPI communication failed! Check wiring.");
  }

  // 3. Configure channels (must be done while in standby)
  ecg.configureChannel1(FlexCh1Mode::Default);   // Lead I : LA - RA (0x11)
  ecg.configureChannel2(FlexCh2Mode::Default);   // Lead II: LL - RA (0x19)
  ecg.enableCommonModeDetection(CMDetMode::Enabled);  // CM on IN1,IN2,IN3
  ecg.configureRLD(RLDMode::Default);             // RLD to IN4
  ecg.configureOscillator(OscMode::Default);
  ecg.configureAFEShutdown(AFEShutdownMode::AllEnabled);
  ecg.setSamplingRate(ADS1293::SamplingRate::SPS_128);
  ecg.configureDRDYSource(DRDYSource::Default);
  ecg.configureChannelConfig(ChannelConfig::Default3Lead);  // CH1+CH2 enabled

  // 4. Check error status before starting
  uint8_t errStatus = ecg.readErrorStatus();
  Serial.print("[ECG] Error status: 0x");
  Serial.println(errStatus, HEX);

  // 5. Start conversions (must be last)
  ecg.applyGlobalConfig(GlobalConfig::Start);
  delay(100);  // Allow first conversion to complete
  Serial.println("[ECG] ADS1293 initialised at 128 SPS");

  // ── MPU6050 init ──
  Wire.begin();
  Wire.setClock(400000);   // 400 kHz I2C (fast mode)
  delay(50);
  mpuInitialised = mpuInit();

  // ── BLE init ──
  Bluefruit.begin();
  Bluefruit.setTxPower(4);
  Bluefruit.setName("ECG_nRF52840");
  Bluefruit.Periph.setConnectCallback(onConnect);
  Bluefruit.Periph.setDisconnectCallback(onDisconnect);

  // ── GATT service ──
  ecgService.begin();

  ecgChar.setProperties(CHR_PROPS_NOTIFY);
  ecgChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  ecgChar.setFixedLen(13);   // 3ch × 3 bytes + 4 byte timestamp
  ecgChar.begin();

  imuChar.setProperties(CHR_PROPS_NOTIFY);
  imuChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  imuChar.setFixedLen(12);   // 6 axes × 2 bytes each
  imuChar.begin();

  // ── Advertising ──
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(ecgService);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.setInterval(32, 244);   // 20ms – 152.5ms
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);

  Serial.println("[BLE] Advertising as 'ECG_nRF52840'");
}

// ── Loop ─────────────────────────────────────────────────────────────────────
static uint32_t sampleCount    = 0;
static uint32_t imuSampleCount = 0;

void loop() {

  // ── ECG: Always read when data ready ──
  if (ecg.isDataReady()) {

    auto samples = ecg.getECGData();
    if (!samples.ok) return;

    sampleCount++;

    // Debug print
    if (sampleCount % 128 == 1) {
      Serial.print("[ECG] #");
      Serial.print(sampleCount);
      Serial.print("  CH1=");
      Serial.print(samples.ch1);
      Serial.print("  CH2=");
      Serial.print(samples.ch2);
      Serial.print("  CH3=");
      Serial.println(samples.ch3);
    }

    // Only notify if BLE connected
    if (bleConnected) {
      uint8_t packet[13];

      pack24bit(packet, 0, samples.ch1);
      pack24bit(packet, 3, samples.ch2);
      pack24bit(packet, 6, samples.ch3);
      packTimestamp(packet, 9, millis());

      ecgChar.notify(packet, sizeof(packet));
    }
  }

  // ── IMU: Read at ~100 Hz ──
  if (mpuInitialised) {
    uint32_t now = millis();
    if (now - lastIMURead >= IMU_INTERVAL_MS) {
      lastIMURead = now;

      // Burst read 14 bytes starting at ACCEL_XOUT_H
      // Layout: [ax_h, ax_l, ay_h, ay_l, az_h, az_l, temp_h, temp_l,
      //          gx_h, gx_l, gy_h, gy_l, gz_h, gz_l]
      uint8_t rawBuf[14];
      mpuReadBurst(MPU6050_REG_ACCEL_XOUT_H, rawBuf, 14);

      // Extract signed 16-bit values (already big-endian from MPU6050)
      int16_t ax = (int16_t)((rawBuf[0]  << 8) | rawBuf[1]);
      int16_t ay = (int16_t)((rawBuf[2]  << 8) | rawBuf[3]);
      int16_t az = (int16_t)((rawBuf[4]  << 8) | rawBuf[5]);
      // rawBuf[6..7] = temperature — skip
      int16_t gx = (int16_t)((rawBuf[8]  << 8) | rawBuf[9]);
      int16_t gy = (int16_t)((rawBuf[10] << 8) | rawBuf[11]);
      int16_t gz = (int16_t)((rawBuf[12] << 8) | rawBuf[13]);

      imuSampleCount++;

      // Debug print every ~1 sec (100 samples)
      if (imuSampleCount % 100 == 1) {
        Serial.print("[IMU] #");
        Serial.print(imuSampleCount);
        Serial.print("  ax="); Serial.print(ax);
        Serial.print("  ay="); Serial.print(ay);
        Serial.print("  az="); Serial.print(az);
        Serial.print("  gx="); Serial.print(gx);
        Serial.print("  gy="); Serial.print(gy);
        Serial.print("  gz="); Serial.println(gz);
      }

      // Notify over BLE
      if (bleConnected) {
        // Pack 12 bytes: ax, ay, az, gx, gy, gz (big-endian)
        uint8_t imuPacket[12];
        imuPacket[0]  = (ax >> 8) & 0xFF;
        imuPacket[1]  =  ax       & 0xFF;
        imuPacket[2]  = (ay >> 8) & 0xFF;
        imuPacket[3]  =  ay       & 0xFF;
        imuPacket[4]  = (az >> 8) & 0xFF;
        imuPacket[5]  =  az       & 0xFF;
        imuPacket[6]  = (gx >> 8) & 0xFF;
        imuPacket[7]  =  gx       & 0xFF;
        imuPacket[8]  = (gy >> 8) & 0xFF;
        imuPacket[9]  =  gy       & 0xFF;
        imuPacket[10] = (gz >> 8) & 0xFF;
        imuPacket[11] =  gz       & 0xFF;

        imuChar.notify(imuPacket, sizeof(imuPacket));
      }
    }
  }
}
f(imuPacket));
      }
    }
  }
}
