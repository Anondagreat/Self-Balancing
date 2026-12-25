// Minimal MPU6050 calibration + save to EEPROM
// Uses Jeff Rowberg's MPU6050_6Axis_MotionApps20 library
// Upload -> place device flat -> power/reset -> calibration runs and is saved.

#include <Wire.h>
#include <EEPROM.h>
#include "MPU6050_6Axis_MotionApps20.h"

MPU6050 mpu(0x69);

// Offsets to compute and save
float ax_offset = 0.0f, ay_offset = 0.0f, az_offset = 0.0f;
float y_offset = 0.0f, p_offset = 0.0f, r_offset = 0.0f;

// DMP / FIFO
bool dmpReady = false;
uint16_t packetSize = 0;
uint16_t fifoCount = 0;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

const int eeAddress = 0; // start address to store floats (6 * sizeof(float) used)

void saveCalibrationToEEPROM() {
  EEPROM.put(eeAddress + 0 * sizeof(float), ax_offset);
  EEPROM.put(eeAddress + 1 * sizeof(float), ay_offset);
  EEPROM.put(eeAddress + 2 * sizeof(float), az_offset);
  EEPROM.put(eeAddress + 3 * sizeof(float), y_offset);
  EEPROM.put(eeAddress + 4 * sizeof(float), p_offset);
  EEPROM.put(eeAddress + 5 * sizeof(float), r_offset);
  Serial.println("Calibration saved to EEPROM.");
}

void calibrateAndSave() {
  Serial.println("=== CALIBRATION START ===");
  Serial.println("Keep the device perfectly still in your desired 'flat' orientation.");

  // --- Accel calibration (average N samples) ---
  const int Nacc = 2000;
  long long ax_sum = 0, ay_sum = 0, az_sum = 0;
  int16_t axRaw, ayRaw, azRaw;
  for (int i = 0; i < Nacc; i++) {
    mpu.getAcceleration(&axRaw, &ayRaw, &azRaw);
    ax_sum += (long long)axRaw;
    ay_sum += (long long)ayRaw;
    az_sum += (long long)azRaw;
    delay(10);
  }
  ax_offset = (float)ax_sum / (float)Nacc;
  ay_offset = (float)ay_sum / (float)Nacc;
  az_offset = (float)az_sum / (float)Nacc;

  Serial.print("Acc offsets (raw units): ");
  Serial.print(ax_offset); Serial.print(", ");
  Serial.print(ay_offset); Serial.print(", ");
  Serial.println(az_offset);

  // --- YPR calibration via DMP (average M packets) ---
  const int Mypr = 500;
  int got = 0;
  y_offset = p_offset = r_offset = 0.0f;

  unsigned long start = millis();
  while (got < Mypr && (millis() - start) < 5000) { // timeout ~5s in case of issues
    fifoCount = mpu.getFIFOCount();
    if (fifoCount >= packetSize) {
      // Read a packet
      mpu.getFIFOBytes(fifoBuffer, packetSize);

      // Extract quaternion, gravity and YPR
      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

      y_offset += ypr[0];
      p_offset += ypr[1];
      r_offset += ypr[2];

      got++;
    } else {
      delay(5);
    }
  }

  if (got == 0) {
    Serial.println("Warning: No DMP packets received for YPR calibration. YPR offsets set to 0.");
    y_offset = p_offset = r_offset = 0.0f;
  } else {
    y_offset /= (float)got;
    p_offset /= (float)got;
    r_offset /= (float)got;
    Serial.print("YPR offsets (radians): ");
    Serial.print(y_offset); Serial.print(", ");
    Serial.print(p_offset); Serial.print(", ");
    Serial.println(r_offset);
  }

  // Save to EEPROM
  saveCalibrationToEEPROM();

  Serial.println("=== CALIBRATION DONE ===");
}

void setup() {
  Serial.begin(115200);
  Wire.begin();
  delay(100);

  mpu.initialize();
  if (!mpu.testConnection()) {
    Serial.println("MPU6050 connection failed. Halt.");
    while (1) { delay(100); }
  }

  if (mpu.dmpInitialize() != 0) {
    Serial.println("DMP init failed. Halt.");
    while (1) { delay(100); }
  }

  mpu.setDMPEnabled(true);
  dmpReady = true;
  packetSize = mpu.dmpGetFIFOPacketSize();

  // Run calibration once at startup (place device flat before power/reset)
  calibrateAndSave();

  // Done: stop here (you can modify to continue running your app)
  Serial.println("Calibration saved. Entering idle loop.");
}

void loop() {
  // idle - calibration already saved. Replace with your normal code if needed.
  delay(1000);
}
