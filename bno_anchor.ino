#include <Wire.h>
#include <Adafruit_BNO08x.h>

#define SDA_PIN 21
#define SCL_PIN 22
#define BNO08X_RESET -1   // Not used for I2C

Adafruit_BNO08x bno(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

float headingOffset = 0.0;
bool offsetSet = false;

float wrapTo180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Convert quaternion to heading (yaw)
float quatToHeadingDeg(const sh2_RotationVectorWAcc_t &rv) {
  float r = rv.real;
  float i = rv.i;
  float j = rv.j;
  float k = rv.k;

  float t3 = 2.0f * (r * k + i * j);
  float t4 = 1.0f - 2.0f * (j * j + k * k);
  float yaw = atan2f(t3, t4);   // radians
  float deg = yaw * 180.0f / PI;

  if (deg < 0) deg += 360.0f;
  return deg;
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("Starting BNO085 heading reader with zeroing...");

  Wire.begin(SDA_PIN, SCL_PIN);
  delay(50);

  // Use the known address for this board (change if yours is 0x4B)
  if (!bno.begin_I2C(0x4A, &Wire)) {
    Serial.println("ERROR: BNO085 not responding at 0x4A");
    while (1) { delay(1000); }
  }

  if (!bno.enableReport(SH2_ROTATION_VECTOR)) {
    Serial.println("ERROR: Could not enable rotation vector");
    while (1) { delay(1000); }
  }

  Serial.println("BNO085 ready. Point forward and press 'z' to zero.");
}

void loop() {
  // Handle serial input for zero at ANY time
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'z') {
      // On next valid heading read, we’ll set offset there
      offsetSet = false;  // force re-zero on next sample
      Serial.println("Zero requested. Hold sensor facing FORWARD...");
    }
  }

  if (bno.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
      float heading = quatToHeadingDeg(sensorValue.un.rotationVector); // 0–360

      // If offset not set yet, use current heading as "forward"
      if (!offsetSet) {
        headingOffset = heading;
        offsetSet = true;
        Serial.print("Zero set at RAW heading = ");
        Serial.print(headingOffset, 2);
        Serial.println(" deg");
      }

      // Relative heading: 0° = forward direction at zero time
      float relHeading = wrapTo180(heading - headingOffset);

      // *** This is the ONLY line your Python needs ***
      Serial.print("HEADING: ");
      Serial.println(relHeading, 2);
    }
  }

  delay(20);  // ~50 Hz
}





