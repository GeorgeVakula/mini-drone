#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

#define I2C_SDA 8
#define I2C_SCL 9
#define MPU_ADDR 0x68

const char* ssid = "MiniDrone_IMU";
const char* password = "12345678";

WebServer server(80);

struct ImuData {
  int16_t ax, ay, az;
  int16_t gx, gy, gz;
  float roll;
  float pitch;
};

ImuData imu;

void setupIMU() {
  Wire.begin(I2C_SDA, I2C_SCL);

  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x6B);      // PWR_MGMT_1
  Wire.write(0x00);      // wake up
  Wire.endTransmission();

  delay(100);
}

void readIMU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, 14);

  if (Wire.available() == 14) {
    imu.ax = Wire.read() << 8 | Wire.read();
    imu.ay = Wire.read() << 8 | Wire.read();
    imu.az = Wire.read() << 8 | Wire.read();

    Wire.read(); Wire.read(); // temperature skip

    imu.gx = Wire.read() << 8 | Wire.read();
    imu.gy = Wire.read() << 8 | Wire.read();
    imu.gz = Wire.read() << 8 | Wire.read();

    float axg = imu.ax / 16384.0;
    float ayg = imu.ay / 16384.0;
    float azg = imu.az / 16384.0;

    imu.roll  = atan2(ayg, azg) * 57.2958;
    imu.pitch = atan2(-axg, sqrt(ayg * ayg + azg * azg)) * 57.2958;
  }
}

void handleRoot() {
  server.send(200, "text/plain",
    "MiniDrone IMU WiFi server\nUse /data for live IMU data\n");
}

void handleData() {
  readIMU();

  String response = "";
  response += "ax=" + String(imu.ax) + "\n";
  response += "ay=" + String(imu.ay) + "\n";
  response += "az=" + String(imu.az) + "\n";
  response += "gx=" + String(imu.gx) + "\n";
  response += "gy=" + String(imu.gy) + "\n";
  response += "gz=" + String(imu.gz) + "\n";
  response += "roll=" + String(imu.roll, 2) + "\n";
  response += "pitch=" + String(imu.pitch, 2) + "\n";

  server.send(200, "text/plain", response);
}

void setup() {
  Serial.begin(115200);
  delay(500);

  setupIMU();

  WiFi.softAP(ssid, password);

  server.on("/", handleRoot);
  server.on("/data", handleData);
  server.begin();

  Serial.println("WiFi AP started");
  Serial.print("SSID: ");
  Serial.println(ssid);
  Serial.println("Open: http://192.168.4.1/data");
}

void loop() {
  server.handleClient();
}
