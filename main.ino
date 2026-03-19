#include <OneWire.h>
#include <DallasTemperature.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define ONE_WIRE_BUS 4
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_ADDR 0x3C

#define FAN_PIN 18
#define PWM_FREQ 25000
#define PWM_RESOLUTION 8

OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

DeviceAddress sensorAddress[4];

float temp[4];
float prevTemp[4];
float maxTemp;

float setPoint = 35.0;

// PID tuned for 5V fan
float Kp = 6.0;
float Ki = 0.2;
float Kd = 1.5;

float integral = 0;
float previousError = 0;

uint8_t pwmValue = 0;
bool fanWasOff = true;

void setup() {

  Serial.begin(115200);

  sensors.begin();
  sensors.setResolution(12);

  for (int i = 0; i < 4; i++) {
    sensors.getAddress(sensorAddress[i], i);
  }

  Wire.begin(21, 22);
  display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDR);
  display.clearDisplay();
  display.setTextColor(WHITE);
  display.setTextSize(1);

  ledcAttach(FAN_PIN, PWM_FREQ, PWM_RESOLUTION);
}

void loop() {

  sensors.requestTemperatures();
  delay(750);

  maxTemp = -100;
  int hotspot = -1;

  for (int i = 0; i < 4; i++) {

    prevTemp[i] = temp[i];
    temp[i] = sensors.getTempC(sensorAddress[i]);

    if (temp[i] > maxTemp) {
      maxTemp = temp[i];
      hotspot = i;
    }
  }

  // ===== PID CONTROL =====

  float error = maxTemp - setPoint;

  if (maxTemp < 33) {
    pwmValue = 0;
    integral = 0;
    fanWasOff = true;
  }
  else {

    integral += error;
    float derivative = error - previousError;

    float output = Kp * error + Ki * integral + Kd * derivative;

    pwmValue = constrain(output, 80, 255);

    // Startup boost
    if (fanWasOff && pwmValue > 0) {
      ledcWrite(FAN_PIN, 200);
      delay(200);
      fanWasOff = false;
    }
  }

  previousError = error;

  bool overheat = false;
  if (maxTemp > 60) {
    pwmValue = 255;
    overheat = true;
  }

  ledcWrite(FAN_PIN, pwmValue);

  // ===== OLED DISPLAY =====

  display.clearDisplay();
  display.setCursor(0, 0);

  for (int i = 0; i < 4; i++) {

    display.print("Z");
    display.print(i + 1);
    display.print(":");
    display.print(temp[i], 1);
    display.print("C ");

    if (temp[i] > prevTemp[i] + 0.2)
      display.print("↑");
    else if (temp[i] < prevTemp[i] - 0.2)
      display.print("↓");
    else
      display.print("→");

    display.println();
  }

  display.print("MAX:");
  display.print(maxTemp, 1);
  display.print("C HOT:Z");
  display.print(hotspot + 1);

  if (overheat)
    display.print(" !");

  display.println();

  display.print("FAN:");
  if (pwmValue > 0)
    display.print("ON ");
  else
    display.print("OFF ");

  display.print((pwmValue * 100) / 255);
  display.println("%");

  display.display();

  // ===== SERIAL GRAPH OUTPUT =====
  // Format for Arduino Serial Plotter

  Serial.print("Z1:");
  Serial.print(temp[0]);
  Serial.print(" ");

  Serial.print("Z2:");
  Serial.print(temp[1]);
  Serial.print(" ");

  Serial.print("Z3:");
  Serial.print(temp[2]);
  Serial.print(" ");

  Serial.print("Z4:");
  Serial.print(temp[3]);
  Serial.print(" ");

  Serial.print("MAX:");
  Serial.println(maxTemp);
}