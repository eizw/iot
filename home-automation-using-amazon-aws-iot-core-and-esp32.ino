#include "secrets.h"
#include <WiFiClientSecure.h>
#include <PubSubClient.h>
#include <ArduinoJson.h>
#include "WiFi.h"

#include <ESP32Servo.h>

// AWS Publish topic
#define AWS_SENSOR_TOPIC "esp32/sensor"

// AWS Subscribe topic
#define AWS_BUZZER_TOPIC "esp32/buzzer"
#define AWS_FAN_TOPIC "esp32/fan"
#define AWS_ROOF_TOPIC "esp32/roof"

// Sensors
#define PHOTO 34
#define THERMO 35
#define ANEMO 32

// Actuators
#define SERVO 5
#define FAN 33
#define BUZZER 19

// Constants
const float minVoltage = 0.033;  // Voltage corresponding to 0 m/s
const float maxVoltage = 3.3;  // Voltage corresponding to 32.4 m/s (max speed) (when using voltage divider)
const float maxWindSpeed = 30; // Maximum wind speed in m/s

const float brightnessThreshold = 500;

// Values of sensor inputs
float b; // Brightness (Ohm)
float s; // Wind speed (m/s)
float t; // Temperature (Ohm)

// Previous values
float prevB;
float prevS;
float prevT;

// Actuator values
float fanSpeed = 0;
int roofAngle = 0;
int buzzerState = LOW;

// Servo
Servo servo;

WiFiClientSecure net = WiFiClientSecure();
PubSubClient client(net);

// Connect to AWS
void connectAWS() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.println("Connecting to Wi-Fi");

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  // Configure WiFiClientSecure to use the AWS IoT device credentials
  net.setCACert(AWS_CERT_CA);
  net.setCertificate(AWS_CERT_CRT);
  net.setPrivateKey(AWS_CERT_PRIVATE);

  // Connect to the MQTT broker on the AWS endpoint we defined earlier
  client.setServer(AWS_IOT_ENDPOINT, 8883);

  // Create a message handler
  client.setCallback(messageHandler);

  Serial.println("Connecting to AWS IOT");

  while (!client.connect(THINGNAME)) {
    Serial.print(".");
    delay(100);
  }

  if (!client.connected()) {
    Serial.println("AWS IoT Timeout!");
    return;
  }

  // Subscribe to a topic
  client.subscribe(AWS_BUZZER_TOPIC);
  client.subscribe(AWS_FAN_TOPIC);
  client.subscribe(AWS_ROOF_TOPIC);

  Serial.println("AWS IoT Connected!");
}

// Publish message to sensor endpoint
void publishMessage() {
  StaticJsonDocument<200> doc;
  doc["brightness"] = b;
  doc["temperature"] = t;
  doc["wind"] = s;
  char jsonBuffer[512];
  serializeJson(doc, jsonBuffer);  // print to client

  client.publish(AWS_SENSOR_TOPIC, jsonBuffer);
}

// Handle Subscribe message
void messageHandler(char* topic, byte* payload, unsigned int length) {
  Serial.print("incoming: ");
  Serial.println(topic);

  StaticJsonDocument<200> doc;
  deserializeJson(doc, payload);

  if ( strstr(topic, AWS_BUZZER_TOPIC) )
  {
    String Relay1 = doc["buzzerState"];
    int r1 = Relay1.toInt();
    Serial.println(r1);
    if(r1 == 1)
    {
      digitalWrite(BUZZER, HIGH);
      Serial.print("Buzzer is ON");
    }
    else if (r1 == 0)
    {
      digitalWrite(BUZZER, LOW);
      Serial.print("Buzzer is OFF");
    }
  }

  if ( strstr(topic, AWS_FAN_TOPIC) )
  {
    String Relay1 = doc["fanSpeed"];
    int r1 = Relay1.toFloat();
    Serial.println(r1);
    fanSpeed = r1;
    analogWrite(FAN, fanSpeed);
    Serial.print("Fan speed changed to: ");
    Serial.print(fanSpeed);
  }

  if ( strstr(topic, AWS_ROOF_TOPIC) )
  {
    String Relay1 = doc["roofAngle"];
    int r1 = Relay1.toFloat();
    Serial.println(r1);
    roofAngle = r1;
    servo.write(roofAngle);
    Serial.print("Roof angle changed to: ");
    Serial.print(roofAngle);
  }

  Serial.println();
}

// Actuator handlers
void handleRoof() {
  float diff = b - prevB; // Find change in brightness
  if (diff < -brightnessThreshold) {
    Serial.println("Roof closing");
    roofAngle = 90;
    servo.write(90);
    delay(1000);
  } else if (diff > brightnessThreshold) {
    roofAngle = 0;
    servo.write(0);
    delay(1000);
  }
  prevB = b;
}

void handleFan() {
  float diff = b - prevB; // Find change in brightness

  if (b < 1800) {
    fanSpeed = 100;
  } else {
    fanSpeed = 0;
  }
  analogWrite(FAN, fanSpeed);
  delay(30);
  prevB = b;
}

void handleBuzzer() {
  float diff  = s - prevS; // Find change in wind speed
  if (s - prevS > 6.0) {
    digitalWrite(BUZZER, HIGH);
  } else {
    digitalWrite(BUZZER, LOW);
  }

  prevS = s;
}

// Handle anemometer
void readWind() {
  int adcValue = analogRead(ANEMO);

  // Convert ADC value to voltage (ESP32 ADC range is 0-3.3V)
  float voltage = (adcValue / 4095.00) * 3.3;

  // Ensure the voltage is within the anemometer operating range
  if (voltage < minVoltage) {}
    voltage = minVoltage;
  } else if (voltage > maxVoltage) {
    voltage = maxVoltage;
  }

  // Map the voltage to wind speed
  s = ((voltage - minVoltage) / (maxVoltage - minVoltage)) * maxWindSpeed;
}

void setup() {
  Serial.begin(115200);
  connectAWS();

  // Setup Servo
	ESP32PWM::allocateTimer(0);
	ESP32PWM::allocateTimer(1);
	ESP32PWM::allocateTimer(2);
	ESP32PWM::allocateTimer(3);
  servo.setPeriodHertz(50);
  servo.attach(SERVO, 500,300);

  // Setup Buzzer and Fan
  pinMode(BUZZER, OUTPUT);
  pinMode(FAN, OUTPUT);

  // Set default value of actuators
  servo.write(0);
  digitalWrite(BUZZER, LOW);
  analogWrite(FAN, fanSpeed);
}

void loop() {
  b = analogRead(PHOTO);
  t = analogRead(THERMO);
  readWind();

  if (isnan(b))  // Check if any reads failed and exit early (to try again).
  {
    Serial.println(F("Failed to read from photoresistor!"));
    return;
  }

  if (isnan(t)) {
    Serial.println(F("Failed to read from thermistor!"));
    return;
  }

  if (isnan(s)) {
    Serial.println(F("Failed to read from anemometer!"));
    return;
  }

  handleRoof();
  handleBuzzer();
  handleFan();

  // Log output
  Serial.print(F("Brightness: "));
  Serial.print(b);
  Serial.print(F(" | Temperature: "));
  Serial.print(t);
  Serial.print(" | Wind Speed: ");
  Serial.print(s);
  Serial.print(" m/s");
  Serial.print(F("\n"));

  publishMessage();
  client.loop();
  delay(1000);
}