#include <SoftwareSerial.h>

// NodeMCU D5 (GPIO14) = RX, D6 (GPIO12) = TX
SoftwareSerial BTSerial(14, 12); 

void setup() {
  Serial.begin(9600);      // Matches PC Serial Monitor
  BTSerial.begin(38400);   // HC-05 AT Mode is strictly 38400 baud
  Serial.println("Ready for AT Commands...");
}

void loop() {
#include "BluetoothSerial.h"

BluetoothSerial SerialBT;

uint8_t hc05Address[6] = {
    0x00, 0x00, 0x13, 0x01, 0xAF, 0x06
};

const char *HC05_PIN = "1234";

unsigned long lastAttempt = 0;

void setup()
{
    Serial.begin(115200);
    delay(1000);

    Serial.println("\nESP32 - HC05 SPP Test");

    if (!SerialBT.begin("ESP32_Master", true))
    {
        Serial.println("Bluetooth initialization failed!");
        while (true);
    }

    SerialBT.setPin(HC05_PIN, 4);

    Serial.println("Bluetooth initialized.");
    Serial.println("Waiting to connect to HC-05...");
}

void loop()
{
    if (!SerialBT.connected())
    {
        if (millis() - lastAttempt >= 3000)
        {
            lastAttempt = millis();

            Serial.println("Connecting...");

            if (SerialBT.connect(hc05Address))
            {
                Serial.println("HC-05 CONNECTED!");
            }
            else
            {
                Serial.println("Connection failed.");
            }
        }

        return;
    }

    while (Serial.available())
    {
        SerialBT.write(Serial.read());
    }

    while (SerialBT.available())
    {
        Serial.write(SerialBT.read());
    }
}

  // Forward from HC-05 to PC
  if (BTSerial.available()) {
    Serial.write(BTSerial.read());
  }
  // Forward from PC to HC-05
  if (Serial.available()) {
    BTSerial.write(Serial.read());
  }
}
