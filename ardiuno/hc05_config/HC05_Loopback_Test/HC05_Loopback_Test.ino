/**
 * ============================================================================
 * Project: IMU-Based Indoor Navigation System
 * Sketch:  HC05_Loopback_Test.ino
 * Purpose: Transparent Bidirectional Communication Test between Paired HC-05s
 * Target:  Arduino Nano (ATmega328P @ 16 MHz, 5 V)
 * Author:  Antigravity
 * ============================================================================
 * 
 * SETUP & WIRING:
 * ---------------
 * Nano Pin               Logic Level Converter (LLC)     HC-05 Pin
 * --------               ---------------------------     ---------
 * 5V               <---> High Voltage (HV)               VCC
 * 3.3V             <---> Low Voltage (LV)                --
 * GND              <---> Common GND                      GND
 * D10 (Soft RX)    <------------------------------------ TXD
 * D11 (Soft TX)    <---> HV1 -> LV1 -------------------> RXD
 * (KEY pin left FLOATING or LOW for normal Data Mode)
 * 
 * HOW TO TEST:
 * ------------
 * 1. Ensure both HC-05 modules were configured and paired in AT mode.
 * 2. Power on both modules normally (DO NOT press button; KEY pin LOW).
 * 3. Wait 2-3 seconds for modules to auto-connect (LEDs double-flash every 2s).
 * 4. This sketch runs on the Nano connected to one of the HC-05 modules.
 * 5. Open Serial Monitor @ 38400 baud.
 *    - Type any text in Serial Monitor and press Send: It will be transmitted over Bluetooth!
 *    - Any text received from the remote module will be printed here.
 *    - An optional periodic heartbeat (PING) can be enabled to verify link continuity.
 * ============================================================================
 */

#include <SoftwareSerial.h>

#define BT_RX_PIN   10
#define BT_TX_PIN   11

#define PC_SERIAL_BAUD  38400
#define HC05_DATA_BAUD  38400   // Configured normal data baud rate

SoftwareSerial btSerial(BT_RX_PIN, BT_TX_PIN);

unsigned long lastPingTime = 0;
uint32_t pingCounter = 0;
bool autoPingEnabled = true;

void setup() {
    Serial.begin(PC_SERIAL_BAUD);
    while (!Serial && millis() < 2000);

    btSerial.begin(HC05_DATA_BAUD);

    Serial.println(F("\r\n============================================================"));
    Serial.println(F("         HC-05 TRANSPARENT WIRELESS UART LINK TEST         "));
    Serial.println(F("============================================================"));
    Serial.println(F(" Serial Monitor : 38400 baud (Both NL & CR)"));
    Serial.println(F(" Bluetooth Port : SoftwareSerial (D10 RX, D11 TX) @ 38400 baud"));
    Serial.println(F(" Commands:"));
    Serial.println(F("   - Type text and press Enter to transmit to remote node."));
    Serial.println(F("   - Type '!p' to toggle automatic 1-second PING heartbeat."));
    Serial.println(F("============================================================\r\n"));
}

void loop() {
    // 1. Receive data from Remote HC-05 -> Print to Serial Monitor
    if (btSerial.available()) {
        Serial.print(F("[RX from BT] "));
        while (btSerial.available()) {
            char c = (char)btSerial.read();
            Serial.write(c);
        }
    }

    // 2. Read user input from Serial Monitor -> Transmit over Bluetooth
    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        input.trim();

        if (input.equalsIgnoreCase("!p")) {
            autoPingEnabled = !autoPingEnabled;
            Serial.print(F("[LOCAL] Auto-PING is now: "));
            Serial.println(autoPingEnabled ? F("ENABLED") : F("DISABLED"));
        } else if (input.length() > 0) {
            Serial.print(F("[TX to BT] "));
            Serial.println(input);
            btSerial.println(input);
        }
    }

    // 3. Periodic heartbeat test (if enabled)
    if (autoPingEnabled && (millis() - lastPingTime >= 1000)) {
        lastPingTime = millis();
        pingCounter++;
        btSerial.print(F("PING #"));
        btSerial.println(pingCounter);
        Serial.print(F("[HEARTBEAT SENT] PING #"));
        Serial.println(pingCounter);
    }
}

