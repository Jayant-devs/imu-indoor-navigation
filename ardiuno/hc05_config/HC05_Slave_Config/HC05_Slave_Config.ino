/**
 * ============================================================================
 * Project: IMU-Based Indoor Navigation System
 * Sketch:  HC05_Slave_Config.ino
 * Purpose: Interactive AT-Command Bridge & Configuration for HC-05 SLAVE Module
 * Target:  Arduino Nano (ATmega328P @ 16 MHz, 5 V)
 * Author:  Antigravity
 * ============================================================================
 * 
 * HARDWARE CONNECTIONS:
 * -------------------
 * Arduino Nano Pin       Logic Level Converter (LLC)     HC-05 Module Pin
 * ----------------       ---------------------------     ----------------
 * 5V               <---> High Voltage (HV)               VCC (3.6V - 6V input)
 * 3.3V             <---> Low Voltage (LV)                --
 * GND              <---> Common GND                      GND
 * D10 (Soft RX)    <------------------------------------ TXD (3.3V logic)
 * D11 (Soft TX)    <---> HV1 -> LV1 (5V to 3.3V) ------> RXD (3.3V max!)
 * (None / Manual)  ------------------------------------> KEY / EN (Press button on power-up)
 * 
 * USB Connection:
 * ---------------
 * Nano Hardware UART (Pins D0/D1) is dedicated to PC USB communication.
 * Arduino IDE Serial Monitor Settings:
 *   - Baud Rate: 38400 baud
 *   - Line Ending: Both NL & CR (\r\n)
 * 
 * AT-MODE ENTRY PROCEDURE:
 * ------------------------
 * 1. Disconnect Nano USB or HC-05 VCC power.
 * 2. Press and hold the small onboard tactile switch on the HC-05 breakout board
 *    (or pull KEY/EN pin to 3.3V).
 * 3. Reconnect power while keeping the button pressed.
 * 4. Release the button after 2 seconds.
 * 5. Verify LED: Slow blink (ON for brief pulse, OFF for ~2 seconds).
 *    This confirms HC-05 is in AT Mode 1 @ fixed 38400 baud.
 * ============================================================================
 */

#include <SoftwareSerial.h>

/* Pin Definitions */
#define BT_RX_PIN   10   // Nano D10 connects to HC-05 TXD (Soft RX)
#define BT_TX_PIN   11   // Nano D11 connects to LLC HV1 -> LV1 -> HC-05 RXD (Soft TX)

/* Baud Rates */
#define PC_SERIAL_BAUD  38400   // USB Serial Monitor baud rate
#define HC05_AT_BAUD    38400   // Standard HC-05 AT Command Mode baud rate

/* SoftwareSerial instance */
SoftwareSerial btSerial(BT_RX_PIN, BT_TX_PIN); // RX, TX

void printBanner() {
    Serial.println(F("\r\n=================================================================="));
    Serial.println(F("        HC-05 BLUETOOTH MODULE CONFIGURATION - SLAVE NODE        "));
    Serial.println(F("=================================================================="));
    Serial.println(F(" Hardware Interface:"));
    Serial.println(F("   - PC Serial Monitor : Hardware Serial @ 38400 baud (Both NL & CR)"));
    Serial.println(F("   - HC-05 Interface   : SoftwareSerial D10(RX)/D11(TX) @ 38400 baud"));
    Serial.println(F("   - Level Shifter     : D11 (5V TX) -> LLC -> HC-05 RXD (3.3V)"));
    Serial.println(F("------------------------------------------------------------------"));
    Serial.println(F(" STEP 1: INSPECTION QUERY SEQUENCE (Send via Serial Monitor):"));
    Serial.println(F("   AT              -> Basic communication test (Expect: OK)"));
    Serial.println(F("   AT+VERSION?     -> Read firmware build version"));
    Serial.println(F("   AT+ADDR?        -> Read module Bluetooth MAC address  <-- WRITE THIS DOWN!"));
    Serial.println(F("   AT+ROLE?        -> Read current role (0=Slave, 1=Master)"));
    Serial.println(F("   AT+UART?        -> Read normal data baud rate (Baud,Stop,Parity)"));
    Serial.println(F("   AT+PSWD?        -> Read pairing PIN code"));
    Serial.println(F("   AT+STATE?       -> Read module operating state"));
    Serial.println(F("------------------------------------------------------------------"));
    Serial.println(F(" STEP 2: SLAVE CONFIGURATION SEQUENCE (Execute after inspection):"));
    Serial.println(F("   1. AT+ROLE=0             (Ensure module is set to Slave)"));
    Serial.println(F("   2. AT+UART=38400,0,0     (Set data baud: 38400, 1 stop bit, no parity)"));
    Serial.println(F("   3. AT+PSWD=1234          (Set pairing PIN code to 1234)"));
    Serial.println(F("   4. AT+ADDR?              (Re-verify MAC address for the Master module)"));
    Serial.println(F("------------------------------------------------------------------"));
    Serial.println(F(" * Note: Type '?' and hit enter at any time to reprint this guide."));
    Serial.println(F(" * Transparent AT bridge active. Type command and press Send...\r\n"));
}

void setup() {
    // 1. Initialize Hardware Serial for USB communication with PC
    Serial.begin(PC_SERIAL_BAUD);
    while (!Serial && millis() < 2000); // Wait for USB connection on 32u4/SAMD if needed

    // 2. Initialize SoftwareSerial for HC-05 communication in AT Mode
    btSerial.begin(HC05_AT_BAUD);

    // 3. Display diagnostic instructions
    printBanner();
}

void loop() {
    // 1. Forward incoming responses from HC-05 to PC Serial Monitor
    while (btSerial.available()) {
        char inByte = (char)btSerial.read();
        Serial.write(inByte);
    }

    // 2. Forward outgoing commands from PC Serial Monitor to HC-05
    while (Serial.available()) {
        char outByte = (char)Serial.read();

        // Check for quick help trigger
        if (outByte == '?') {
            printBanner();
            // Flush any remaining newline characters from the buffer
            while (Serial.available()) Serial.read();
            break;
        }

        btSerial.write(outByte);
    }
}

