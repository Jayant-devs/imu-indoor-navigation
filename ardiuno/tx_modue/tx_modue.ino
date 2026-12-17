/**
 * ============================================================================
 * Project: IMU-BASED INDOOR NAVIGATION SYSTEM WITH SENSOR FUSION
 * Node:    Transmitter (TX) Node
 * MCU:     Arduino Nano (ATmega328P @ 16 MHz)
 * Sensors: MPU-6050 (6-DOF IMU) via I2C
 * Inputs:  2x Tactile Switches on PCB (Calibration & Tare/Reset)
 * RF:      WS-TX01 (433.92 MHz ASK Transmitter) via VirtualWire
 * ============================================================================
 * 
 * Hardware Wiring:
 * ----------------
 * Arduino Nano       MPU-6050 (6-DOF IMU)
 * ------------       --------------------
 * 5V           <---> VCC
 * GND          <---> GND
 * A4 (SDA)     <---> SDA
 * A5 (SCL)     <---> SCL
 * 
 * Arduino Nano       WS-TX01 (433 MHz Transmitter)
 * ------------       ------------------------------
 * 5V           <---> VCC
 * GND          <---> GND
 * D12          <---> DATA / ATAD
 * (Antenna)    <---> ~17.3 cm straight wire soldered to ANT pad
 * 
 * Arduino Nano       PCB Switches (Active LOW with internal pull-ups)
 * ------------       ------------------------------------------------
 * D2           <---> Switch 1 (Calibration / 6-Face Step) -> Button to GND
 * D3           <---> Switch 2 (Tare / Zero / Reset Mode)  -> Button to GND
 * ============================================================================
 */

#include <Wire.h>
// #include "VirtualWire.h" // [DEPRECATED] 433 MHz VirtualWire library archived in ardiuno/archive_rf/

/* Pin Definitions */
#define SW1_PIN         2       // Switch 1: Interactive Calibration / Step Advance
#define SW2_PIN         3       // Switch 2: Tare / Zero / Reset Mode
// #define TX_PIN       12      // [DEPRECATED] 433 MHz RF transmitter pin
#define LED_PIN         13      // Onboard LED (indicates activity)
// #define DEBUG_PIN    11      // [DEPRECATED] D11 RF debug probe (now allocated for HC-05 Soft TX)

/* MPU-6050 Registers */
#define MPU_ADDR        0x68    // I2C 7-bit address (AD0 low)
#define REG_SMPLRT_DIV  0x19
#define REG_CONFIG      0x1A
#define REG_GYRO_CONFIG 0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT  0x3B
#define REG_PWR_MGMT_1  0x6B
#define REG_WHO_AM_I    0x75

/* RF Transmission Baud Rate: 2000 bps is optimal for range & stability on 433 MHz ASK */
#define RF_BAUDRATE     2000

/* Packet sync magic byte */
#define PKT_MAGIC       0xAA

/* Button bitmasks */
#define BTN_SW1_MASK    (1 << 0)
#define BTN_SW2_MASK    (1 << 1)

/**
 * Packed binary packet structure (17 bytes total)
 * Transmits raw 16-bit sensor data and 2-switch hardware states to the STM32 processing node.
 */
#pragma pack(push, 1)
typedef struct {
    uint8_t  magic;     // 0xAA: Packet identification / start marker
    uint8_t  seq;       // Rolling sequence number (0-255) for packet loss detection
    uint8_t  buttons;   // Bit 0: SW1 (Calib), Bit 1: SW2 (Tare/Zero)
    int16_t  ax;        // Raw Accelerometer X
    int16_t  ay;        // Raw Accelerometer Y
    int16_t  az;        // Raw Accelerometer Z
    int16_t  temp;      // Raw Temperature
    int16_t  gx;        // Raw Gyroscope X
    int16_t  gy;        // Raw Gyroscope Y
    int16_t  gz;        // Raw Gyroscope Z
} ImuPacket_t;
#pragma pack(pop)

/* Global state */
static ImuPacket_t tx_packet;
static uint8_t packet_counter = 0;

/* Helper: Write single register */
void MPU6050_WriteReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

/* Helper: Read single register */
uint8_t MPU6050_ReadReg(uint8_t reg) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.endTransmission(false);
    Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)1);
    return Wire.available() ? Wire.read() : 0;
}

/* Initialize MPU-6050 */
bool MPU6050_Init() {
    // 1. Verify WHO_AM_I (expected 0x68)
    uint8_t id = MPU6050_ReadReg(REG_WHO_AM_I);
    if (id != 0x68) {
        Serial.print(F("[ERROR] MPU-6050 not found! WHO_AM_I = 0x"));
        Serial.println(id, HEX);
        return false;
    }

    // 2. Wake up device and select PLL with X-axis gyro reference
    MPU6050_WriteReg(REG_PWR_MGMT_1, 0x01);
    delay(10);

    // 3. Configure Digital Low Pass Filter (DLPF = 44 Hz, matches STM32 node)
    MPU6050_WriteReg(REG_CONFIG, 0x03);

    // 4. Sample rate divider: 1 kHz / (1 + 4) = 200 Hz
    MPU6050_WriteReg(REG_SMPLRT_DIV, 4);

    // 5. Accelerometer Full Scale Range: +/- 2g (16384 LSB/g)
    MPU6050_WriteReg(REG_ACCEL_CONFIG, 0x00);

    // 6. Gyroscope Full Scale Range: +/- 250 dps (131.0 LSB/dps)
    MPU6050_WriteReg(REG_GYRO_CONFIG, 0x00);

    return true;
}

/* Read 14-byte burst data from MPU-6050 */
bool MPU6050_ReadBurst(ImuPacket_t *pkt) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(REG_ACCEL_XOUT);
    if (Wire.endTransmission(false) != 0) {
        return false;
    }

    if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)14) != 14) {
        return false;
    }

    pkt->ax   = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->ay   = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->az   = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->temp = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->gx   = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->gy   = (int16_t)((Wire.read() << 8) | Wire.read());
    pkt->gz   = (int16_t)((Wire.read() << 8) | Wire.read());

    return true;
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    // Configure 2 PCB switches with internal pull-ups (Buttons connect pin to GND)
    pinMode(SW1_PIN, INPUT_PULLUP);
    pinMode(SW2_PIN, INPUT_PULLUP);

    Serial.begin(115200);
    while (!Serial && millis() < 2000);

    Serial.println(F("\r\n======================================================="));
    Serial.println(F("   IMU INDOOR NAVIGATION - TRANSMITTER NODE (TX)      "));
    Serial.println(F("   Hardware: Arduino Nano + MPU-6050 + 2 Switches     "));
    Serial.println(F("   RF: WS-TX01 (433.92 MHz ASK) on Pin D12            "));
    Serial.println(F("   SW1 (D2): Calibration | SW2 (D3): Tare / Zero      "));
    Serial.println(F("======================================================="));

    // 1. Initialize I2C Bus at 400 kHz Fast Mode
    Wire.begin();
    Wire.setClock(400000L);

    // 2. Initialize MPU-6050
    Serial.print(F("[INFO] Initializing MPU-6050... "));
    while (!MPU6050_Init()) {
        Serial.println(F("Failed! Retrying in 1s (check A4/A5 wiring)..."));
        digitalWrite(LED_PIN, HIGH);
        delay(500);
        digitalWrite(LED_PIN, LOW);
        delay(500);
    }
    Serial.println(F("OK!"));

    // 3. 433 MHz RF Initialization (Archived - migrating to HC-05 Bluetooth)
    // Legacy VirtualWire calls removed to decouple RF hardware.
    Serial.println(F("[INFO] 433 MHz RF decoupled. Ready for Bluetooth HC-05 integration."));
    Serial.println(F("[INFO] TX Node sampling IMU data..."));
    Serial.println(F("Seq\tSW1\tSW2\tAx_raw\tAy_raw\tAz_raw\tGx_raw\tGy_raw\tGz_raw\tTemp(C)"));
}

void loop() {
    // 1. Sample PCB switches (Active LOW)
    uint8_t btn_state = 0;
    if (digitalRead(SW1_PIN) == LOW) {
        btn_state |= BTN_SW1_MASK;
    }
    if (digitalRead(SW2_PIN) == LOW) {
        btn_state |= BTN_SW2_MASK;
    }

    // 2. Read fresh 14-byte raw IMU data from MPU-6050
    if (MPU6050_ReadBurst(&tx_packet)) {
        tx_packet.magic   = PKT_MAGIC;
        tx_packet.seq     = packet_counter++;
        tx_packet.buttons = btn_state;
        // LED activity indicator
        digitalWrite(LED_PIN, (btn_state != 0) ? HIGH : LOW);

        // [NOTE] Wireless transmission decoupled for HC-05 Bluetooth transition.
        // IMU data continues to sample and stream over Serial monitor below.

        // 3. Serial Debug Output (every ~200ms or 4 packets)
        if (tx_packet.seq % 4 == 0) {
            float temp_c = ((float)tx_packet.temp / 340.0f) + 36.53f;

            Serial.print(F("#"));
            Serial.print(tx_packet.seq);
            Serial.print(F("\t"));
            Serial.print((btn_state & BTN_SW1_MASK) ? F("ON") : F("--"));
            Serial.print(F("\t"));
            Serial.print((btn_state & BTN_SW2_MASK) ? F("ON") : F("--"));
            Serial.print(F("\t"));
            Serial.print(tx_packet.ax);
            Serial.print(F("\t"));
            Serial.print(tx_packet.ay);
            Serial.print(F("\t"));
            Serial.print(tx_packet.az);
            Serial.print(F("\t"));
            Serial.print(tx_packet.gx);
            Serial.print(F("\t"));
            Serial.print(tx_packet.gy);
            Serial.print(F("\t"));
            Serial.print(tx_packet.gz);
            Serial.print(F("\t"));
            Serial.println(temp_c, 1);
        }
    } else {
        Serial.println(F("[WARN] I2C read error from MPU-6050!"));
        delay(50);
    }

    // Inter-packet pacing delay (prevents RF saturation)
    delay(20);
}
