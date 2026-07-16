#include <Arduino.h>
#include "PinDefinitions.h"
#include "Config.h"
#include "Defaults.h"
#include "GlobalVariables.h"
#include "MotorControl.h"
#include "Sensor.h"
#include "Wire.h"
#include "FastLED.h"

// Include ArduinoJson only when bluetooth logging / tuning is enabled.
#if BLUETOOTH_LOGGING_ENABLED == 1 || BLUETOOTH_TUNING_ENABLED == 1
#include <ArduinoJson.h>

#define TX_DOC_MAX_DATA_LEN 256
#define RX_DOC_MAX_DATA_LEN 192

#if USE_INBUILT_BLUETOOTH == 1
#include <BluetoothSerial.h>
#endif
#endif

// ─── Convenience macros ───────────────────────────────────────────────────
// Mid-sensor groups extracted from the 16-bit sensor word (after inversion).
// Bit 13 = s1 (leftmost), bit 2 = s12 (rightmost).
#define MID_8_SENSORS_HIGH (s3 == 1 && s4 == 1 && s5 == 1 && s6 == 1 && s7 == 1 && s8 == 1 && s9 == 1 && s10 == 1)
#define MID_8_SENSORS_LOW  (s3 == 0 && s4 == 0 && s5 == 0 && s6 == 0 && s7 == 0 && s8 == 0 && s9 == 0 && s10 == 0)

#define MID_6_SENSORS_HIGH (s4 == 1 && s5 == 1 && s6 == 1 && s7 == 1 && s8 == 1 && s9 == 1)
#define MID_6_SENSORS_LOW  (s4 == 0 && s5 == 0 && s6 == 0 && s7 == 0 && s8 == 0 && s9 == 0)

// ─── Variable definitions ─────────────────────────────────────────────────
#if BLUETOOTH_LOGGING_ENABLED == 1
StaticJsonDocument<TX_DOC_MAX_DATA_LEN> txDoc;
#endif
#if BLUETOOTH_TUNING_ENABLED == 1
StaticJsonDocument<RX_DOC_MAX_DATA_LEN> rxDoc;
#endif

int Kp             = DEFAULT_KP;
int Ki             = DEFAULT_KI;
int Kd             = DEFAULT_KD;
int baseMotorSpeed = DEFAULT_MOTOR_SPEED;
int loopDelay      = DEFAULT_LOOP_DELAY;
int error          = 0;
int leftMotorOffset  = 0;
int rightMotorOffset = 0;
int P = 0;
int I = 0;
int D = 0;
int error_dir     = 0;
int previousError = 0;
int PID_value     = 0;

// Updated automatically when INVERSION_ENABLED == 1 (see Sensor.cpp).
uint8_t trackType = BLACK_LINE_WHITE_TRACK;

CRGB leds[NUM_LEDS];

#if ((BLUETOOTH_LOGGING_ENABLED == 1 || BLUETOOTH_TUNING_ENABLED == 1) && USE_INBUILT_BLUETOOTH == 1)
BluetoothSerial SerialBT;
#endif

// ─── Indication helpers ───────────────────────────────────────────────────
void indicateInversionOn()
{
    leds[0] = CRGB(255, 0, 0);
    leds[1] = CRGB(255, 0, 0);
    FastLED.show();
}

void indicateInversionOff()
{
    leds[0] = CRGB(0, 0, 0);
    leds[1] = CRGB(0, 0, 0);
    FastLED.show();
}

void indicateOn()
{
    digitalWrite(BUZZER,    HIGH);
    digitalWrite(BLUE_LED,  HIGH);
    leds[2] = CRGB(80, 0, 255);
    leds[3] = CRGB(80, 0, 255);
    leds[4] = CRGB(80, 0, 255);
    leds[5] = CRGB(80, 0, 255);
    FastLED.show();
}

void indicateOff()
{
    digitalWrite(BUZZER,   LOW);
    digitalWrite(BLUE_LED, LOW);
    leds[2] = CRGB(0, 0, 0);
    leds[3] = CRGB(0, 0, 0);
    leds[4] = CRGB(0, 0, 0);
    leds[5] = CRGB(0, 0, 0);
    FastLED.show();
}

// ─── readSensors ──────────────────────────────────────────────────────────
/**
 * Step 1 of the main loop.
 * - Reads all 12 sensors via the shift-register chain.
 * - Calculates the weighted-centroid error.
 * - Tracks which side of the array last saw the line (error_dir).
 * - Triggers checkpoint / inversion indication.
 * - Handles stop-patch detection and the "fell off the line" condition.
 */
void readSensors()
{
    uint16_t sensorData = getSensorReadings();
    error = getCalculatedError(sensorData, 0);

    // Unpack individual sensor bits (bit 13 = s1 leftmost, bit 2 = s12 rightmost).
    int s1  = (sensorData & (1 << 13)) >> 13;
    int s2  = (sensorData & (1 << 12)) >> 12;
    int s3  = (sensorData & (1 << 11)) >> 11;
    int s4  = (sensorData & (1 << 10)) >> 10;
    int s5  = (sensorData & (1 <<  9)) >>  9;
    int s6  = (sensorData & (1 <<  8)) >>  8;
    int s7  = (sensorData & (1 <<  7)) >>  7;
    int s8  = (sensorData & (1 <<  6)) >>  6;
    int s9  = (sensorData & (1 <<  5)) >>  5;
    int s10 = (sensorData & (1 <<  4)) >>  4;
    int s11 = (sensorData & (1 <<  3)) >>  3;
    int s12 = (sensorData & (1 <<  2)) >>  2;

    // Update the recovery-spin direction from the outermost sensors.
    if (s1 != s12)
        error_dir = s1 - s12;

    // Checkpoint: all 6 middle sensors activated simultaneously.
    if (MID_6_SENSORS_HIGH)
        indicateOn();
    else
        indicateOff();

    // BUG FIX: the original code referenced the undefined variable `isInverted`.
    // The correct variable is `trackType`.
    if (trackType == WHITE_LINE_BLACK_TRACK)
        indicateInversionOn();
    else
        indicateInversionOff();

    // ── Complete line loss ─────────────────────────────────────────────────
    if (sensorData == 0b0000000000000000)
    {
        // Steer the recovery spin in the direction the line was last seen.
        if      (error_dir < 0) error =      OUT_OF_LINE_ERROR_VALUE;
        else if (error_dir > 0) error = -1 * OUT_OF_LINE_ERROR_VALUE;
        // If error_dir == 0 (straight), keep the last PID error so the robot
        // holds course while looking for the line again.
    }

    // ── Stop-patch detection ───────────────────────────────────────────────
    // BUG FIX: was STOP_CHECK_DELAY = 1 ms, which gives no meaningful travel.
    // Now uses 60 ms (see Defaults.h).
    //
    // BUG FIX: stop detection must respect the current track polarity.
    // On a normal (black-line) track the stop patch is a wide black region;
    // getSensorReadings() inverts the raw reading so the patch appears as all-1s.
    // On an inverted (white-line) track, stop patches are not expected, so we
    // guard the check with a trackType condition.
    else if (trackType == BLACK_LINE_WHITE_TRACK &&
             sensorData == 0b0011111111111100)
    {
        // Move forward briefly to confirm this isn't a transient wide-curve reading.
        moveStraight(baseMotorSpeed, baseMotorSpeed);
        delay(STOP_CHECK_DELAY);

        uint16_t sensorDataAgain = getSensorReadings();
        if (sensorDataAgain == 0b0011111111111100)
        {
            indicateOff();
            shortBrake(1000);
            stop();
            delay(10000);
        }
    }

#if BLUETOOTH_LOGGING_ENABLED == 1
#if USE_SERIAL_BLUETOOTH == 1
    char ss[16];
    sprintf(ss, "" TWELVE_BIT_SENSOR_PATTERN, TO_TWELVE_BIT_SENSOR_PATTERN(sensorData));
    Serial.print(F("I|Readings : "));
    Serial.print(String(ss));
    Serial.print(F(" | Error : "));
    Serial.print(error);
    Serial.print(F(" | Inv : "));
    // BUG FIX: original code: `isInverted` (undefined). Corrected to `trackType`.
    Serial.println(trackType == WHITE_LINE_BLACK_TRACK
                   ? F("WHITE_LINE_BLACK_TRACK")
                   : F("BLACK_LINE_WHITE_TRACK"));
#endif

#if USE_INBUILT_BLUETOOTH == 1
    SerialBT.printf("I|Readings : " TWELVE_BIT_SENSOR_PATTERN "| Error : %d | Inv :  %s\n",
                    TO_TWELVE_BIT_SENSOR_PATTERN(sensorData),
                    error,
                    trackType == WHITE_LINE_BLACK_TRACK
                    ? "WHITE_LINE_BLACK_TRACK"
                    : "BLACK_LINE_WHITE_TRACK");
#endif
#endif
}

// ─── calculatePID ─────────────────────────────────────────────────────────
/**
 * Step 2: compute the PID correction value from the current error.
 *
 * BUG FIX – integral handling:
 *   The original code zeroed I whenever error == 0, which stops the integral
 *   from contributing when the robot is momentarily centred.  Standard practice
 *   is to keep I accumulating and rely on the constrain() for anti-windup.
 *   Ki defaults to 0, so this only matters if the user tunes Ki > 0.
 */
void calculatePID()
{
    P = error;

    // Accumulate integral; reset only when the error crosses zero (sign change)
    // to prevent windup on long curves without freezing at zero.
    if ((error > 0 && previousError < 0) || (error < 0 && previousError > 0))
        I = 0;                     // sign change: clear windup
    else
        I = I + error;             // standard accumulation

    I = constrain(I, -200, 200);  // anti-windup clamp

    D         = error - previousError;
    PID_value = (Kp * P) + (Ki * I) + (Kd * D);
    PID_value = constrain(PID_value, -255, 255);
    previousError = error;
}

// ─── controlMotors ────────────────────────────────────────────────────────
/**
 * Step 3: translate PID_value into individual wheel speeds.
 *
 * When OUT_OF_LINE_ERROR_VALUE is set, the robot spins CW or CCW until any
 * sensor reads the line again (isOutOfLine returns 0).
 * For Techtrix, isOutOfLine now returns 0 for ANY non-zero sensor reading,
 * so recovery exits as soon as a single sensor sees the line.
 */
void controlMotors()
{
    if (error == OUT_OF_LINE_ERROR_VALUE)
    {
#if BLUETOOTH_LOGGING_ENABLED == 1 && USE_SERIAL_BLUETOOTH == 1
        Serial.println(F("E|Turning Clockwise"));
#endif
#if BLUETOOTH_LOGGING_ENABLED == 1 && USE_INBUILT_BLUETOOTH == 1
        SerialBT.println(F("E|Turning Clockwise"));
#endif

#if BRAKING_ENABLED == 1
        shortBrake(BRAKE_DURATION_MILLIS);
#endif
        uint16_t sensorReadings = getSensorReadings();
        while (isOutOfLine(sensorReadings))
        {
            turnCW(baseMotorSpeed - leftMotorOffset,
                   baseMotorSpeed - rightMotorOffset);
            sensorReadings = getSensorReadings();
        }

#if GAPS_ENABLED == 1
        error_dir = 0;
#endif
    }
    else if (error == (-1 * OUT_OF_LINE_ERROR_VALUE))
    {
#if BLUETOOTH_LOGGING_ENABLED == 1 && USE_SERIAL_BLUETOOTH == 1
        Serial.println(F("E|Turning Counter-Clockwise"));
#endif
#if BLUETOOTH_LOGGING_ENABLED == 1 && USE_INBUILT_BLUETOOTH == 1
        SerialBT.println(F("E|Turning Counter-Clockwise"));
#endif

#if BRAKING_ENABLED == 1
        shortBrake(BRAKE_DURATION_MILLIS);
#endif
        uint16_t sensorReadings = getSensorReadings();
        while (isOutOfLine(sensorReadings))
        {
            turnCCW(baseMotorSpeed - leftMotorOffset,
                    baseMotorSpeed - rightMotorOffset);
            sensorReadings = getSensorReadings();
        }

#if GAPS_ENABLED == 1
        error_dir = 0;
#endif
    }
    else
    {
        int leftMotorSpeed  = baseMotorSpeed + PID_value - leftMotorOffset;
        int rightMotorSpeed = baseMotorSpeed - PID_value - rightMotorOffset;

        moveStraight(leftMotorSpeed, rightMotorSpeed);

        // Optional derivative-emphasis delay (only active when D != 0 and
        // loopDelay > 0; both are 0 by default).
        if (D != 0)
            delay(loopDelay);
    }
}

// ─── setup ────────────────────────────────────────────────────────────────
void setup()
{
    pinMode(LEFT_MOTOR_PIN_1,   OUTPUT);
    pinMode(LEFT_MOTOR_PIN_2,   OUTPUT);
    pinMode(RIGHT_MOTOR_PIN_1,  OUTPUT);
    pinMode(RIGHT_MOTOR_PIN_2,  OUTPUT);
    pinMode(LEFT_MOTOR_PWM_PIN, OUTPUT);
    pinMode(RIGHT_MOTOR_PWM_PIN,OUTPUT);

    pinMode(BLUE_LED, OUTPUT);
    pinMode(BUZZER,   OUTPUT);

#if BLUETOOTH_LOGGING_ENABLED == 1 || BLUETOOTH_TUNING_ENABLED == 1
#if USE_SERIAL_BLUETOOTH == 1
    Serial.begin(SERIAL_BAUD_RATE);
#endif
#if USE_INBUILT_BLUETOOTH == 1
    SerialBT.setPin("9637");
    SerialBT.begin("Glider v1.0");
#endif
#endif

    FastLED.addLeds<WS2812, NEOPIXEL_LED_PIN, GRB>(leds, NUM_LEDS);
}

// ─── loop ─────────────────────────────────────────────────────────────────
void loop()
{
#if BLUETOOTH_TUNING_ENABLED == 1
    // Expected JSON format: {"P":36,"I":0,"D":150,"ms":200,"de":0}
#if USE_SERIAL_BLUETOOTH == 1
    if (Serial.available())
    {
        Serial.flush();
        String data = Serial.readStringUntil('\n');

        Serial.print(F("I|Data received : "));
        Serial.println(data);

        DeserializationError err = deserializeJson(rxDoc, data);
        if (err)
        {
            Serial.print(F("E|deserializeJson failed : "));
            Serial.println(err.f_str());
            rxDoc.clear();
            return;
        }

        Kp             = rxDoc["P"];
        Ki             = rxDoc["I"];
        Kd             = rxDoc["D"];
        baseMotorSpeed = rxDoc["ms"];
        loopDelay      = rxDoc["de"];
        rxDoc.clear();

        char buff[64];
        sprintf(buff, "W|P:%d I:%d D:%d ms:%d de:%d", Kp, Ki, Kd, baseMotorSpeed, loopDelay);
        Serial.println(buff);
    }
#endif

#if USE_INBUILT_BLUETOOTH == 1
    if (SerialBT.available())
    {
        SerialBT.flush();
        String data = SerialBT.readStringUntil('\n');

        SerialBT.printf("I|Data received : %s\n", data.c_str());

        DeserializationError err = deserializeJson(rxDoc, data);
        if (err)
        {
            SerialBT.printf("E|deserializeJson failed : %s\n", err.f_str());
            rxDoc.clear();
            return;
        }

        Kp             = rxDoc["P"];
        Ki             = rxDoc["I"];
        Kd             = rxDoc["D"];
        baseMotorSpeed = rxDoc["ms"];
        loopDelay      = rxDoc["de"];
        rxDoc.clear();

        SerialBT.printf("W|P:%d I:%d D:%d ms:%d de:%d\n",
                        Kp, Ki, Kd, baseMotorSpeed, loopDelay);
    }
#endif
#endif

    readSensors();    // Step 1
    calculatePID();   // Step 2
    controlMotors();  // Step 3
}
