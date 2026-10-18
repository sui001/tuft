// Tuft testing rig: one pot drives one SG92R servo directly, no driver board.
// Bench test for the ceiling-mounted linked-arm Tuft concept before committing
// to a servo count or a PCA9685.
//
// Wiring:
//   Pot:    outer legs to 3V3 and GND, wiper to GP7
//   Servo:  signal GP4, +5V to board 5V, GND to board GND (shared with pot GND)

#include <ESP32Servo.h>

#define VERSION "0.1.0"

#define PIN_POT   7
#define PIN_SERVO 4

#define US_MIN 500   // SG92R datasheet range
#define US_MAX 2400
#define SMOOTH 0.2f  // 0..1, higher follows the pot faster

Servo servo;
float deg = 90.0f;

void setup() {
  Serial.begin(115200);
  delay(1500);
  Serial.println("=== Tuft pot servo test v" VERSION " ===");
  Serial.println("Single SG92R positioned by a pot, bench test for the Tuft concept");
  Serial.println("https://github.com/sui001/tuft/tree/master/firmware/tuft_pot_servo_test_v0_1");

  analogSetPinAttenuation(PIN_POT, ADC_11db);
  servo.setPeriodHertz(50);
  servo.attach(PIN_SERVO, US_MIN, US_MAX);
  servo.write((int)deg);
  Serial.println("ready");
}

void loop() {
  int raw = analogRead(PIN_POT);           // 0..4095
  float target = raw * 180.0f / 4095.0f;
  deg += SMOOTH * (target - deg);
  servo.write((int)deg);
  Serial.printf("pot %4d  deg %3d\n", raw, (int)deg);
  delay(20);
}
