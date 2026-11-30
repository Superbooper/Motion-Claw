#include <Arduino.h>
#include <Adafruit_NeoPixel.h>
#include <ESP32Servo.h>

Servo servo;

#define LEFT 34
#define CENTER 0
#define RIGHT 35

void setup() {
  servo.attach(23);
  pinMode(LEFT, INPUT_PULLUP);
  pinMode(CENTER, INPUT_PULLUP);
  pinMode(RIGHT, INPUT_PULLUP);
  servo.write(90);
}

void loop() {
  if (!digitalRead(LEFT) && digitalRead(CENTER) && digitalRead(RIGHT)) {
    servo.write(0);
    delay(1000);
  }
  if (!digitalRead(CENTER) && digitalRead(LEFT) && digitalRead(RIGHT)) {
    servo.write(90);
    delay(1000);
  }
  if (!digitalRead(RIGHT) && digitalRead(LEFT) && digitalRead(CENTER)) {
    servo.write(180);
    delay(1000);
  }
}