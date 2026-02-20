#include <Servo.h>

Servo myservo;  // create servo object to control a servo
// twelve servo objects can be created on most boards

int servoPin = 9; // the pin the servo signal wire is connected to
int delayTime = 1000; // pause time in milliseconds (2 seconds)

void setup() {
  myservo.attach(servoPin); // attaches the servo on pin 9 to the servo object
}

void loop() {
  // Move to the full left position (0 degrees)
  myservo.write(0);
  delay(delayTime); // pause for 2 seconds

  // Move to the center position (90 degrees)
  myservo.write(80);
  delay(delayTime); // pause for 2 seconds

  // Move to the full right position (180 degrees)
  myservo.write(180);
  delay(delayTime); // pause for 2 seconds
  
  // Move to the center position (90 degrees)
  myservo.write(80);
  delay(delayTime); // pause for 2 seconds
}
