
#include <Wire.h>   // digital inputs, sensor read-in
#include <VL53L1X.h>  // distance sensor control
#include <Servo.h>  // servo control
#include <math.h> // for trig

Servo myservo;
VL53L1X sensor1;
VL53L1X sensor2;


// https://www.google.com/search?q=TOF400C+VL53L1X+what+are+the+distance+modes+and+the+precision+of+each&sca_esv=b7a78c7db20616cf&sxsrf=ANbL-n6QAVx1w5d6RZhYL4iQrKt1D8PK0A%3A1772052443429&ei=21-faeHwGZvx0PEPouHY4QE&biw=1004&bih=897&ved=2ahUKEwjC1_Cq5PWSAxVcAzQIHWB5Fb0Q0NsOegQIAxAB&uact=5&sclient=gws-wiz-serp&fbs=ADc_l-aN0CWEZBOHjofHoaMMDiKpaEWjvZ2Py1XXV8d8KvlI3sbM0Xv-BZKE_VrZb6-djVgPsTSy5UjazDfPq8BLa8BriI08eYAyMPM-9LNl6snbW0RI8x10I65p7k_mDqeHGhWd5G3zo_UP1QuiWQbQdC0uEyj49Iy43Tk0qIMousFs65SKUlmLSf2tVZi7oM3I5JQfNhYdwWzq9bejlmxLE2kuAY1D9A&aep=10&ntc=1&mstk=AUtExfB108WWABR3WGTUoy7MbjRxwzGD9V6Hiufwayk99btRazvaqfD1U-MWqeEHsY6RJaiIhi8pC-TASbp1kZAnLZ6Mtp5_l8g40-E9zW8ok8TE8HB1tzkzfBCqECpcysg8O3VHQeg8r-hPwFE11cNgV6xHo3uAfrB30UosG1Wp5xPn1Rm847Fq7hHl46oGUcXWDuv5jHYXLO3OLbjA0uQOgs5YV-H0dMgBqGncoei0D85JlMWVN0LC_GkXJ-RbUP7gMfG6LmhNc2mufEorT7EGW0Ldufll-7DSpFdlPrZ5ZJEyiZIBF8Lh1XkYSUoQc5P8nL66Crm7ZzNSAQ&csuir=1&mtid=aISfaZ_UILLh0PEP4OiLmQE&udm=50
// may need to re-calibrate.

// Set Constants and create variables
const uint8_t XSHUT_1 = 2;
const uint8_t XSHUT_2 = 3;

const uint8_t ADDR_1 = 0x30;
const uint8_t ADDR_2 = 0x31;

const uint16_t PERIOD_MS = 50;

float D1;
float D2;
float theta;
float H0 = 100;                 // beam height (mm) above sensor when at 0 degrees
float angle_sensor_arm = 200;   // how far out from the axis we are measuring angle


void setup() {
  Serial.begin(9600);
  myservo.attach(9);

  // Wire.setClock(50000);  // lower to 50000 if hard to read from longer wires, default is 100000
  Wire.begin();

  // Shut both sensors down
  pinMode(XSHUT_1, OUTPUT); digitalWrite(XSHUT_1, LOW);
  pinMode(XSHUT_2, OUTPUT); digitalWrite(XSHUT_2, LOW);
  delay(10);

  // ---- Sensor 1 ---- Ball on Beam
  digitalWrite(XSHUT_1, HIGH);
  delay(10);
  sensor1.init();
  sensor1.setAddress(ADDR_1);
  sensor1.setDistanceMode(VL53L1X::Short);
  sensor1.setMeasurementTimingBudget(1000*PERIOD_MS); 
  sensor1.setROISize(4, 4);
  // sensor1.setROICenter(182); 
  sensor1.startContinuous(PERIOD_MS);

  // ---- Sensor 2 ---- Beam high
  digitalWrite(XSHUT_2, HIGH);
  delay(10);
  sensor2.init();
  sensor2.setAddress(ADDR_2);
  sensor2.setDistanceMode(VL53L1X::Short);
  sensor2.setMeasurementTimingBudget(1000*PERIOD_MS); 
  sensor2.startContinuous(PERIOD_MS);

  Serial.println(F("VL53L1X ready: D1, D2 (Short mode)"));
  Serial.println(F("Format: D1:<mm>\tD2:<mm>"));
}


void loop() {
  D1 = sensor1.read();   // read() returns distance in mm
  D2 = sensor2.read();

  float opposite = H0 - D2;
  theta = asin(opposite/angle_sensor_arm);

  Serial.print(F("D1:"));
  Serial.print(D1);
  Serial.print(F("\tD2:"));
  Serial.print(D2);
  Serial.print(F("\ttheta:"));
  Serial.println(theta);

  // myservo.write(-D1/2);   // Move to 
  myservo.write(0);   // Move to 0 degrees
  delay(100);
}
