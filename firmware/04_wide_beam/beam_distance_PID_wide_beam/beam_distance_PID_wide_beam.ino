
#include <Wire.h>   // digital inputs, sensor read-in
#include <VL53L1X.h>  // distance sensor control
#include <Servo.h>  // servo control
#include <math.h> // for trig

Servo myservo;
VL53L1X sensor1;
VL53L1X sensor2;
// VL53L1X sensor3;


// https://www.google.com/search?q=TOF400C+VL53L1X+what+are+the+distance+modes+and+the+precision+of+each&sca_esv=b7a78c7db20616cf&sxsrf=ANbL-n6QAVx1w5d6RZhYL4iQrKt1D8PK0A%3A1772052443429&ei=21-faeHwGZvx0PEPouHY4QE&biw=1004&bih=897&ved=2ahUKEwjC1_Cq5PWSAxVcAzQIHWB5Fb0Q0NsOegQIAxAB&uact=5&sclient=gws-wiz-serp&fbs=ADc_l-aN0CWEZBOHjofHoaMMDiKpaEWjvZ2Py1XXV8d8KvlI3sbM0Xv-BZKE_VrZb6-djVgPsTSy5UjazDfPq8BLa8BriI08eYAyMPM-9LNl6snbW0RI8x10I65p7k_mDqeHGhWd5G3zo_UP1QuiWQbQdC0uEyj49Iy43Tk0qIMousFs65SKUlmLSf2tVZi7oM3I5JQfNhYdwWzq9bejlmxLE2kuAY1D9A&aep=10&ntc=1&mstk=AUtExfB108WWABR3WGTUoy7MbjRxwzGD9V6Hiufwayk99btRazvaqfD1U-MWqeEHsY6RJaiIhi8pC-TASbp1kZAnLZ6Mtp5_l8g40-E9zW8ok8TE8HB1tzkzfBCqECpcysg8O3VHQeg8r-hPwFE11cNgV6xHo3uAfrB30UosG1Wp5xPn1Rm847Fq7hHl46oGUcXWDuv5jHYXLO3OLbjA0uQOgs5YV-H0dMgBqGncoei0D85JlMWVN0LC_GkXJ-RbUP7gMfG6LmhNc2mufEorT7EGW0Ldufll-7DSpFdlPrZ5ZJEyiZIBF8Lh1XkYSUoQc5P8nL66Crm7ZzNSAQ&csuir=1&mtid=aISfaZ_UILLh0PEP4OiLmQE&udm=50
// may need to re-calibrate.

// Set Constants and create variables
const uint8_t XSHUT_1 = 2;
const uint8_t XSHUT_2 = 3;
// const uint8_t XSHUT_3 = 4;

const uint8_t ADDR_1 = 0x30;
const uint8_t ADDR_2 = 0x31;
// const uint8_t ADDR_3 = 0x32;

const uint16_t PERIOD_MS = 22;

float D1;
float D2;
float D3; 
float D_c = 0;  // position from center
float Effort = 0;  // PID effort
float D_set = 100;
float allowance = 20;
float r_ball = 25/2;

float K_p = 0.15;  //0.05-0.075    0.12, 0.09
float K_i = 0.005;               //Integral Gain    0.00175, 0.003
float K_d = 0.3 ;                 //Derivative Gain   0.2, 0.35

float Error = 0;
float int_error = 0;            // Integral error start value
float prev_error = 0;          // 
float prev_der_error = 0;

float servo_pos = 90;
float MAX_SLEW = 8;
bool alternate_setpoint = true;  
int t_switch = 40;
float D_max = 400;


float theta;
float H0 = 100;                 // beam height (mm) above sensor when at 0 degrees
float angle_sensor_arm = 200;   // how far out from the axis we are measuring angle

// float D_left_offset  = 260 - r_ball ; //mm
// float D_right_offset = 250 - r_ball;
float D_left_offset  = 234 - r_ball ; //mm
float D_right_offset = 239 - r_ball;


void setup() {
  Serial.begin(9600);
  myservo.attach(9);

  // Wire.setClock(50000);  // lower to 50000 if hard to read from longer wires, default is 100000
  Wire.begin();

  // Shut both sensors down
  pinMode(XSHUT_1, OUTPUT); digitalWrite(XSHUT_1, LOW);
  pinMode(XSHUT_2, OUTPUT); digitalWrite(XSHUT_2, LOW);
  delay(10);

  // ---- Sensor 1 ---- Ball on Beam L
  digitalWrite(XSHUT_1, HIGH);
  delay(10);
  sensor1.init();
  sensor1.setAddress(ADDR_1);
  sensor1.setDistanceMode(VL53L1X::Short);
  sensor1.setMeasurementTimingBudget(1000*PERIOD_MS); 
  sensor1.setROISize(4, 4);
  // sensor1.setROICenter(182); 
  sensor1.startContinuous(PERIOD_MS);

  // ---- Sensor 2 ---- Ball on Beam R
  digitalWrite(XSHUT_2, HIGH);
  delay(10);
  sensor2.init();
  sensor2.setAddress(ADDR_2);
  sensor2.setDistanceMode(VL53L1X::Short);
  sensor2.setMeasurementTimingBudget(1000*PERIOD_MS); 
  sensor2.setROISize(4, 4);
  sensor2.startContinuous(PERIOD_MS);

    // ---- Sensor 3 ---- Beam high
  // digitalWrite(XSHUT_2, HIGH);
  // delay(10);
  // sensor2.init();
  // sensor2.setAddress(ADDR_2);
  // sensor2.setDistanceMode(VL53L1X::Short);
  // sensor2.setMeasurementTimingBudget(1000*PERIOD_MS); 
  // sensor2.startContinuous(PERIOD_MS);

  Serial.println(F("VL53L1X ready: D1, D2 (Short mode)"));
  Serial.println(F("Format: D1:<mm>\tD2:<mm>\tD3:<mm>"));
}


void loop() {
  if (alternate_setpoint == true) {
    float t = millis() / 1000.0;
    float N = t_switch;  // seconds per half-cycle
    if (fmod(t, 2*N) < N) {
        D_set = abs(D_set);
    } else {
        D_set = -abs(D_set);
    }
  }

  // Read sensor 1 only
  sensor1.startContinuous(PERIOD_MS);
  delay(PERIOD_MS);
  D1 = sensor1.read();
  sensor1.stopContinuous();

  // Read sensor 2 only
  sensor2.startContinuous(PERIOD_MS);
  delay(PERIOD_MS);
  D2 = sensor2.read();
  sensor2.stopContinuous();

  // original read-out code, without one-at-a-time multiplexing
  // delay(100);
  // D1 = sensor1.read();   // read() returns distance in mm
  // delay(100);
  // D2 = sensor2.read();
  D1 = min(D_max,D1);       // cap distances
  D2 = min(D_max,D2);

  // D1 = 100;
  // D2 = 100;
if (D1 >= 500 && D2 >= 500) {
    D_c = D_set;  // both sensors maxed out, no ball detected, stabalize
} else if (D1 < D2) {
    D_c = D1 - D_left_offset ;
  } else {
    D_c = D_right_offset - D2;
  }

  prev_error = Error;  // save for next loop
  Error = D_c - D_set;
  int_error = int_error + Error;        // update integral error 
  // float der_error = (Error - prev_error);       // note: 10 frame smoothing already done on T before error
  float der_error = 0.7*(Error - prev_error) + 0.3*prev_der_error;  // adding some smoothing on D
  prev_der_error = der_error;

  float P = K_p * Error;
  float I = K_i*int_error;    // Integral 'effort'
  float D = K_d*der_error;    // Derivative 'effort'
  if (abs(Error) > allowance){
    Effort = P + I + D; 
  } else {Effort = P;}             // drop D-control when close to setpoint, to avoid noise kicks

  float opposite = H0 - D2;
  theta = asin(opposite/angle_sensor_arm);

  Serial.print(F("D1:"));
  Serial.print(D1);
  Serial.print(F("\tD2:"));
  Serial.print(D2);
  // Serial.print(F("\ttheta:"));
  // Serial.println(theta);
  Serial.print(F("\tD_c:"));
  Serial.print(D_c);
  Serial.print(F("\tD_set:"));
  Serial.print(D_set);
  Serial.print(F("\tP:"));
  Serial.print(P);
  Serial.print(F("\tI:"));
  Serial.print(I);
  Serial.print(F("\tD:"));
  Serial.print(D);
  Serial.print(F("\tE:"));
  Serial.print(Error);
  Serial.print(F("\tEffort:"));
  Serial.print(Effort);
  Serial.println("");

  float target = 90 + Effort;
  servo_pos += constrain(target - servo_pos, -MAX_SLEW, MAX_SLEW);
  myservo.write(servo_pos);
  // myservo.write(90+Effort);   // Move to 
  // myservo.write(90);   // Move to 0 degrees
  // delay(100);
}
