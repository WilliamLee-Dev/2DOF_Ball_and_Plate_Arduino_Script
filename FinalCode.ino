//BallBalanceFinalScript

#include <Servo.h>  //Using in built servo control protocol
Servo myservo; //Creating servo objects to control servos
Servo myservo2;
const byte sensePin = A0; // Setting up pin A0 to collect ball position data
//Setting variables
float servoangle, output, outputc, dt, process, now, servoangleL, servoangleS;
float y, y1, y2, errory, dy, dy1, dy2, dy3, avgdy, integraly, ym, yraw, yv; 
float x, x1, x2, errorx, dx, dx1, dx2, dx3, avgdx, integralx, xm, xraw, xv;

float last_time = 0;
float kp = 1.75; 
float ki = 0.8; //0.3
float kd = 0.75; //0.75
int pos =0;

//CHOOSE SETPOINT FOR BALL BALANCE//
float setpointy = 0;
float setpointx = 0;

void setup() {
// put your main code here, to run repeatedly:
Serial.begin(9600);  
pinMode(2, OUTPUT);
pinMode(3, OUTPUT);
pinMode(4, OUTPUT);
pinMode(5, OUTPUT);

myservo.attach(8);
myservo2.write(0);
for (pos = 0; pos <= 50; pos += 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
   myservo.write(pos);              // tell servo to go to position in variable 'pos'
   delay(15);                       // waits 15 ms for the servo to reach the position
  }

  for (pos = 50; pos >= 25; pos -= 1) { // goes from 180 degrees to 0 degrees
     myservo.write(pos);              // tell servo to go to position in variable 'pos'
     delay(15);                       // waits 15 ms for the servo to reach the position
  }
              // tell servo to go to position in variable 'pos'
delay(250);

myservo2.attach(9);
myservo2.write(0);
pos = 0;
for (pos = 0; pos <= 50; pos += 1) { // goes from 0 degrees to 180 degrees

myservo2.write(pos);              // tell servo to go to position in variable 'pos'
   delay(15);                       // waits 15 ms for the servo to reach the position
 }
  for (pos = 50; pos >= 25; pos -= 1) { // goes from 180 degrees to 0 degrees
    myservo2.write(pos);              // tell servo to go to position in variable 'pos'
    delay(15);                       // waits 15 ms for the servo to reach the position
  }

delay(1000);
}


void loop() {
//timer
now = millis()*0.001;
dt = (now - last_time);
last_time = now;
//Long axis
digitalWrite(2, HIGH);
digitalWrite(3, HIGH);
digitalWrite(4, LOW);
digitalWrite(5, LOW);

y2 = y1;
y1 = y;
y = analogRead(sensePin); 

y =(y-505)*0.18;
//Interpolation
y = y + (-0.05*x);
//Calculating error
errory =  (setpointy - y) ;
//Coverting position into m
ym = y*0.0034;
//Calcuating velocity
dy3 = dy2;
dy2 = dy1;
dy1 = dy;
dy = (y - y1)/dt;
avgdy = (0.4*dy + 0.3*dy1 + 0.2*dy2 +0.1*dy3);
avgdy = constrain(avgdy, -75, 75);
integraly += errory*dt;
digitalWrite(2, LOW);
digitalWrite(3, LOW);
digitalWrite(4, LOW);
digitalWrite(5, LOW);

output = errory*kp + integraly*ki + avgdy*kd;
outputc = constrain(output, -100 ,100);
process = (outputc*0.01);
servoangleL = 25 + (20*process);
servoangleL = constrain(servoangleL,5,45);
myservo2.write(servoangleL);
delay(2);
//Measuing short axis
digitalWrite(2, HIGH);
digitalWrite(3, LOW);
digitalWrite(4, HIGH);
digitalWrite(5, LOW);

x2 = x1;
x1 = x;
x = analogRead(sensePin);
x =(x-516)*0.173;
xm = 0.003*x;
//Interpolation
x = x + (-0.05*y);
//Calculating error
errorx =  (setpointx - x) ;

//Calcuating velocity
dx3 = dx2;
dx2 = dx1;
dx1 = dx;
dx = (xraw - x1)/dt;

avgdx = (0.4*dx + 0.3*dx1 + 0.2*dx2 +0.1*dx3);
//avgdx = constrain(avgdx, -75, 75);
integralx += errorx*dt;
digitalWrite(2, LOW);
digitalWrite(3, LOW);
digitalWrite(4, LOW);
digitalWrite(5, LOW);

output = errorx*kp + integralx*ki + avgdx*kd;
outputc = constrain(output, -100 ,100);
process = (outputc*0.01);
servoangleS = 25 + (20*process);
servoangleS = constrain(servoangleS,5,45);
myservo.write(servoangleS);
delay(2);
Serial.print(x);
Serial.print(",");
Serial.print(xm);
Serial.print(",");
Serial.print(y);
Serial.print(",");
Serial.println(ym);

}