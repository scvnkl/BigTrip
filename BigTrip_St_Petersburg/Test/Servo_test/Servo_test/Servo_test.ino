/* Sweep
 by BARRAGAN <http://barraganstudio.com>
 This example code is in the public domain.

 modified 8 Nov 2013
 by Scott Fitzgerald
 https://www.arduino.cc/en/Tutorial/LibraryExamples/Sweep
*/

#include <Servo.h>

Servo myservo1;  // create Servo object to control a servo
Servo myservo2;
// twelve Servo objects can be created on most boards

int pos1 = 70;    // variable to store the servo position
int pos2 = 60;

void setup() {
  myservo1.attach(43);
  myservo2.attach(33);  // attaches the servo on pin 9 to the Servo object
}

void loop() {

  myservo2.write(155); 

  /* for (pos2 = 155; pos2 >= 60; pos2 -= 1) { // goes from 180 degrees to 0 degrees
    myservo2.write(pos2);              // tell servo to go to position in variable 'pos'
    delay(20);                       // waits 15 ms for the servo to reach the position
  }*/
  
  delay(1000); 
  
  for (pos1 = 0; pos1 <= 125; pos1 += 1) { // goes from 180 degrees to 0 degrees
    myservo1.write(pos1);              // tell servo to go to position in variable 'pos'
    delay(10);                       // waits 15 ms for the servo to reach the position
  }
  
  delay(1000);

  for (pos2 = 155; pos2 >= 60; pos2 -= 1) { // goes from 180 degrees to 0 degrees
    myservo2.write(pos2);              // tell servo to go to position in variable 'pos'
    delay(10);                       // waits 15 ms for the servo to reach the position
  }

  delay(1000);

  for (pos2 = 60; pos2 <= 155; pos2 += 1) { // goes from 180 degrees to 0 degrees
    myservo2.write(pos2);              // tell servo to go to position in variable 'pos'
    delay(10);                       // waits 15 ms for the servo to reach the position
  }
  
  for (pos1 = 125; pos1 >=0; pos1 -= 1) { // goes from 0 degrees to 180 degrees
    // in steps of 1 degree
    myservo1.write(pos1);              // tell servo to go to position in variable 'pos'
    delay(10);                       // waits 15 ms for the servo to reach the position
  }

  delay(1000); 
}
