#include <LiquidCrystal.h>
const int rs = 12, en = 11, d4 = 10, d5 = 6, d6 = 5, d7 = 4;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);
#include <Wire.h>
#include <Servo.h>     
Servo myservo; 
#include <stdio.h>
int pos;
#include "HX711.h"
long m;
char buff[16];
const int out1 =  9;
const int out2 =  8;
const int out3 =  A0;
// HX711 circuit wiring
const int LOADCELL_DOUT_PIN = 2;
const int LOADCELL_SCK_PIN = 3;


HX711 scale;
void setup() {
  Serial.begin(9600);
  lcd.begin(16, 2);   
  pinMode(out1, OUTPUT);
  pinMode(out2, OUTPUT);
  pinMode(out3, OUTPUT);
  digitalWrite(out1, HIGH);
  digitalWrite(out2, HIGH);
  digitalWrite(out3, HIGH);
  myservo.attach(7);
  pos = 130; 
  myservo.write(pos);
  Serial.println("HX711 Demo");

  Serial.println("Initializing the scale");
  scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);

  Serial.println("Before setting up the scale:");
  Serial.print("read: \t\t");
  Serial.println(scale.read());			// print a raw reading from the ADC

  Serial.print("read average: \t\t");
  Serial.println(scale.read_average(20));  	// print the average of 20 readings from the ADC

  Serial.print("get value: \t\t");
  Serial.println(scale.get_value(5));		// print the average of 5 readings from the ADC minus the tare weight (not set yet)

  Serial.print("get units: \t\t");
  Serial.println(scale.get_units(5), 1);	// print the average of 5 readings from the ADC minus tare weight (not set) divided
						// by the SCALE parameter (not set yet)

  scale.set_scale(1901.93587f);                      // this value is obtained by calibrating the scale with known weights; see the README for details
  scale.tare();				        // reset the scale to 0

  Serial.println("After setting up the scale:");

  Serial.print("read: \t\t");
  Serial.println(scale.read());                 // print a raw reading from the ADC

  Serial.print("read average: \t\t");
  Serial.println(scale.read_average(20));       // print the average of 20 readings from the ADC

  Serial.print("get value: \t\t");
  Serial.println(scale.get_value(5));		// print the average of 5 readings from the ADC minus the tare weight, set with tare()

  Serial.print("get units: \t\t");
  Serial.println(scale.get_units(5), 1);        // print the average of 5 readings from the ADC minus tare weight, divided
						// by the SCALE parameter set with set_scale

  Serial.println("Readings:");
}

void loop() {  
  m=scale.get_units(10);
  Serial.print(m);
  lcd.setCursor(0, 0);
  lcd.print(" LOADCELL ");
  sprintf(buff,"chi so: %3d g",m);
  lcd.setCursor(0, 1);
  lcd.print(buff);
  if(m>30 && m<60)
  {
    pos = 130; 
    myservo.write(pos);
    delay(1500);
    pos = 80; 
    myservo.write(pos);
    delay(1500);
    pos = 130; 
    myservo.write(pos);
    delay(2000);
    digitalWrite(out3, LOW);
    delay(800);
  }
  else if(m>60 && m<100)
  {
    pos = 130; 
    myservo.write(pos);
    delay(1500);
    pos = 80; 
    myservo.write(pos);
    delay(1500);
    pos = 130; 
    myservo.write(pos);
    delay(1500);
    digitalWrite(out1, LOW);
    delay(800);
  }
  else if(m>100 && m<300)
  {
    pos = 130; 
    myservo.write(pos);
    delay(1500);
    pos = 80; 
    myservo.write(pos);
    delay(1500);
    pos = 130; 
    myservo.write(pos);
    delay(1500);
    digitalWrite(out2, LOW);
    delay(800);
  }
  else {
    digitalWrite(out1, HIGH);
    digitalWrite(out2, HIGH);
    digitalWrite(out3, HIGH);
  }
  scale.power_down();              // put the ADC in sleep mode
  delay(100);
  scale.power_up();
}
