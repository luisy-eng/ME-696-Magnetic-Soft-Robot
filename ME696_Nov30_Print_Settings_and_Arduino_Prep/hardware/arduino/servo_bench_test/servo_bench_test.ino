/* ME 696 - Safe-ish bench control for X, Y positioning servos and continuous rotor.
   This is a bench TEST, not a closed-loop motion controller or an emergency stop.
   External regulated servo supply + common GND required. Confirm servo voltage.
   Position commands are in microseconds, NOT true mm (calibrate later).
   Do NOT mount the heavy N52 magnet until rotor mount and torque are verified.
*/
#include <Servo.h>
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

const uint8_t PIN_X = 9;
const uint8_t PIN_Y = 10;
const uint8_t PIN_ROTOR = 11;
const int ROTOR_NEUTRAL_US = 1500;  // CALIBRATE for your continuous servo unloaded
const int POS_MIN_US = 1400;       // intentionally narrow starter range
const int POS_MAX_US = 1600;
const int ROTOR_MIN_US = 1400;     // slow rotation for unloaded bench test
const int ROTOR_MAX_US = 1600;
const unsigned long ROTOR_TIMEOUT_MS = 2000;
Servo servoX, servoY, rotor;
bool armed=false;
int xPulse=1500, yPulse=1500, rotorPulse=ROTOR_NEUTRAL_US;
unsigned long lastSpinCommand=0;
char buffer[48]; uint8_t count=0;

void stopRotor(){
  rotorPulse=ROTOR_NEUTRAL_US;
  rotor.writeMicroseconds(rotorPulse);
}
void processCommand(char* line){
  if(strcmp(line,"STATUS")==0){
    Serial.print("armed="); Serial.print(armed);
    Serial.print(" Xus="); Serial.print(xPulse);
    Serial.print(" Yus="); Serial.print(yPulse);
    Serial.print(" ROTus="); Serial.println(rotorPulse);
    return;
  }
  if(strcmp(line,"STOP")==0 || strcmp(line,"DISARM")==0){
    stopRotor(); armed=false; Serial.println("STOPPED; disconnect external motor power for physical emergency stop"); return;
  }
  if(strcmp(line,"ARM")==0){
    stopRotor(); armed=true; Serial.println("ARMED; keep clear of moving mechanisms"); return;
  }
  if(!armed){Serial.println("ERR first send ARM");return;}

  long v=0; char extra='\0';
  if(sscanf(line,"X %ld %c",&v,&extra)==1){
    if(v < POS_MIN_US || v > POS_MAX_US){Serial.println("ERR X out of initial safe pulse range");return;}
    xPulse=(int)v; servoX.writeMicroseconds(xPulse); Serial.println("OK X"); return;
  }
  if(sscanf(line,"Y %ld %c",&v,&extra)==1){
    if(v < POS_MIN_US || v > POS_MAX_US){Serial.println("ERR Y out of initial safe pulse range");return;}
    yPulse=(int)v; servoY.writeMicroseconds(yPulse); Serial.println("OK Y"); return;
  }
  if(sscanf(line,"SPIN %ld %c",&v,&extra)==1){
    if(v < ROTOR_MIN_US || v > ROTOR_MAX_US){Serial.println("ERR SPIN pulse out of initial safe range");return;}
    rotorPulse=(int)v; rotor.writeMicroseconds(rotorPulse);
    lastSpinCommand=millis(); Serial.println("OK SPIN (automatically stops unless renewed)"); return;
  }
  Serial.println("ERR use ARM, STOP, STATUS, X <us>, Y <us>, SPIN <us>");
}
void setup(){
  Serial.begin(115200);
  // Attach only on bench after securing all parts. Startup commands 1500us.
  servoX.attach(PIN_X); servoY.attach(PIN_Y); rotor.attach(PIN_ROTOR);
  servoX.writeMicroseconds(xPulse);
  servoY.writeMicroseconds(yPulse);
  stopRotor();
  Serial.println("ME696 controller ready; START WITH NO MAGNET. Commands: ARM, X 1500, Y 1500, SPIN 1510, STOP, STATUS");
}
void loop(){
  while(Serial.available()>0){
    char c=(char)Serial.read();
    if(c=='\n' || c=='\r'){
      if(count>0){buffer[count]='\0';processCommand(buffer);count=0;}
    } else if(count<sizeof(buffer)-1){buffer[count++]=c;}
    else{count=0;Serial.println("ERR command too long");}
  }
  if(rotorPulse != ROTOR_NEUTRAL_US && (millis()-lastSpinCommand)>ROTOR_TIMEOUT_MS){
    stopRotor(); Serial.println("ROTOR TIMEOUT -> neutral");
  }
}
