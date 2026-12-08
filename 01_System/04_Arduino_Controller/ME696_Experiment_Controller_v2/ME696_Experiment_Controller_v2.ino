/*
 ME 696 — Magnetic strip experimental controller, Arduino Uno R3
 D9 X DS3245SG (~50 Hz), D10 Y DS3245SG (~50 Hz),
 D11 INJORA continuous-rotation servo (~330 Hz).

 Serial Monitor: 115200 baud, Newline.
 Commands: ARM, RESET, SINE, COSINE, C, V, ROLL, CALIBRATE,
           SCAN (or EXPERIMENTC), X 1500, Y 1500,
           SPIN 1600, SPIN 1500, STATUS, STOP, HELP.

 CRITICAL MEASUREMENT LIMITATIONS:
 - This controller knows servo commands (microseconds), not actual XY mm.
 - Manual angle reference: 0=N UP, 90=N RIGHT, 180=N DOWN, 270=N LEFT.
 - These describe the N-pole direction in your chosen viewing plane, not servo feedback.
 - Shape names are TRIAL PRESETS only, not verified field conditions/shapes.
 - ROLL reverse time does not ensure the strip returns to its original location.
 - CALIBRATE now commands 1300..1800 us; NOT mechanically verified.
 - CALIBRATE rotor spins 5s each direction AFTER XY centers.
 - Never spin toward a hard stop; magnet must stay retained and guarded.
 - STOP is software neutral, NOT motor power disconnection.
 - Use externally rated servo supply, common ground, physical power cutoff.
 - Test with the strip absent, then cautiously with it present.
*/
#include <Arduino.h>
#include <avr/interrupt.h>
#include <stdio.h>
#include <string.h>

// === ADJUST ONLY AFTER MECHANICAL CALIBRATION ===
const uint16_t X_CENTER=1500, Y_CENTER=1500;
const uint16_t X_TEST_MIN=1300, X_TEST_MAX=1800;
const uint16_t Y_TEST_MIN=1300, Y_TEST_MAX=1800;
// Independent manual-command bounds (not verified mechanical travel).
const uint16_t X_ALLOWED_MIN=1300, X_ALLOWED_MAX=1800;
const uint16_t Y_ALLOWED_MIN=1300, Y_ALLOWED_MAX=1800;
const uint16_t ROT_NEUTRAL=1500;
const uint16_t ROT_FWD=1700, ROT_REV=1300;
const uint16_t ROT_ALLOWED_MIN=1300, ROT_ALLOWED_MAX=1700;
const unsigned long STEP_SETTLE_MS=1200;
const unsigned long SCAN_OBSERVE_MS=3000;
const unsigned long ROLL_HALF_MS=5000;
const unsigned long CAL_ROTOR_MS=5000;
const unsigned long CAL_REVERSE_PAUSE_MS=500;
const unsigned long RAMP_MS=1800; // Slower 500-us XY sweeps
// Manual N-pole directions in degrees, in a fixed SIDE-VIEW plane.
// These are trial starting orientations, NOT validated paper-matched field angles.
const uint16_t SINE_ANGLE_DEG=90;
const uint16_t COSINE_ANGLE_DEG=0;
const uint16_t C_ANGLE_DEG=180;
const uint16_t V_ANGLE_DEG=270;

const uint8_t PIN_X=9,PIN_Y=10,PIN_ROTOR=11;
const uint8_t X_MASK=_BV(PB1),Y_MASK=_BV(PB2),ROT_MASK=_BV(PB3);
const uint8_t XY_MASK=X_MASK|Y_MASK;
// Timer1 ~330Hz, prescaler 8; 0.5 us per tick
volatile uint16_t rotorHighTicks=3000;
ISR(TIMER1_COMPA_vect) {PORTB|=ROT_MASK;OCR1B=rotorHighTicks;}
ISR(TIMER1_COMPB_vect) {PORTB&=(uint8_t)~ROT_MASK;}
// Timer2 ~50Hz, prescaler 128; 8 us per tick
const uint16_t XY_FRAME_TICKS=2500;
const uint8_t IDLE_CHUNK_TICKS=200,MIN_SEPARATE_FALL_TICKS=4;
volatile uint16_t xHighTicks=(X_CENTER+4)/8,yHighTicks=(Y_CENTER+4)/8;
volatile uint16_t idleTicksRemaining=0,fallDifferenceTicks=0,longestHighTicks=0;
volatile uint8_t xyPhase=0,firstFallMask=0,secondFallMask=0;
static inline void timer2Wait(uint8_t ticks){OCR2A=ticks-1;}
static inline void idleChunk(){
 uint8_t c=idleTicksRemaining>IDLE_CHUNK_TICKS?IDLE_CHUNK_TICKS:(uint8_t)idleTicksRemaining;
 idleTicksRemaining-=c;timer2Wait(c);
}
static inline void beginXYFrame(){
 uint16_t x=xHighTicks,y=yHighTicks;
 uint16_t shorter=x<y?x:y;
 longestHighTicks=x>y?x:y;
 fallDifferenceTicks=longestHighTicks-shorter;
 firstFallMask=x<=y?X_MASK:Y_MASK;
 secondFallMask=x<=y?Y_MASK:X_MASK;
 PORTB|=XY_MASK;xyPhase=1;timer2Wait((uint8_t)shorter);
}
ISR(TIMER2_COMPA_vect){
 if(xyPhase==0)beginXYFrame();
 else if(xyPhase==1){
  if(fallDifferenceTicks>=MIN_SEPARATE_FALL_TICKS){
   PORTB&=(uint8_t)~firstFallMask;xyPhase=2;timer2Wait((uint8_t)fallDifferenceTicks);
  }else{
   PORTB&=(uint8_t)~XY_MASK;
   idleTicksRemaining=XY_FRAME_TICKS-(longestHighTicks-fallDifferenceTicks);
   xyPhase=3;idleChunk();
  }
 }else if(xyPhase==2){
  PORTB&=(uint8_t)~secondFallMask;
  idleTicksRemaining=XY_FRAME_TICKS-longestHighTicks;
  xyPhase=3;idleChunk();
 }else if(idleTicksRemaining>0)idleChunk();
 else beginXYFrame();
}
void setupTimers(){
 pinMode(PIN_X,OUTPUT);pinMode(PIN_Y,OUTPUT);pinMode(PIN_ROTOR,OUTPUT);
 digitalWrite(PIN_X,LOW);digitalWrite(PIN_Y,LOW);digitalWrite(PIN_ROTOR,LOW);
 noInterrupts();
 TCCR1A=0;TCCR1B=0;TCNT1=0;
 OCR1A=6059;OCR1B=rotorHighTicks;
 TIFR1=_BV(OCF1A)|_BV(OCF1B);
 TIMSK1=_BV(OCIE1A)|_BV(OCIE1B);
 TCCR1B=_BV(WGM12)|_BV(CS11);
 TCCR2A=0;TCCR2B=0;TCNT2=0;
 xyPhase=0;OCR2A=199;
 TIFR2=_BV(OCF2A);TIMSK2=_BV(OCIE2A);
 TCCR2A=_BV(WGM21);TCCR2B=_BV(CS22)|_BV(CS20);
 interrupts();
}

bool armed=false;
uint16_t xCmd=X_CENTER,yCmd=Y_CENTER,rotCmd=ROT_NEUTRAL;
void setX(uint16_t us){noInterrupts();xHighTicks=(us+4)/8;interrupts();xCmd=us;}
void setY(uint16_t us){noInterrupts();yHighTicks=(us+4)/8;interrupts();yCmd=us;}
void setRotor(uint16_t us){noInterrupts();rotorHighTicks=us*2;interrupts();rotCmd=us;}

enum Mode{IDLE,RESETTING,PRESET,CALIBRATING,SCANNING,ROLLING};
Mode mode=IDLE;
uint8_t stepIndex=0;
unsigned long stepStarted=0,stepDwell=0;
uint16_t rampStartX=X_CENTER,rampStartY=Y_CENTER;
uint16_t goalX=X_CENTER,goalY=Y_CENTER;
unsigned long rampStarted=0;
bool rampActive=false;

const char* modeName(){
 switch(mode){
 case RESETTING:return "RESET";
 case PRESET:return "SHAPE_TRIAL";
 case CALIBRATING:return "CALIBRATE";
 case SCANNING:return "SCAN";
 case ROLLING:return "ROLL";
 default:return "IDLE";
 }
}
void printManualAngle(uint16_t deg){
 Serial.print(F("MANUAL N-POLE TARGET: ")); Serial.print(deg); Serial.println(F(" degrees"));
 if(deg==0) Serial.println(F("N label faces UP; S label faces DOWN."));
 else if(deg==90) Serial.println(F("N label faces RIGHT; S label faces LEFT."));
 else if(deg==180) Serial.println(F("N label faces DOWN; S label faces UP."));
 else if(deg==270) Serial.println(F("N label faces LEFT; S label faces RIGHT."));
 Serial.println(F("Power OFF before hand positioning. Do not reach into an energized guard."));
}
void printLocation(){
 Serial.print(F("  X="));Serial.print(xCmd);
 Serial.print(F("us (delta="));Serial.print((int)xCmd-(int)X_CENTER);
 Serial.print(F("us), Y="));Serial.print(yCmd);
 Serial.print(F("us (delta="));Serial.print((int)yCmd-(int)Y_CENTER);
 Serial.print(F("us), ROT="));Serial.print(rotCmd);
 Serial.println(F("us; physical XY mm not calibrated; rotor angle not sensed"));
}
void beginMove(uint16_t x,uint16_t y){
 rampStartX=xCmd;rampStartY=yCmd;
 goalX=x;goalY=y;
 rampStarted=millis();rampActive=true;
}
void updateMove(){
 if(!rampActive)return;
 unsigned long dt=millis()-rampStarted;
 if(dt>=RAMP_MS){setX(goalX);setY(goalY);rampActive=false;return;}
 // Signed long arithmetic avoids unsigned wrap for reverse travel.
 long nx=(long)rampStartX+((long)goalX-(long)rampStartX)*(long)dt/(long)RAMP_MS;
 long ny=(long)rampStartY+((long)goalY-(long)rampStartY)*(long)dt/(long)RAMP_MS;
 setX((uint16_t)nx);setY((uint16_t)ny);
}
void cancelProgram(){mode=IDLE;rampActive=false;stepIndex=0;}
void stopAll(){
 cancelProgram();setRotor(ROT_NEUTRAL);armed=false;
 Serial.println(F("STOP: rotor neutral, program canceled, DISARMED. Power still ON!"));
}
void beginReset(){
 cancelProgram();setRotor(ROT_NEUTRAL);armed=false;
 mode=RESETTING;stepStarted=millis();beginMove(X_CENTER,Y_CENTER);
 Serial.println(F("RESET: rotor NEUTRAL, X/Y moving to commanded center."));
 printManualAngle(0);
 Serial.println(F("After X/Y centers and rotor stops, disconnect motor power before manual adjustment."));
}
void printStatus(){
 Serial.print(F("STATUS armed="));Serial.print(armed);
 Serial.print(F(" mode="));Serial.println(modeName());
 printLocation();
}
void beginPreset(const char* name,uint16_t x,uint16_t y,uint16_t angleDeg){
 cancelProgram();setRotor(ROT_NEUTRAL);
 mode=PRESET;stepStarted=millis();beginMove(x,y);
 Serial.print(F("SHAPE TRIAL "));Serial.println(name);
 Serial.println(F("Candidate XY placement and MANUAL angle TRIAL; shape NOT guaranteed."));
 printManualAngle(angleDeg);
 Serial.print(F("TARGET X="));Serial.print(x);Serial.print(F("us Y="));Serial.print(y);
 Serial.println(F("us; document observed curvature and magnet gap."));
}
void startCalibrate(){
 cancelProgram();setRotor(ROT_NEUTRAL);
 mode=CALIBRATING;stepIndex=0;stepStarted=millis();
 Serial.println(F("CALIBRATE: XY range 1300..1800 us, then rotor 5s each direction."));
 Serial.println(F("WARNING: wide XY range UNVERIFIED; monitor clearance; use physical cutoff."));
 Serial.println(F("Rotor reverse includes 0.5s neutral pause. Use guarded, retained magnet."));
}
void startScan(){
 cancelProgram();setRotor(ROT_NEUTRAL);
 mode=SCANNING;stepIndex=0;stepStarted=millis();
 Serial.println(F("SCAN / EXPERIMENT C: 3x3 XY commanded-position grid."));
 Serial.println(F("3-second observation at each site after ramp; rotor NEUTRAL."));
 Serial.println(F("Log strip shape, translation, tip coordinates, gap, and frame/time."));
}
void startRoll(){
 cancelProgram();setRotor(ROT_NEUTRAL);
 mode=ROLLING;stepIndex=0;stepStarted=millis();
 Serial.println(F("ROLL: 5s forward, 5s reverse; stationary XY."));
 Serial.println(F("Reverse does NOT guarantee return to original position."));
}
void nextCalibrationStep(){
 // Seven XY steps: center, X min/max, center, Y min/max, center.
 if(stepIndex < 7){
  uint16_t x=X_CENTER,y=Y_CENTER;
  switch(stepIndex){
   case 1:x=X_TEST_MIN;break;
   case 2:x=X_TEST_MAX;break;
   case 4:y=Y_TEST_MIN;break;
   case 5:y=Y_TEST_MAX;break;
  }
  Serial.print(F("CAL XY STEP "));Serial.print(stepIndex+1);
  Serial.print(F("/7 target X="));Serial.print(x);
  Serial.print(F("us Y="));Serial.print(y);Serial.println(F("us"));
  beginMove(x,y);stepStarted=millis();stepDwell=RAMP_MS+STEP_SETTLE_MS;
  ++stepIndex;
  return;
 }
 // XY is centered before rotor test. This does NOT home pole angle.
 if(stepIndex==7){
  setRotor(ROT_FWD);
  Serial.print(F("CAL ROTOR FORWARD 5s, command="));Serial.println(ROT_FWD);
  stepStarted=millis();stepDwell=CAL_ROTOR_MS;stepIndex=8;return;
 }
 if(stepIndex==8){
  setRotor(ROT_NEUTRAL);
  Serial.println(F("CAL ROTOR NEUTRAL 0.5s before reversal"));
  stepStarted=millis();stepDwell=CAL_REVERSE_PAUSE_MS;stepIndex=9;return;
 }
 if(stepIndex==9){
  setRotor(ROT_REV);
  Serial.print(F("CAL ROTOR REVERSE 5s, command="));Serial.println(ROT_REV);
  stepStarted=millis();stepDwell=CAL_ROTOR_MS;stepIndex=10;return;
 }
 setRotor(ROT_NEUTRAL);
 mode=IDLE;
 Serial.println(F("CALIBRATE COMPLETE: rotor neutral, XY at commanded center."));
 Serial.println(F("XY travel and pole orientation NOT sensor-verified."));
}
void nextScanStep(){
 if(stepIndex>=10){mode=IDLE;Serial.println(F("SCAN COMPLETE. Record observations before changing presets."));return;}
 if(stepIndex==9){
  Serial.println(F("SCAN RETURN CENTER"));beginMove(X_CENTER,Y_CENTER);
  stepDwell=RAMP_MS+STEP_SETTLE_MS;
 }else{
  const uint16_t xv[3]={X_TEST_MIN,X_CENTER,X_TEST_MAX};
  const uint16_t yv[3]={Y_TEST_MIN,Y_CENTER,Y_TEST_MAX};
  uint8_t ix=stepIndex%3,iy=stepIndex/3;
  Serial.print(F("SCAN SITE "));Serial.print(stepIndex+1);
  Serial.print(F("/9 target X="));Serial.print(xv[ix]);
  Serial.print(F("us Y="));Serial.print(yv[iy]);
  Serial.println(F("us; observe strip after move, note measured mm."));
  beginMove(xv[ix],yv[iy]);stepDwell=RAMP_MS+SCAN_OBSERVE_MS;
 }
 stepStarted=millis();++stepIndex;
}
void updateProgram(){
 updateMove();
 if(mode==IDLE)return;
 unsigned long now=millis();
 if(mode==RESETTING){
  if(!rampActive){mode=IDLE;Serial.println(F("RESET COMPLETE: manually set N pole to 0 deg (UP), with motor power OFF."));printManualAngle(0);printLocation();}
  return;
 }
 if(mode==PRESET){
  if(!rampActive){mode=IDLE;Serial.println(F("SHAPE TRIAL POSITION REACHED. Observe and log actual shape."));printLocation();}
  return;
 }
 if(mode==CALIBRATING){
  if(stepIndex==0 || (!rampActive && now-stepStarted>=stepDwell)) nextCalibrationStep();
  return;
 }
 if(mode==SCANNING){
  if(stepIndex==0 || (!rampActive && now-stepStarted>=stepDwell)) nextScanStep();
  return;
 }
 if(mode==ROLLING){
  if(stepIndex==0){
   setRotor(ROT_FWD);Serial.print(F("ROLL PHASE 1 FORWARD rotor="));Serial.println(ROT_FWD);
   stepStarted=now;stepIndex=1;
  }else if(stepIndex==1 && now-stepStarted>=ROLL_HALF_MS){
   setRotor(ROT_REV);Serial.print(F("ROLL PHASE 2 REVERSE rotor="));Serial.println(ROT_REV);
   stepStarted=now;stepIndex=2;
  }else if(stepIndex==2 && now-stepStarted>=ROLL_HALF_MS){
   setRotor(ROT_NEUTRAL);mode=IDLE;
   Serial.println(F("ROLL COMPLETE: rotor neutral. Measure net strip displacement."));
  }
 }
}
void help(){
 Serial.println(F("COMMANDS: ARM RESET SINE COSINE C V ROLL CALIBRATE SCAN EXPERIMENTC"));
 Serial.println(F("          X 1500  Y 1500  SPIN 1600  SPIN 1500  STATUS STOP HELP"));
 Serial.println(F("Manual angle reference: 0=N UP, 90=N RIGHT, 180=N DOWN, 270=N LEFT."));
 Serial.println(F("X/Y allowed 1300..1800 us; mechanical end stops NOT checked."));
 Serial.println(F("CALIBRATE: XY extremes then INJORA 5s each direction."));
 Serial.println(F("Angle suggestions are UNVALIDATED trials. Disconnect motor power before turning rotor."));
}
void handleCommand(char *line){
 if(strcmp(line,"STOP")==0 || strcmp(line,"ABORT")==0){stopAll();return;}
 if(strcmp(line,"RESET")==0){beginReset();return;}
 if(strcmp(line,"STATUS")==0){printStatus();return;}
 if(strcmp(line,"HELP")==0){help();return;}
 if(strcmp(line,"SPIN 1500")==0){setRotor(ROT_NEUTRAL);Serial.println(F("ROTOR NEUTRAL"));return;}
 if(strcmp(line,"ARM")==0){
  if(mode!=IDLE){Serial.println(F("ERR busy; STOP or RESET first"));return;}
  armed=true;Serial.println(F("ARMED"));return;
 }
 if(!armed){Serial.println(F("ERR: send ARM first"));return;}
 if(mode!=IDLE){Serial.println(F("BUSY: use STOP or RESET to interrupt"));return;}
 // Editable TRIAL presets. Calibration required before calling them shape-generating.
 if(strcmp(line,"SINE")==0){beginPreset("SINE",1475,1500,SINE_ANGLE_DEG);return;}
 if(strcmp(line,"COSINE")==0){beginPreset("COSINE",1525,1500,COSINE_ANGLE_DEG);return;}
 if(strcmp(line,"C")==0){beginPreset("C",1450,1500,C_ANGLE_DEG);return;}
 if(strcmp(line,"V")==0){beginPreset("V",1550,1500,V_ANGLE_DEG);return;}
 if(strcmp(line,"ROLL")==0){startRoll();return;}
 if(strcmp(line,"CALIBRATE")==0 || strcmp(line,"CALLIBRATE")==0){startCalibrate();return;}
 if(strcmp(line,"SCAN")==0 || strcmp(line,"EXPERIMENTC")==0){startScan();return;}
 long v=0;char extra=0;
 if(sscanf(line,"X %ld %c",&v,&extra)==1){
  if(v<X_ALLOWED_MIN || v>X_ALLOWED_MAX){Serial.println(F("ERR X range 1300..1800"));return;}
  beginMove((uint16_t)v,yCmd);Serial.println(F("OK X: ramp started"));return;
 }
 if(sscanf(line,"Y %ld %c",&v,&extra)==1){
  if(v<Y_ALLOWED_MIN || v>Y_ALLOWED_MAX){Serial.println(F("ERR Y range 1300..1800"));return;}
  beginMove(xCmd,(uint16_t)v);Serial.println(F("OK Y: ramp started"));return;
 }
 if(sscanf(line,"SPIN %ld %c",&v,&extra)==1){
  if(v<ROT_ALLOWED_MIN || v>ROT_ALLOWED_MAX){Serial.println(F("ERR SPIN range 1300..1700"));return;}
  setRotor((uint16_t)v);Serial.println(F("OK SPIN continuous; STOP or SPIN 1500 to stop"));return;
 }
 Serial.println(F("ERR: unknown command; send HELP"));
}
const uint8_t LINE_CAP=36;
char input[LINE_CAP];uint8_t inputLen=0;bool overflow=false;
void readCommands(){
 while(Serial.available()){
  char c=(char)Serial.read();
  if(c=='\n'||c=='\r'){
   if(overflow){overflow=false;inputLen=0;}
   else if(inputLen){input[inputLen]=0;handleCommand(input);inputLen=0;}
  }else if(!overflow){
   if(inputLen<LINE_CAP-1)input[inputLen++]=c;
   else{overflow=true;inputLen=0;Serial.println(F("ERR: command too long"));}
  }
 }
}
void setup(){
 Serial.begin(115200);
 setupTimers();
 Serial.println(F("ME696 EXPERIMENT CONTROLLER READY, 115200 baud"));
 Serial.println(F("Software neutral does not cut motor power."));
 Serial.println(F("To manually set N-pole angle: first disconnect motor power."));
 help();
}
void loop(){readCommands();updateProgram();}
