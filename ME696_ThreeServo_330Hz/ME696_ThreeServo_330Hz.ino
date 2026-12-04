/*
  ME 696: Three-servo bench controller, Arduino Uno R3 (ATmega328P, 16 MHz)

    D9  : DS3245SG X servo, ~50 Hz position pulses
    D10 : DS3245SG Y servo, ~50 Hz position pulses
    D11 : INJORA 360-degree servo, ~330 Hz speed pulses

  No Servo.h: Servo.h uses Timer1 and conflicts with the 330 Hz driver.
  Timer1 generates 330 Hz pulses on D11 using two timer interrupts.
  Timer2 generates two independent ~50 Hz servo signals on D9 and D10.
  Timer0 is untouched, so millis() continues working.

  BENCH TEST ONLY. No magnet, horn, or mechanism while diagnosing.
  External verified 4.8-6V servo supply and a common ground required.
  Motor power must NOT come from Arduino 5V or through a breadboard.
  STOP sends neutral to rotor but is NOT an emergency power cutoff.
  Test one unloaded servo at a time before connecting all three.
*/

#include <Arduino.h>
#include <avr/interrupt.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

// Explicit declarations for reliable Arduino .ino preprocessing.
static inline void setTimer2Delay(uint8_t ticks);
static inline void scheduleIdleChunk();
static inline void beginXYFrame();
static void setupServoTimers();
static void setPosition(uint8_t channel, uint16_t us);
static void setRotor(uint16_t us);
static void stopRotor();
static void processCommand(char *line);

const uint8_t PIN_X = 9;
const uint8_t PIN_Y = 10;
const uint8_t PIN_ROTOR = 11;

const uint16_t POS_CENTER_US = 1500;
const uint16_t POS_MIN_US = 1400;
const uint16_t POS_MAX_US = 1600;

const uint16_t ROTOR_NEUTRAL_US = 1500;
const uint16_t ROTOR_MIN_US = 1300;    // previously tested on unloaded INJORA
const uint16_t ROTOR_MAX_US = 1700;
const unsigned long ROTOR_TIMEOUT_MS = 2000;

// Uno pins: D9=PB1, D10=PB2, D11=PB3
const uint8_t X_MASK = _BV(PB1);
const uint8_t Y_MASK = _BV(PB2);
const uint8_t ROT_MASK = _BV(PB3);
const uint8_t XY_MASK = X_MASK | Y_MASK;

// Timer1: prescaler 8 => 0.5 us per tick. 6060 ticks => ~330.03 Hz.
// COMPA is the start of each pulse, COMPB is the end.
volatile uint16_t rotorHighTicks = 3000;  // 1500 us
ISR(TIMER1_COMPA_vect) {
  PORTB |= ROT_MASK;
  OCR1B = rotorHighTicks;
}
ISR(TIMER1_COMPB_vect) {
  PORTB &= (uint8_t)~ROT_MASK;
}

// Timer2: prescaler 128 => 8 us per tick.
// One XY frame = 2500 ticks = 20 ms (~50 Hz).
// We schedule the earliest pulse falling edge, the other falling edge,
// and then the remainder of the frame in chunks <= 200 timer ticks.
const uint16_t XY_FRAME_TICKS = 2500;
const uint8_t IDLE_CHUNK_TICKS = 200;
const uint8_t MIN_SEPARATE_FALL_TICKS = 4; // combine near-simultaneous falls

volatile uint16_t xHighTicks = POS_CENTER_US / 8;
volatile uint16_t yHighTicks = POS_CENTER_US / 8;
volatile uint16_t idleTicksRemaining = 0;
volatile uint8_t xyPhase = 0;      // 0=start, 1=first fall, 2=second fall, 3=idle
volatile uint8_t firstFallMask = 0;
volatile uint8_t secondFallMask = 0;
volatile uint16_t fallDifferenceTicks = 0;
volatile uint16_t longestHighTicks = 0;

// Call only from Timer2 ISR. ticks range 4..200.
static inline void setTimer2Delay(uint8_t ticks) {
  OCR2A = ticks - 1;
}

static inline void scheduleIdleChunk() {
  uint8_t chunk = (idleTicksRemaining > IDLE_CHUNK_TICKS)
      ? IDLE_CHUNK_TICKS : (uint8_t)idleTicksRemaining;
  idleTicksRemaining -= chunk;
  setTimer2Delay(chunk);
}

static inline void beginXYFrame() {
  uint16_t x = xHighTicks;
  uint16_t y = yHighTicks;
  uint16_t shorter = (x < y) ? x : y;
  longestHighTicks = (x > y) ? x : y;
  fallDifferenceTicks = longestHighTicks - shorter;
  firstFallMask = (x <= y) ? X_MASK : Y_MASK;
  secondFallMask = (x <= y) ? Y_MASK : X_MASK;

  PORTB |= XY_MASK;
  xyPhase = 1;
  setTimer2Delay((uint8_t)shorter);
}

ISR(TIMER2_COMPA_vect) {
  if (xyPhase == 0) {
    beginXYFrame();
  } else if (xyPhase == 1) {
    if (fallDifferenceTicks >= MIN_SEPARATE_FALL_TICKS) {
      PORTB &= (uint8_t)~firstFallMask;
      xyPhase = 2;
      setTimer2Delay((uint8_t)fallDifferenceTicks);
    } else {
      PORTB &= (uint8_t)~XY_MASK;
      idleTicksRemaining = XY_FRAME_TICKS - (longestHighTicks - fallDifferenceTicks);
      xyPhase = 3;
      scheduleIdleChunk();
    }
  } else if (xyPhase == 2) {
    PORTB &= (uint8_t)~secondFallMask;
    idleTicksRemaining = XY_FRAME_TICKS - longestHighTicks;
    xyPhase = 3;
    scheduleIdleChunk();
  } else {
    if (idleTicksRemaining > 0) {
      scheduleIdleChunk();
    } else {
      beginXYFrame();
    }
  }
}

static void setupServoTimers() {
  pinMode(PIN_X, OUTPUT);
  pinMode(PIN_Y, OUTPUT);
  pinMode(PIN_ROTOR, OUTPUT);
  digitalWrite(PIN_X, LOW);
  digitalWrite(PIN_Y, LOW);
  digitalWrite(PIN_ROTOR, LOW);

  noInterrupts();

  // Timer1 (rotor, ~330 Hz) CTC mode, prescaler 8.
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1 = 0;
  OCR1A = 6059;
  OCR1B = rotorHighTicks;
  TIFR1 = _BV(OCF1A) | _BV(OCF1B);
  TIMSK1 = _BV(OCIE1A) | _BV(OCIE1B);
  TCCR1B = _BV(WGM12) | _BV(CS11);

  // Timer2 (X/Y ~50 Hz) CTC mode, prescaler 128 (8 us ticks).
  TCCR2A = 0;
  TCCR2B = 0;
  TCNT2 = 0;
  xyPhase = 0;
  OCR2A = 199;                 // first XY frame begins after 1.6 ms
  TIFR2 = _BV(OCF2A);
  TIMSK2 = _BV(OCIE2A);
  TCCR2A = _BV(WGM21);
  TCCR2B = _BV(CS22) | _BV(CS20);

  interrupts();
}

bool armed = false;
uint16_t xPulse = POS_CENTER_US;
uint16_t yPulse = POS_CENTER_US;
uint16_t rotorPulse = ROTOR_NEUTRAL_US;
unsigned long lastSpinCommand = 0;
char commandBuffer[48];
uint8_t bufferLen = 0;

static void setPosition(uint8_t channel, uint16_t us) {
  noInterrupts();
  if (channel == PIN_X) xHighTicks = (us + 4) / 8;
  else yHighTicks = (us + 4) / 8;
  interrupts();
  if (channel == PIN_X) xPulse = us;
  else yPulse = us;
}

static void setRotor(uint16_t us) {
  noInterrupts();
  rotorHighTicks = us * 2;
  interrupts();
  rotorPulse = us;
}

static void stopRotor() {
  setRotor(ROTOR_NEUTRAL_US);
}

static void processCommand(char *line) {
  if (strcmp(line, "STATUS") == 0) {
    Serial.print("armed="); Serial.print(armed);
    Serial.print(" Xus="); Serial.print(xPulse);
    Serial.print(" Yus="); Serial.print(yPulse);
    Serial.print(" ROTus="); Serial.println(rotorPulse);
    return;
  }
  if (strcmp(line, "STOP") == 0 || strcmp(line, "DISARM") == 0) {
    stopRotor();
    armed = false;
    Serial.println("STOPPED; positions held. Cut external motor power for emergency stop.");
    return;
  }
  if (strcmp(line, "ARM") == 0) {
    stopRotor();
    armed = true;
    Serial.println("ARMED; keep hands clear");
    return;
  }
  if (!armed) {
    Serial.println("ERR first send ARM");
    return;
  }

  long v = 0;
  char extra = '\0';
  if (sscanf(line, "X %ld %c", &v, &extra) == 1) {
    if (v < POS_MIN_US || v > POS_MAX_US) {
      Serial.println("ERR X range 1400..1600"); return;
    }
    setPosition(PIN_X, (uint16_t)v);
    Serial.println("OK X");
    return;
  }
  if (sscanf(line, "Y %ld %c", &v, &extra) == 1) {
    if (v < POS_MIN_US || v > POS_MAX_US) {
      Serial.println("ERR Y range 1400..1600"); return;
    }
    setPosition(PIN_Y, (uint16_t)v);
    Serial.println("OK Y");
    return;
  }
  if (sscanf(line, "SPIN %ld %c", &v, &extra) == 1) {
    if (v < ROTOR_MIN_US || v > ROTOR_MAX_US) {
      Serial.println("ERR SPIN range 1300..1700"); return;
    }
    setRotor((uint16_t)v);
    lastSpinCommand = millis();
    Serial.println("OK SPIN; auto-neutral after 2 seconds");
    return;
  }
  Serial.println("ERR use ARM, STOP, STATUS, X <us>, Y <us>, SPIN <us>");
}

void setup() {
  Serial.begin(115200);
  setupServoTimers();
  Serial.println("ME696 3-servo controller: X D9 50Hz, Y D10 50Hz, rotor D11 330Hz");
  Serial.println("No magnet. Commands: ARM / X 1500 / Y 1500 / SPIN 1700 / STOP / STATUS");
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (bufferLen > 0) {
        commandBuffer[bufferLen] = '\0';
        processCommand(commandBuffer);
        bufferLen = 0;
      }
    } else if (bufferLen < sizeof(commandBuffer) - 1) {
      commandBuffer[bufferLen++] = c;
    } else {
      bufferLen = 0;
      Serial.println("ERR command too long");
    }
  }

  if (rotorPulse != ROTOR_NEUTRAL_US &&
      millis() - lastSpinCommand >= ROTOR_TIMEOUT_MS) {
    stopRotor();
    Serial.println("ROTOR TIMEOUT -> neutral");
  }
}
