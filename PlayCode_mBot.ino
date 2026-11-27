/*
  PlayCode - firmware mBot v1 (carte mCore, ATmega328P)

  Ce firmware est un petit interpréteur : il reçoit par USB les programmes
  créés dans PlayCode (blocs), les mémorise dans l'EEPROM, puis les exécute
  tout seul, sans ordinateur.

  Utilisation :
  1. Installer la bibliothèque Makeblock (MeMCore.h) dans l'IDE Arduino
     ou utiliser mBlock 5 en mode Arduino.
  2. Choisir la carte "Arduino Uno" (ou "mBot" dans mBlock) et envoyer ce fichier.
  3. Dans PlayCode, brancher le robot en USB, puis "Envoyer au robot".
  4. Le bouton de la carte lance et arrête le programme.

  Version du protocole : 1
*/
#include <MeMCore.h>
#include <EEPROM.h>

#define PC_VERSION "2"
#define MAXP 900
#define NVARS 24
#define STK 20
#define CSTK 8
#define EE_DATA 5

MeDCMotor motor1(M1);
MeDCMotor motor2(M2);
MeRGBLed rgbled(7, 2);
MeUltrasonicSensor ultr(PORT_3);
MeLineFollower suiveur(PORT_2);
MeLightSensor lumiere(PORT_6);
MeIR ir;
MeLEDMatrix ledMtx(PORT_4);

int16_t stk[STK];
uint8_t sp = 0;
int16_t vars[NVARS];
uint16_t cs[CSTK];
uint8_t csp = 0;
uint16_t pc = 0;
uint16_t plen = 0;
bool running = false;
bool matrixReady = false;
uint32_t waitUntil = 0;
bool waiting = false;
uint8_t lastKey = 0;
uint32_t keyTime = 0;
bool wasPressed = false;
uint32_t lastBtn = 0;

uint8_t prog(uint16_t a) {
  return EEPROM.read(EE_DATA + a);
}

bool loadHeader() {
  plen = 0;
  if (EEPROM.read(0) != 'P' || EEPROM.read(1) != 'C') return false;
  uint16_t n = EEPROM.read(2) | ((uint16_t)EEPROM.read(3) << 8);
  if (n == 0 || n > MAXP) return false;
  uint8_t sum = 0;
  for (uint16_t i = 0; i < n; i++) sum += prog(i);
  if (sum != EEPROM.read(4)) return false;
  plen = n;
  return true;
}

void leds(uint8_t r, uint8_t g, uint8_t b) {
  rgbled.setColor(0, r, g, b);
  rgbled.show();
}

void moteurs(int16_t g, int16_t d) {
  if (g > 100) g = 100;
  if (g < -100) g = -100;
  if (d > 100) d = 100;
  if (d < -100) d = -100;
  motor1.run(-g * 255 / 100);
  motor2.run(d * 255 / 100);
}

// Buzzer logiciel : pas d'appel a la fonction tone d'Arduino, car elle utilise le Timer2,
// deja pris par la bibliotheque infrarouge de Makeblock (conflit __vector_7).
uint16_t buzHalf = 0;
uint32_t buzNext = 0;
uint32_t buzEnd = 0;
bool buzLvl = false;
bool buzTimed = false;

void buzStop() {
  buzHalf = 0;
  buzLvl = false;
  digitalWrite(8, LOW);
}

void buzStart(uint16_t f, uint16_t ms) {
  if (f < 20) { buzStop(); return; }
  pinMode(8, OUTPUT);
  buzHalf = (uint16_t)(500000UL / f);
  buzNext = micros();
  buzTimed = ms > 0;
  buzEnd = millis() + ms;
}

void buzPoll() {
  if (!buzHalf) return;
  if (buzTimed && (int32_t)(millis() - buzEnd) >= 0) { buzStop(); return; }
  uint32_t now = micros();
  if ((int32_t)(now - buzNext) >= 0) {
    buzLvl = !buzLvl;
    digitalWrite(8, buzLvl);
    buzNext += buzHalf;
    if ((int32_t)(now - buzNext) > 0) buzNext = now + buzHalf;
  }
}

// On redefinit tone/noTone : si la bibliotheque Makeblock les appelle (MeBuzzer),
// elles utilisent notre buzzer logiciel et le Timer2 d'Arduino n'est plus lie.
void tone(uint8_t pin, unsigned int f, unsigned long d) {
  buzStart(f, (uint16_t)d);
}

void noTone(uint8_t pin) {
  buzStop();
}

void haltVM() {
  running = false;
  waiting = false;
  moteurs(0, 0);
  buzStop();
  leds(0, plen ? 20 : 12, plen ? 0 : 12);
}

void startVM() {
  if (!plen) return;
  pc = 0;
  sp = 0;
  csp = 0;
  waiting = false;
  for (uint8_t i = 0; i < NVARS; i++) vars[i] = 0;
  leds(0, 0, 0);
  running = true;
}

void fault() {
  haltVM();
  for (uint8_t i = 0; i < 3; i++) {
    leds(80, 0, 0);
    delay(150);
    leds(0, 0, 0);
    delay(150);
  }
  leds(0, plen ? 20 : 12, plen ? 0 : 12);
}

void push(int16_t v) {
  if (sp >= STK) {
    fault();
    return;
  }
  stk[sp++] = v;
}

int16_t pop() {
  if (sp == 0) {
    fault();
    return 0;
  }
  return stk[--sp];
}

uint16_t rd16() {
  uint16_t v = prog(pc) | ((uint16_t)prog(pc + 1) << 8);
  pc += 2;
  return v;
}

void pollIR() {
  if (ir.decode()) {
    lastKey = (ir.value >> 16) & 0xff;
    keyTime = millis();
  }
}

int16_t readKey() {
  if (lastKey && millis() - keyTime < 250) return lastKey;
  return 0;
}

int16_t readDist() {
  int d = (int)ultr.distanceCm();
  if (d > 400) d = 400;
  if (d < 0) d = 0;
  return d;
}

bool buttonPressed() {
  return analogRead(A7) < 100;
}

void showNumber(int16_t n) {
  if (!matrixReady) {
    ledMtx.setBrightness(6);
    ledMtx.setColorIndex(1);
    matrixReady = true;
  }
  char t[12];
  itoa(n, t, 10);
  ledMtx.clearScreen();
  ledMtx.drawStr(0, 7, t);
}

void step() {
  if (waiting) {
    if ((int32_t)(millis() - waitUntil) < 0) return;
    waiting = false;
  }
  for (uint8_t n = 0; n < 24 && running && !waiting; n++) {
    if (pc >= plen) {
      haltVM();
      return;
    }
    uint8_t op = prog(pc++);
    int16_t a, b, c, d;
    switch (op) {
      case 0x00: haltVM(); return;
      case 0x01: push((int8_t)prog(pc++)); break;
      case 0x02: push((int16_t)rd16()); break;
      case 0x03: a = prog(pc++); push(a < NVARS ? vars[a] : 0); break;
      case 0x04: a = prog(pc++); b = pop(); if (a < NVARS) vars[a] = b; break;
      case 0x05: b = pop(); a = pop(); push(a + b); break;
      case 0x06: b = pop(); a = pop(); push(a - b); break;
      case 0x07: b = pop(); a = pop(); push(a * b); break;
      case 0x08: b = pop(); a = pop(); push(b == 0 ? 0 : a / b); break;
      case 0x09: b = pop(); a = pop(); push(b == 0 ? 0 : a % b); break;
      case 0x0A: a = pop(); push(-a); break;
      case 0x0B: b = pop(); a = pop(); push(a == b); break;
      case 0x0C: b = pop(); a = pop(); push(a != b); break;
      case 0x0D: b = pop(); a = pop(); push(a < b); break;
      case 0x0E: b = pop(); a = pop(); push(a <= b); break;
      case 0x0F: b = pop(); a = pop(); push(a > b); break;
      case 0x10: b = pop(); a = pop(); push(a >= b); break;
      case 0x11: b = pop(); a = pop(); push(a && b); break;
      case 0x12: b = pop(); a = pop(); push(a || b); break;
      case 0x13: a = pop(); push(a == 0); break;
      case 0x14: b = pop(); a = pop(); if (b < a) { c = a; a = b; b = c; } push(a + (int16_t)random(b - a + 1)); break;
      case 0x15: pc = rd16(); break;
      case 0x16: a = pop(); b = rd16(); if (a == 0) pc = b; break;
      case 0x17: a = rd16(); if (csp >= CSTK) { fault(); return; } cs[csp++] = pc; pc = a; break;
      case 0x18: if (csp == 0) { haltVM(); return; } pc = cs[--csp]; break;
      case 0x20: a = pop(); waitUntil = millis() + (uint16_t)a; waiting = true; break;
      case 0x21: a = pop(); waitUntil = millis() + (uint32_t)(uint16_t)a * 1000UL; waiting = true; break;
      case 0x30: b = pop(); a = pop(); moteurs(a, b); break;
      case 0x31: d = pop(); c = pop(); b = pop(); a = pop(); rgbled.setColor(a, b, c, d); rgbled.show(); break;
      case 0x32: b = pop(); a = pop(); buzStart((uint16_t)a, (uint16_t)b); waitUntil = millis() + (uint16_t)b; waiting = true; break;
      case 0x33: a = pop(); buzStart((uint16_t)a, 0); break;
      case 0x34: buzStop(); break;
      case 0x40: push(readDist()); break;
      case 0x41: push(suiveur.readSensors()); break;
      case 0x42: push(lumiere.read()); break;
      case 0x43: push(buttonPressed()); break;
      case 0x44: pollIR(); push(readKey()); break;
      case 0x50: showNumber(pop()); break;
      case 0x51: if (!matrixReady) showNumber(0); ledMtx.clearScreen(); break;
      case 0x52: {  // image 16x8 : 16 octets
        uint8_t img[16];
        for (uint8_t i = 0; i < 16; i++) img[i] = prog(pc++);
        if (!matrixReady) { ledMtx.setBrightness(6); ledMtx.setColorIndex(1); matrixReady = true; }
        ledMtx.drawBitmap(0, 0, 16, img);
        break;
      }
      case 0x54: {  // texte : x, y, longueur, caracteres
        int8_t tx = (int8_t)prog(pc++);
        int8_t ty = (int8_t)prog(pc++);
        uint8_t n = prog(pc++);
        char t[41];
        if (n > 40) n = 40;
        for (uint8_t i = 0; i < n; i++) t[i] = (char)prog(pc++);
        t[n] = 0;
        if (!matrixReady) { ledMtx.setBrightness(6); ledMtx.setColorIndex(1); matrixReady = true; }
        ledMtx.clearScreen();
        ledMtx.drawStr(tx, ty, t);
        break;
      }
      case 0x60: Serial.println(pop()); break;
      case 0x61: a = prog(pc++); while (a-- > 0) Serial.write(prog(pc++)); Serial.println(); break;
      default: fault(); return;
    }
  }
}

void doUpload() {
  uint8_t h[2];
  if (Serial.readBytes(h, 2) != 2) { Serial.write('E'); return; }
  uint16_t len = h[0] | ((uint16_t)h[1] << 8);
  if (len == 0 || len > MAXP) { Serial.write('E'); return; }
  haltVM();
  EEPROM.update(0, 0);
  plen = 0;
  Serial.write('K');
  uint16_t got = 0;
  uint8_t sum = 0;
  uint8_t buf[32];
  while (got < len) {
    uint8_t n = (len - got) < 32 ? (len - got) : 32;
    if (Serial.readBytes(buf, n) != n) { Serial.write('E'); return; }
    for (uint8_t i = 0; i < n; i++) {
      EEPROM.update(EE_DATA + got + i, buf[i]);
      sum += buf[i];
    }
    got += n;
    Serial.write('k');
  }
  uint8_t chk;
  if (Serial.readBytes(&chk, 1) != 1 || chk != sum) { Serial.write('E'); return; }
  EEPROM.update(2, len & 255);
  EEPROM.update(3, len >> 8);
  EEPROM.update(4, sum);
  EEPROM.update(1, 'C');
  EEPROM.update(0, 'P');
  loadHeader();
  leds(0, 20, 0);
  Serial.write('K');
}

void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'H') {
      Serial.print(F("PCBOT"));
      Serial.print(F(PC_VERSION));
      Serial.print(' ');
      Serial.println(plen);
    } else if (c == 'U') {
      doUpload();
    } else if (c == 'R') {
      startVM();
    } else if (c == 'X') {
      haltVM();
    }
  }
}

void pollButton() {
  bool p = buttonPressed();
  if (p && !wasPressed && millis() - lastBtn > 300) {
    lastBtn = millis();
    if (running) haltVM();
    else startVM();
  }
  wasPressed = p;
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(1500);
  ir.begin();
  loadHeader();
  haltVM();
}

void loop() {
  pollSerial();
  pollButton();
  pollIR();
  buzPoll();
  if (running) step();
}
