/*
  PlayCode - firmware Arduino Uno (ATmega328P)

  Ce firmware est un petit interpréteur : il reçoit par USB les programmes
  créés dans PlayCode (blocs), les mémorise dans l'EEPROM, puis les exécute
  tout seul, sans ordinateur, à chaque mise sous tension.

  Utilisation :
  1. Dans l'IDE Arduino, choisir la carte "Arduino Uno" et le bon port.
  2. Installer ces bibliothèques (Outils > Gérer les bibliothèques) :
       - Adafruit NeoPixel
       - LiquidCrystal I2C (Frank de Brabander)
       - TM1637 (Avishay Orpaz)
       - DHT sensor library (Adafruit), avec Adafruit Unified Sensor
     (le capteur de lumiere numerique Grove n'a besoin d'aucune bibliotheque)
     puis envoyer ce fichier (Téléverser). Servo, Wire et EEPROM sont fournies avec l'IDE.
  3. Dans PlayCode, choisir Arduino, brancher la carte en USB,
     cliquer sur "Connecter" puis sur "Téléverser".
  4. Pour arrêter le programme : débrancher la carte, ou presser le bouton Reset
     de la carte (il se relancera). PlayCode l'arrête en se connectant.

  Les broches 0 et 1 servent à la liaison USB : elles ne sont pas utilisables.

  Version du protocole : 4 (2 = LED RVB chainable + ruban, 3 = temps ecoule, 4 = ecran LCD, afficheur 4 chiffres, DHT, 5 = capteur de lumiere numerique TSL2561)
*/
#include <EEPROM.h>
#include <Servo.h>
#include <Adafruit_NeoPixel.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <TM1637Display.h>
#include <DHT.h>

#define PC_VERSION "5"
#define MAXP 900
#define NVARS 24
#define STK 20
#define CSTK 8
#define EE_DATA 5
#define NSERVO 4

int16_t stk[STK];
uint8_t sp = 0;
int16_t vars[NVARS];
uint16_t cs[CSTK];
uint8_t csp = 0;
uint16_t pc = 0;
uint16_t plen = 0;
bool running = false;
bool stopped = false;   // arret demande par PlayCode : pas de demarrage automatique
bool autoDone = false;
uint32_t waitUntil = 0;
bool waiting = false;

#define NCHAIN 10
uint8_t chain[NCHAIN][3];   // LED RVB chainable (Grove, P9813) : R, V, B de chaque LED

#define NNEO 60
Adafruit_NeoPixel strip(NNEO, 6, NEO_GRB + NEO_KHZ800);
int8_t neoPin = -1;

LiquidCrystal_I2C lcd(0x27, 16, 2);
bool lcdOn = false;
TM1637Display *d4 = NULL;
int8_t d4Pin = -1;
DHT *dht = NULL;
int8_t dhtPin = -1;

Servo servos[NSERVO];
uint8_t servoPin[NSERVO];
uint8_t nServo = 0;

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

void haltVM() {
  running = false;
  waiting = false;
}

void startVM() {
  if (!plen) return;
  pc = 0;
  sp = 0;
  csp = 0;
  waiting = false;
  for (uint8_t i = 0; i < NVARS; i++) vars[i] = 0;
  running = true;
}

void fault() {
  haltVM();
  // 3 clignotements rapides de la LED integree (D13) = erreur
  pinMode(13, OUTPUT);
  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(13, HIGH);
    delay(150);
    digitalWrite(13, LOW);
    delay(150);
  }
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

bool pinOk(int16_t p) {
  return p >= 2 && p <= 19;  // D2 a D13 puis A0 a A5 (14 a 19)
}

void servoWrite(int16_t pin, int16_t angle) {
  if (!pinOk(pin)) return;
  if (angle < 0) angle = 0;
  if (angle > 180) angle = 180;
  for (uint8_t i = 0; i < nServo; i++) {
    if (servoPin[i] == pin) { servos[i].write(angle); return; }
  }
  if (nServo >= NSERVO) return;
  servoPin[nServo] = pin;
  servos[nServo].attach(pin);
  servos[nServo].write(angle);
  nServo++;
}

void chainByte(uint8_t clk, uint8_t dat, uint8_t v) {
  for (uint8_t m = 0x80; m; m >>= 1) {
    digitalWrite(dat, (v & m) ? HIGH : LOW);
    digitalWrite(clk, LOW);
    digitalWrite(clk, HIGH);
  }
}

// LED RVB chainable : CLK = broche du port, DATA = broche suivante (comme les modules Grove)
void chainSet(int16_t clk, int16_t n, int16_t r, int16_t g, int16_t b) {
  if (clk < 2 || clk > 18 || n < 0 || n >= NCHAIN) return;
  chain[n][0] = constrain(r, 0, 255);
  chain[n][1] = constrain(g, 0, 255);
  chain[n][2] = constrain(b, 0, 255);
  uint8_t dat = clk + 1;
  pinMode(clk, OUTPUT);
  pinMode(dat, OUTPUT);
  for (uint8_t i = 0; i < 4; i++) chainByte(clk, dat, 0);
  for (uint8_t i = 0; i < NCHAIN; i++) {
    uint8_t R = chain[i][0], G = chain[i][1], B = chain[i][2];
    uint8_t pre = 0xC0 | ((~B & 0xC0) >> 2) | ((~G & 0xC0) >> 4) | ((~R & 0xC0) >> 6);
    chainByte(clk, dat, pre);
    chainByte(clk, dat, B);
    chainByte(clk, dat, G);
    chainByte(clk, dat, R);
  }
  for (uint8_t i = 0; i < 4; i++) chainByte(clk, dat, 0);
}

// Ruban de LED (Grove, WS2812) : jusqu'a 60 LED sur la broche du port
void neoSet(int16_t pin, int16_t n, int16_t r, int16_t g, int16_t b) {
  if (pin < 2 || pin > 19 || n < 0 || n >= NNEO) return;
  if (neoPin != pin) {
    if (neoPin < 0) strip.begin();
    strip.setPin(pin);
    neoPin = pin;
    strip.clear();
  }
  strip.setPixelColor(n, strip.Color(constrain(r, 0, 255), constrain(g, 0, 255), constrain(b, 0, 255)));
  strip.show();
}

void neoClear(int16_t pin) {
  if (pin < 2 || pin > 19) return;
  neoSet(pin, 0, 0, 0, 0);
  strip.clear();
  strip.show();
}

void lcdInit() {
  if (lcdOn) return;
  lcd.init();
  lcd.backlight();
  lcdOn = true;
}

void d4Show(int16_t pin, int16_t v) {
  if (pin < 2 || pin > 18) return;
  if (d4Pin != pin) {
    delete d4;
    d4 = new TM1637Display(pin, pin + 1);
    d4->setBrightness(7);
    d4Pin = pin;
  }
  d4->showNumberDec(v);
}

int16_t dhtRead(int16_t pin, bool temp) {
  if (pin < 2 || pin > 19) return 0;
  if (dhtPin != pin) {
    delete dht;
    dht = new DHT(pin, DHT11);
    dht->begin();
    dhtPin = pin;
  }
  float x = temp ? dht->readTemperature() : dht->readHumidity();
  if (isnan(x)) return 0;
  return (int16_t)x;
}

// Capteur Grove "Digital Light Sensor" (TSL2561, I2C). Sans bibliotheque.
// Adresse 0x29, 0x39 ou 0x49 : trouvee automatiquement a la premiere mesure.
uint8_t luxAddr = 0;

uint16_t luxWord(uint8_t cmd) {
  Wire.beginTransmission(luxAddr);
  Wire.write(cmd);
  Wire.endTransmission();
  Wire.requestFrom(luxAddr, (uint8_t)2);
  uint16_t lo = Wire.read();
  uint16_t hi = Wire.read();
  return (hi << 8) | lo;
}

void luxWrite(uint8_t reg, uint8_t v) {
  Wire.beginTransmission(luxAddr);
  Wire.write(0x80 | reg);
  Wire.write(v);
  Wire.endTransmission();
}

int16_t luxRead() {
  if (!luxAddr) {
    Wire.begin();
    const uint8_t ad[3] = {0x29, 0x39, 0x49};
    for (uint8_t i = 0; i < 3 && !luxAddr; i++) {
      Wire.beginTransmission(ad[i]);
      if (Wire.endTransmission() == 0) luxAddr = ad[i];
    }
    if (!luxAddr) return 0;
    luxWrite(0x00, 0x03);   // allume le capteur
    luxWrite(0x01, 0x01);   // mesure de 101 ms, gain x1
    delay(120);             // attend la premiere mesure
  }
  uint32_t c0 = ((uint32_t)luxWord(0xAC) * 0x0FE7UL) >> 6;   // mesure de 101 ms : echelle du constructeur
  uint32_t c1 = ((uint32_t)luxWord(0xAE) * 0x0FE7UL) >> 6;
  uint32_t ratio = 0;
  if (c0 != 0) ratio = (((c1 << 10) / c0) + 1) >> 1;
  uint16_t b, m;
  if (ratio <= 0x0040)      { b = 0x01f2; m = 0x01be; }
  else if (ratio <= 0x0080) { b = 0x0214; m = 0x02d1; }
  else if (ratio <= 0x00c0) { b = 0x023f; m = 0x037b; }
  else if (ratio <= 0x0100) { b = 0x0270; m = 0x03fe; }
  else if (ratio <= 0x0138) { b = 0x016f; m = 0x01fc; }
  else if (ratio <= 0x019a) { b = 0x00d2; m = 0x00fb; }
  else if (ratio <= 0x029a) { b = 0x0018; m = 0x0012; }
  else                      { b = 0;      m = 0; }
  int32_t t = (int32_t)(c0 * b) - (int32_t)(c1 * m);
  if (t < 0) t = 0;
  t = (t + 8192) >> 14;
  if (t > 32767) t = 32767;
  return (int16_t)t;
}

int16_t ultrason(int16_t pin) {
  if (!pinOk(pin)) return 0;
  pinMode(pin, OUTPUT);
  digitalWrite(pin, LOW);
  delayMicroseconds(2);
  digitalWrite(pin, HIGH);
  delayMicroseconds(5);
  digitalWrite(pin, LOW);
  pinMode(pin, INPUT);
  long d = pulseIn(pin, HIGH, 30000) / 58;
  if (d > 400) d = 400;
  return (int16_t)d;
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
    int16_t a, b, c, d, e;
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
      // tone : broche, frequence, duree (ms) ; la duree est attendue
      case 0x32: c = pop(); b = pop(); a = pop();
        if (pinOk(a)) {
          if (b >= 20 && c > 0) tone(a, (unsigned int)b, (unsigned long)c);
          waitUntil = millis() + (uint16_t)c;
          waiting = true;
        }
        break;
      case 0x33: a = pop(); if (pinOk(a)) noTone(a); break;
      case 0x60: Serial.println(pop()); break;
      case 0x61: a = prog(pc++); while (a-- > 0) Serial.write(prog(pc++)); Serial.println(); break;
      case 0x70: b = pop(); a = pop(); if (pinOk(a)) pinMode(a, b == 2 ? INPUT_PULLUP : (b ? OUTPUT : INPUT)); break;
      case 0x71: b = pop(); a = pop(); if (pinOk(a)) { pinMode(a, OUTPUT); digitalWrite(a, b ? HIGH : LOW); } break;
      case 0x72: a = pop(); if (pinOk(a)) { pinMode(a, INPUT); push(digitalRead(a) == HIGH); } else push(0); break;
      case 0x73: b = pop(); a = pop(); if (pinOk(a)) { pinMode(a, OUTPUT); analogWrite(a, constrain(b, 0, 255)); } break;
      case 0x74: a = pop(); if (a >= 0 && a <= 5) push(analogRead(a)); else push(0); break;
      case 0x75: b = pop(); a = pop(); servoWrite(a, b); break;
      case 0x76: a = pop(); push(ultrason(a)); break;
      case 0x77: e = pop(); d = pop(); c = pop(); b = pop(); a = pop(); chainSet(a, (b > 1 ? b - 1 : 0), c, d, e); break;
      case 0x78: e = pop(); d = pop(); c = pop(); b = pop(); a = pop(); neoSet(a, (b > 1 ? b - 1 : 0), c, d, e); break;
      case 0x79: a = pop(); neoClear(a); break;
      case 0x7A: push((int16_t)millis()); break;
      case 0x7B: {  // LCD : texte. colonne, ligne (pile) puis longueur et caracteres
        b = pop(); a = pop();
        uint8_t n = prog(pc++);
        lcdInit();
        lcd.setCursor(constrain(a, 0, 15), constrain(b, 0, 1));
        while (n-- > 0) lcd.write(prog(pc++));
        break;
      }
      case 0x7C: c = pop(); b = pop(); a = pop(); lcdInit(); lcd.setCursor(constrain(a, 0, 15), constrain(b, 0, 1)); lcd.print(c); lcd.print(F("     ")); break;
      case 0x7D: lcdInit(); lcd.clear(); break;
      case 0x7E: b = pop(); a = pop(); d4Show(a, b); break;
      case 0x7F: a = pop(); push(dhtRead(a, true)); break;
      case 0x80: a = pop(); push(dhtRead(a, false)); break;
      case 0x81: push(luxRead()); break;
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
  Serial.write('K');
}

void pollSerial() {
  while (Serial.available()) {
    int c = Serial.read();
    if (c == 'H') {
      Serial.print(F("PCUNO"));
      Serial.print(F(PC_VERSION));
      Serial.print(' ');
      Serial.println(plen);
    } else if (c == 'U') {
      stopped = true;
      doUpload();
    } else if (c == 'R') {
      stopped = false;
      startVM();
    } else if (c == 'X') {
      stopped = true;
      haltVM();
    }
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(1500);
  loadHeader();
  haltVM();
}

void loop() {
  pollSerial();
  // Le programme enregistre demarre tout seul 2,5 s apres la mise sous tension,
  // sauf si PlayCode a demande l'arret entre temps (connexion, nouveau programme).
  if (!autoDone && millis() > 2500) {
    autoDone = true;
    if (!stopped) startVM();
  }
  if (running) step();
}
