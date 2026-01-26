#include <EEPROM.h>
#include <SDI12.h>
#include <avr/interrupt.h>
#include <avr/sleep.h>

#include "config.h"

#define BUS_PIN 8
#define INT1 9
#define INT2 10
#define CMD_LEN 4
#define EE_ADDR 0
#define MAX_RSP 75
#define CLEAR(s) (*(s) = '\0')
#define TIMEOUT 1000UL

constexpr char LF[3] = "\r\n";
volatile uint32_t int1 = 0, int2 = 0, tick = 0;
volatile bool tick = false;

void int1ISR();
void int2ISR();
char peekaddr();
void rc();
void sample();
void sleep();

SDI12 socket(BUS_PIN);
char addr;
char cmd[CMD_LEN];
char m[MAX_RSP - 3];
int len = 0;
uint32_t tick = 0;

void int1ISR() {
  static uint32_t debounce = 0;
  uint32_t now = millis();
  if (now - debounce > 5) {
    int1++;
    debounce = now;
  }
}

void int2ISR() {
  static uint32_t debounce = 0;
  uint32_t now = millis();
  if (now - debounce > 5) {
    int2++;
    debounce = now;
  }
}

char peekaddr() {
  char c = EEPROM.read(EE_ADDR);
  if (!isAlphaNumeric(c)) {
    c = '0';
    EEPROM.write(EE_ADDR, c);
  }
  return c;
}

void rc() {
  static char rsp[MAX_RSP];

  char a = cmd[0];
  if (a == '?')
    a = addr;
  if (addr != a)
    return;
  CLEAR(rsp + 1);
  bool rs = false;
  if (len > 1)
    switch (cmd[1]) {
      case 'I':
        strncpy(rsp + 1, REV VENDOR MODEL VERSION SERIAL, MAX_RSP - 1);
        break;
      case 'M':
        rs = true;
        snprintf(rsp + 1, MAX_RSP - 1, "%03d%d", WAIT, NUM);
        break;
      case 'D':
        if (len > 2 && cmd[2] == '0')
          strncpy(rsp + 1, m, MAX_RSP - 1);
        break;
      case 'A':
        if (len < 3)
          return;
        a = cmd[2];
        addr = a;
        EEPROM.write(EE_ADDR, addr);
        break;
    }
  rsp[0] = a;
  strcat(rsp, LF);
  socket.sendResponse(rsp);
  CLEAR(rsp);
  if (rs)
    sample();
}

void sample() {
  static char *r = "a\r\n";

  uint32_t t0 = millis();
  uint32_t dt = (t0 - tick) / 1000;
  tick = t0;

  noInterrupts();
  uint32_t c1 = int1;
  int1 = 0;
  uint32_t c2 = int2;
  int2 = 0;
  interrupts();

  CLEAR(m);
  //sprintf(m, "+%.3f+%.3f", wind, prec);

  if (millis() - t0 < (WAIT - 1) * 1000UL) {
    r[0] = addr;
    socket.sendResponse(r);
  }
}

void sleep() {
  socket.forceListen();

  set_sleep_mode(SLEEP_MODE_PWR_DOWN);
  sleep_enable();

  noInterrupts();
#if defined(BODS) && defined(BODSE)
  // Disable brown-out during sleep for lower current (if supported)
  MCUCR = MCUCR | _BV(BODSE) | _BV(BODS);
  MCUCR = (MCUCR & ~_BV(BODSE)) | _BV(BODS);
#endif
  interrupts();

  sleep_cpu();
  sleep_disable();
}

void setup() {
  addr = peekaddr();
  CLEAR(m);

  socket.begin();
  delay(500);

  pinMode(INT1, INPUT_PULLUP);
  pinMode(INT2, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(INT1), int1ISR, FALLING);
  attachInterrupt(digitalPinToInterrupt(INT2), int2ISR, FALLING);

  sleep();
}

void loop() {
  while (socket.available()) {
    char c = socket.read();
    if (c == '!') {
      socket.clearBuffer();
      socket.forceHold();
      if (len > 0) {
        rc();
        len = 0;
      }
      socket.forceListen();
    } else if (c > 0 && len < CMD_LEN)
      cmd[len++] = c;
  }

  sleep();
}
