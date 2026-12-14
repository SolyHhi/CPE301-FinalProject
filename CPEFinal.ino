// CPE 301 | Nathan Farinas, Kainoa Griffith, Harold Kim
#include <Arduino.h>
#include <util/delay.h>
#include <util/atomic.h>
#include <math.h>

#if !defined(__AVR_ATmega2560__) || F_CPU != 16000000UL
#error Select Arduino Mega 2560 at 16 MHz
#endif

enum { OFF, IDLE, ACTIVE, ERROR_STATE };
const char *const names[] = {"OFF","IDLE","ACTIVE","ERROR"};
uint8_t state = OFF, target = 30;
volatile bool startEdge;
uint32_t lastRequest, displayAt, unchangedAt, potAt;
uint16_t knob, anchor;
bool valid, knobReady;
float temperature;
uint8_t previousFrame[4];

ISR(INT4_vect) { startEdge = true; }

void nibble(uint8_t n, bool data) {
  PORTC = (PORTC & 3) | (data ? 128 : 0) | ((n & 1)<<5) |
          ((n & 2)<<3) | ((n & 4)<<1) | ((n & 8)>>1);
  _delay_us(1);
  PORTC |= 64;
  _delay_us(1);
  PORTC &= ~64;
  _delay_us(50);
}

void lcdByte(uint8_t b, bool data) {
  nibble(b>>4,data);
  nibble(b&15,data);
}

void lcdInit() {
  DDRC |= 0xfc;
  for (uint8_t i=0;i<50;i++) _delay_us(1000);
  nibble(3,false);
  _delay_us(5000);
  nibble(3,false);
  _delay_us(200);
  nibble(3,false);
  nibble(2,false);
  lcdByte(0x28,false);
  lcdByte(0x06,false);
  lcdByte(0x0c,false);
}

void row(uint8_t line, const char *s) {
  lcdByte(line ? 0xc0 : 0x80,false);
  for (uint8_t i=0;i<16;i++) lcdByte(*s ? *s++ : ' ',true);
}

void displayState() {
  char s[20];
  if (state==OFF) {
    row(0,"System OFF");
    row(1,"");
  } else if (state==ERROR_STATE) {
    row(0,"ERROR:");
    row(1,"Sensor Fault");
  } else {
    snprintf(s,sizeof s,"%s Set:%uC",names[state],target);
    row(0,s);
    int t = int(temperature*10+0.5f);
    if (valid) snprintf(s,sizeof s,"Temp: %d.%d C",t/10,t%10);
    else strcpy(s,"Measuring...");
    row(1,s);
  }
}

bool bus(uint8_t flags, uint8_t expected) {
  TWCR = _BV(TWINT) | _BV(TWEN) | flags;
  uint32_t began = micros();
  while (!(TWCR & _BV(TWINT))) {
    if (micros()-began >= 1500UL) { TWCR=0; return false; }
  }
  return (TWSR & 0xf8)==expected;
}

bool sendByte(uint8_t b, uint8_t expected) {
  TWDR=b;
  return bus(0,expected);
}

bool clockTransfer(uint8_t *p, bool writeTime) {
  bool ok=bus(_BV(TWSTA),8) && sendByte(0xd0,0x18) && sendByte(0,0x28);
  if (!writeTime) ok=ok && bus(_BV(TWSTA),0x10) && sendByte(0xd1,0x40);
  for (uint8_t i=0;ok && i<3;i++) {
    if (writeTime) ok=sendByte(p[i],0x28);
    else {
      ok=i<2 ? bus(_BV(TWEA),0x50) : bus(0,0x58);
      p[i]=TWDR;
    }
  }
  TWCR=_BV(TWINT)|_BV(TWSTO)|_BV(TWEN);
  uint32_t began=micros();
  while (TWCR & _BV(TWSTO)) {
    if (micros()-began>=1500UL) { TWCR=0; return false; }
  }
  return ok;
}

bool validClock(const uint8_t *p) {
  return p[0]<=0x59 && p[1]<=0x59 && p[2]<=0x23 &&
         (p[0]&15)<10 && (p[1]&15)<10 && (p[2]&15)<10;
}

char tx[512];
uint16_t head, tail;
bool overflowed;

void pump() {
  if (tail!=head && (UCSR0A & _BV(UDRE0))) {
    UDR0=tx[tail];
    tail=(tail+1)&511;
  }
}

void logEvent(const char *message) {
  uint8_t p[3];
  char line[104], stamp[16]="TIME INVALID";
  if (clockTransfer(p,false) && validClock(p))
    snprintf(stamp,sizeof stamp,"%02X:%02X:%02X",p[2],p[1],p[0]);
  snprintf(line,sizeof line,"%s | %s%s\r\n",stamp,overflowed?"LOG LOST | ":"",message);
  if (strlen(line)>((tail-head-1)&511)) { overflowed=true; return; }
  overflowed=false;
  for (char *s=line;*s;s++) { tx[head]=*s; head=(head+1)&511; }
}

void readCommand() {
  static uint8_t digits, p[3];
  static bool receiving;
  if (!(UCSR0A & _BV(RXC0))) return;
  char c=UDR0;
  if (state!=OFF) { receiving=false; return; }
  if (c=='T') { digits=0; receiving=true; return; }
  if (!receiving || c<'0' || c>'9') { receiving=false; return; }
  uint8_t &b=p[2-digits/2];
  b=(digits&1) ? b+(c-'0') : (c-'0')<<4;
  if (++digits==6) {
    receiving=false;
    logEvent(validClock(p) && clockTransfer(p,true) ? "RTC SET" : "RTC SET FAILED");
  }
}

void changeState(uint8_t next, const char *why) {
  if (next!=ACTIVE) PORTH &= ~_BV(PH6);
  uint8_t old=state;
  state=next;
  EIMSK &= ~_BV(INT4);
  startEdge=false;
  EIFR=_BV(INTF4);
  if (state==OFF) EIMSK |= _BV(INT4);
  PORTA=(PORTA&0xf0) | (1<<state);
  if (state==ACTIVE) PORTH |= _BV(PH6);
  displayState();
  char msg[72];
  snprintf(msg,sizeof msg,"%s -> %s | %s | FAN %s",names[old],names[state],why,
           state==ACTIVE?"ON":"OFF");
  logEvent(msg);
}

void restart(uint32_t now, const char *reason) {
  PORTH &= ~_BV(PH6);
  valid=false;
  temperature=0;
  displayAt=unchangedAt=now;
  potAt=now-100;
  changeState(IDLE,reason);
}

uint16_t pulseTicks(bool high) {
  uint16_t start=TCNT5;
  while (bool(PINH & _BV(PH4))==high)
    if (uint16_t(TCNT5-start)>240) return 0;
  return uint16_t(TCNT5-start);
}

const char *capture(uint8_t *frame) {
  PORTH &= ~_BV(PH4);
  DDRH |= _BV(PH4);
  uint32_t began=micros();
  while (micros()-began<20000UL) pump();
  DDRH &= ~_BV(PH4);
  PORTH |= _BV(PH4);
  _delay_us(10);
  if (!pulseTicks(true) || pulseTicks(false)<90 || pulseTicks(true)<90)
    return "DHT11 no response D7";
  for (uint8_t i=0;i<40;i++) {
    if (!pulseTicks(false)) return "DHT11 LOW timeout";
    uint16_t ticks=pulseTicks(true);
    if (!ticks) return "DHT11 HIGH timeout";
    frame[i/8]=(frame[i/8]<<1) | (ticks>96);
  }
  return nullptr;
}

const char *decode(const uint8_t *f, uint32_t now) {
  if (uint8_t(f[0]+f[1]+f[2]+f[3])!=f[4]) return "DHT11 checksum";
  if (f[0]>100 || f[1]>9 || f[3]>9 || f[2]*10+f[3]>500 ||
      !(f[0]|f[1]|f[2]|f[3])) return "DHT11 range";
  if (!valid || memcmp(previousFrame,f,4)) {
    memcpy(previousFrame,f,4);
    unchangedAt=now;
  } else if (now-unchangedAt>=600000UL) return "DHT11 unchanged 10m";
  temperature=f[2]+0.1f*f[3];
  valid=true;
  return nullptr;
}

void readKnob(uint16_t value) {
  knob=value;
  if (!knobReady) { anchor=value; knobReady=true; }
  if (abs(int(value)-int(anchor))>=32) {
    anchor=value;
    target=20+(value*15U+511U)/1023U;
  }
}

struct Button {
  bool raw, held;
  uint32_t changed;
  bool press(bool down, uint32_t now) {
    if (down!=raw) { raw=down; changed=now; }
    if (held==raw || now-changed<30) return false;
    held=raw;
    return held;
  }
} startKey, stopKey, resetKey, upKey, downKey;

void control(uint32_t now) {
  bool edge;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { edge=startEdge; startEdge=false; }
  static bool armed;
  bool low=!(PINE & _BV(PE4));
  if (edge) armed=true;
  bool start=startKey.press(low,now) && armed;
  if (!low || start || state!=OFF) armed=false;
  bool stop=stopKey.press(!(PINE & _BV(PE5)),now);
  bool reset=resetKey.press(!(PING & _BV(PG5)),now);
  bool up=upKey.press(!(PINE & _BV(PE3)),now);
  bool down=downKey.press(!(PINH & _BV(PH3)),now);
  if (stop || stopKey.held) {
    if (state!=OFF) changeState(OFF,"OFF button");
    return;
  }
  if (reset) { restart(now,"RESET"); return; }
  if (resetKey.held) return;
  if (state==OFF) { if (start) restart(now,"ON button"); return; }
  if (state==ERROR_STATE) return;

  bool first=!valid;
  bool fresh=false;
  if (now-lastRequest>=2200UL) {
    lastRequest=now;
    uint8_t frame[5]={};
    const char *fault=capture(frame);
    if (!fault) fault=decode(frame,now);
    if (fault) { changeState(ERROR_STATE,fault); return; }
    fresh=true;
  }
  if (!(PINE & _BV(PE5)) || !(PING & _BV(PG5))) {
    PORTH &= ~_BV(PH6);
    if (state==ACTIVE) changeState(IDLE,"Stop input");
    valid=false;
    return;
  }
  uint8_t before=target;
  if (now-potAt>=100UL) {
    potAt=now;
    ADCSRA |= _BV(ADSC);
    while (ADCSRA & _BV(ADSC)) {}
    readKnob(ADC);
  }
  if (up!=down) {
    if (up && target<35) target++;
    if (down && target>20) target--;
  }
  uint8_t old=state;
  if (valid && state==IDLE && temperature>target) changeState(ACTIVE,"Above setpoint");
  else if (valid && state==ACTIVE && temperature<=target-2) changeState(IDLE,"Cooled");
  if (before!=target) {
    char msg[20];
    snprintf(msg,sizeof msg,"SET=%u C",target);
    logEvent(msg);
  }
  bool minute=now-displayAt>=60000UL;
  if (minute) displayAt=now;
  if (old==state && (minute || (first && valid) || before!=target)) displayState();
  if (fresh) {
    int t=int(temperature*10+0.5f);
    char msg[64];
    snprintf(msg,sizeof msg,"%s | TEMP=%d.%d C | SET=%u C | A0=%u",names[state],t/10,t%10,target,knob);
    logEvent(msg);
  }
}

void setup() {
  PORTH &= ~_BV(PH6);
  DDRH |= _BV(PH6);
  PORTB=(PORTB & ~_BV(PB5)) | _BV(PB4);
  DDRB |= _BV(PB4)|_BV(PB5);
  DDRA |= 15;
  PORTA=(PORTA&0xf0)|1;
  DDRE &= ~0x38; PORTE |= 0x38;
  DDRG &= ~_BV(PG5); PORTG |= _BV(PG5);
  DDRH &= ~_BV(PH3); PORTH |= _BV(PH3);
  EICRB=(EICRB & ~3) | _BV(ISC41);
  DDRH &= ~_BV(PH4);
  PORTH |= _BV(PH4);
  TCCR5A=0;
  TCCR5B=_BV(CS51);
  ADMUX=_BV(REFS0);
  ADCSRB=0;
  ADCSRA=_BV(ADEN)|7;
  DIDR0 |= _BV(ADC0D);
  TWSR=0; TWBR=72;
  UCSR0A=0; UBRR0=103;
  UCSR0B=_BV(TXEN0)|_BV(RXEN0);
  UCSR0C=_BV(UCSZ01)|_BV(UCSZ00);
  lcdInit();
  changeState(OFF,"BOOT");
}

void loop() {
  pump();
  control(millis());
  readCommand();
  pump();
}
