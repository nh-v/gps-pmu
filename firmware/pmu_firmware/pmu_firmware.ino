// PMU firmware - Teensy 4.1 + Adafruit Ultimate GPS
// output: S,<cyc>,<adc> | P,<cyc> | D,<dropped> | T,<GPRMC>

#include <IntervalTimer.h>

const float FS = 7680.0;  // 128 samples/cycle at 60 Hz
IntervalTimer sampleTimer;

const uint32_t N = 4096;
volatile uint32_t bufCyc[N];
volatile uint16_t bufAdc[N];
volatile uint32_t head = 0;
uint32_t tail = 0;

volatile uint32_t ppsCyc = 0;
volatile bool newPPS = false;
uint32_t dropped = 0;

char nmea[100];
int nmeaLen = 0;

void sampleISR() {
  uint32_t c = ARM_DWT_CYCCNT;
  uint16_t v = analogRead(A0);
  uint32_t h = head;
  bufCyc[h % N] = c;
  bufAdc[h % N] = v;
  head = h + 1;
}

void ppsISR() {
  ppsCyc = ARM_DWT_CYCCNT;
  newPPS = true;
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600);  // GPS
  analogReadResolution(12);
  analogReadAveraging(1);
  pinMode(2, INPUT);
  attachInterrupt(digitalPinToInterrupt(2), ppsISR, RISING);
  sampleTimer.begin(sampleISR, 1000000.0 / FS);
}

void loop() {
  // buffer overflowed, skip ahead
  uint32_t h = head;
  if (h - tail > N) {
    dropped += (h - tail) - N + 64;
    tail = h - N + 64;
  }

  while (tail != head) {
    uint32_t i = tail % N;
    Serial.print("S,");
    Serial.print(bufCyc[i]);
    Serial.print(',');
    Serial.println(bufAdc[i]);
    tail++;
  }

  if (newPPS) {
    newPPS = false;
    Serial.print("P,");
    Serial.println(ppsCyc);
    Serial.print("D,");
    Serial.println(dropped);
    dropped = 0;
  }

  while (Serial1.available()) {
    char ch = Serial1.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      nmea[nmeaLen] = 0;
      if (strncmp(nmea, "$GPRMC", 6) == 0) {
        Serial.print("T,");
        Serial.println(nmea);
      }
      nmeaLen = 0;
    } else if (nmeaLen < 99) {
      nmea[nmeaLen++] = ch;
    }
  }
}
