// ============================================================================
// Sketch Uji Photoelectric Encoder — Arduino Nano (ATmega328P)
// Koneksi:
//   - Encoder Kiri  OUT -> D2 (INT0)
//   - Encoder Kanan OUT -> D3 (INT1)
//   - VCC -> 5V (atau sesuai spesifikasi modul sensor Anda)
//   - GND -> GND
// Baud rate: 115200
// Kirim huruf 'r' lewat Serial untuk reset hitungan ke 0.
// ============================================================================

const uint8_t PIN_ENC_L = 2; // D2 (INT0)
const uint8_t PIN_ENC_R = 3; // D3 (INT1)

volatile long countL = 0;
volatile long countR = 0;

void isrEncLeft() {
  countL++;
}

void isrEncRight() {
  countR++;
}

long readAtomic(volatile long* ptr) {
  noInterrupts();
  long val = *ptr;
  interrupts();
  return val;
}

void resetCounts() {
  noInterrupts();
  countL = 0;
  countR = 0;
  interrupts();
}

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENC_L, INPUT_PULLUP);
  pinMode(PIN_ENC_R, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_L), isrEncLeft, RISING);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_R), isrEncRight, RISING);

  Serial.println(F("Encoder test siap. Putar roda 1 putaran penuh. Kirim 'r' untuk reset."));
}

void loop() {
  if (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == 'r' || c == 'R') {
      resetCounts();
      Serial.println(F("Hitungan di-reset ke 0."));
    }
  }

  static unsigned long lastPrint = 0;
  unsigned long now = millis();
  if (now - lastPrint >= 200) {
    lastPrint = now;
    long l = readAtomic(&countL);
    long r = readAtomic(&countR);

    Serial.print(F("ENC_L="));
    Serial.print(l);
    Serial.print(F(" | ENC_R="));
    Serial.println(r);
  }
}