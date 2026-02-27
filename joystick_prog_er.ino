// Configurazione
const int pinX = A0;
const int pinY = A1;
const unsigned long samplePeriodMs = 20;

unsigned long lastSampleTime = 0;

void setup() {
  Serial.begin(115200);   // Baud rate
  delay(1000);            // Attesa stabilizzazione comunicazione
}

void loop() {
  unsigned long now = millis();

  if (now - lastSampleTime >= samplePeriodMs) {
    lastSampleTime = now;

    int xVal = analogRead(pinX);  
    int yVal = analogRead(pinY);  /

    // Comunicazione
    Serial.print(xVal);
    Serial.print(",");
    Serial.println(yVal);
  }
}

