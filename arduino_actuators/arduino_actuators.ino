const int potPin = 35;
const int IN3 = 25;
const int IN4 = 26;

int objetivo = 0;
const float TOLERANCIA = 5.0;

void setup() {
  Serial.begin(115200);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  detenerMotor();
}

void loop() {
  if (Serial.available() > 0) {
    String comando = Serial.readStringUntil('\n');
    comando.trim();

    if (comando.length() > 0) {
      int valor = comando.toInt();
      if (valor >= 0 && valor <= 100) {
        objetivo = valor;
      }
    }
  }

  int adc = analogRead(potPin);
  float posicion = adc * 100.0 / 4095.0;
  float error = objetivo - posicion;

  if (abs(error) <= TOLERANCIA) {
    detenerMotor();
  } else if (error > 0) {
    analogWrite(IN3, 0);
    analogWrite(IN4, 255);
  } else {
    analogWrite(IN3, 255);
    analogWrite(IN4, 0);
  }

  Serial.print(objetivo);
  Serial.print('\t');
  Serial.println(posicion, 2);

  delay(50);
}

void detenerMotor() {
  analogWrite(IN3, 0);
  analogWrite(IN4, 0);
}
