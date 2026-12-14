// Arduino Code - Motor PID Control 
//Este el codigo para recibir la señal u de matlab y controlar el motor
 // Pines de conexión para el L298N
const int ENA = 9;   // Pin PWM para control de velocidad motor A
const int IN3 = 8;   // Pin de dirección 1 motor A
const int IN4 = 7;   // Pin de dirección 2 motor A

void setup() {
  
  pinMode(ENA, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, HIGH);
  
  Serial.begin(57600);

}

void loop() {
  
  String pwmCom = Serial.readStringUntil('\n');
  
  // Solo procesa si recibió algo
  if (pwmCom.length() > 0) {
    int pwmVal = pwmCom.toInt();
    pwmVal = constrain(pwmVal, 0, 255);
    analogWrite(ENA, pwmVal);
    //delay(500);
  }
  
  // El loop continúa incluso si no hay datos
}
    
