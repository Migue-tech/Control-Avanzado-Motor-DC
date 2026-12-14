//Codigo para hacer la hacer la toma de datos del motor para hacer la identificacion en linea con matlab
volatile int contador = 0;   // Variable para contar las interrupciones

const int daq = A0;       // Pin de lectura del voltaje 
const unsigned long tiempo = 300000;       // Tiempo total de la toma de datos (60 segundos)
const unsigned long tm = 400;    // Tiempo de muestreo en ms

float lectura;
float tiempo_seg;
unsigned long t_inicio;
unsigned long ultimoMuestreo = 0;

void setup() {
  
  Serial.begin(57600);
  attachInterrupt(digitalPinToInterrupt(2), interrupcion0, RISING);
  //Serial.println("Tiempo(s)\tVoltaje(V)\tRPM");

  t_inicio = millis();
  ultimoMuestreo = millis();
}

void loop() {

  // Tomar datos cada 'tm' milisegundos (500ms)
  if (millis() - ultimoMuestreo >= tm) {
    tomarYMostrarDatos();
    ultimoMuestreo = millis();
  }
}

void tomarYMostrarDatos() {
  // Leer voltaje
  lectura = analogRead(daq) * (5.0 / 1023.0);   
  tiempo_seg = (millis() - t_inicio) / 1000.0;

  // Calcular RPM (lectura segura del contador)
  noInterrupts();
  int tempContador = contador;
  contador = 0;
  interrupts();
  
  float rpm = tempContador * 30.0;  // 2 interrupciones por vuelta = 30 RPM por interrupción

  // Mostrar datos en formato de tabla
  Serial.print(tiempo_seg, 3);      // Tiempo con 3 decimales
  Serial.print("\t");
  
  Serial.print(lectura, 4);         // Voltaje con 4 decimales
  Serial.print("\t");
  
  Serial.print(rpm, 1);             // RPM con 1 decimal
  Serial.println();                 // Salto de línea después de cada fila completa
}

void interrupcion0() {
  contador++;
}
