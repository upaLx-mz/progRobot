#include<Arduino.h>
#include <AccelStepper.h>

// Pines del Eje X en RAMPS 1.6
#define X_STEP_PIN   54
#define X_DIR_PIN    55
#define X_ENABLE_PIN 38

// Pin del LED integrado en Arduino Mega (para confirmar recepción visualmente)
#define LED_PIN      13

// Configuración mecánica del motor NEMA 17 (200 pasos nativos)
// Ajusta MICROSTEPPING según los jumpers en la RAMPS (1, 2, 4, 8, 16 o 32)
const float PASOS_MOTOR   = 200.0;
const float MICROSTEPPING = 16.0;  // 16 = jumper solo en MS3 (3200 pasos/vuelta)
const float RELACION_REDUCCION = 1.0; // Cámbialo si usas poleas/engranes (ej. 3.0)

const float PASOS_POR_GRADO = (PASOS_MOTOR * MICROSTEPPING * RELACION_REDUCCION) / 360.0;

// Instancia del motor en modo DRIVER (STEP, DIR)
AccelStepper motor1(AccelStepper::DRIVER, X_STEP_PIN, X_DIR_PIN);

String bufferSerial = "";

void procesarComando(String cmd);

void setup() {
  Serial.begin(115200); // Asegúrate que coincida con los baudios de tu serial_comm.py
  pinMode(LED_PIN, OUTPUT);

  // Configurar pin ENABLE (en DRV8825 se activa en LOW)
  motor1.setEnablePin(X_ENABLE_PIN);
  motor1.setPinsInverted(false, false, true); // Invertir solo ENABLE
  motor1.enableOutputs();

  // Velocidad y aceleración suave para pruebas
  motor1.setMaxSpeed(2000.0);     // Pasos por segundo
  motor1.setAcceleration(1000.0); // Pasos por segundo^2

  Serial.println("RAMPS 1.6 Lista esperando comandos A:t1,t2,t3,t4");
}

void loop() {
  // 1. Leer datos entrantes desde Python sin bloquear el movimiento del motor
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      procesarComando(bufferSerial);
      bufferSerial = "";
    } else if (c != '\r') {
      bufferSerial += c;
    }
  }

  // 2. Ejecutar los pasos pendientes hacia la posición objetivo
  motor1.run();
}

void procesarComando(String cmd) {
  cmd.trim();

  // Verificar protocolo "A:t1,t2,t3,t4"
  if (cmd.startsWith("A:")) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN)); // Parpadea LED al recibir dato válido

    String datos = cmd.substring(2); // Quitar "A:"
    int coma1 = datos.indexOf(',');

    if (coma1 > 0) {
      // Extraer el primer ángulo (theta1)
      float theta1 = datos.substring(0, coma1).toFloat();

      // Convertir grados a pasos absolutos y fijar objetivo
      long pasosObjetivo = lround(theta1 * PASOS_POR_GRADO);
      motor1.moveTo(pasosObjetivo);

      // Confirmar por serial (útil para depurar en Python)
      Serial.print("OK -> Theta1: ");
      Serial.print(theta1);
      Serial.print(" deg | Pasos: ");
      Serial.println(pasosObjetivo);
    }
  }
  else if (cmd == "CAL") {
    // Rutina simulada de calibración para probar el botón Calibrar
    motor1.setCurrentPosition(0);
    Serial.println("CAL_OK");
  }
}