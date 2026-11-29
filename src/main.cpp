#include <Arduino.h>
#include <AccelStepper.h>
#include <MultiStepper.h>

// ==========================================
// 1. DEFINICIÓN DE PINES (RAMPS 1.6)
// ==========================================
// Motor 1 -> Socket X (theta1)
#define M1_STEP   54
#define M1_DIR    55
#define M1_ENABLE 38

// Motor 2 -> Socket Y (theta2)
#define M2_STEP   60
#define M2_DIR    61
#define M2_ENABLE 56

// Motor 3 -> Socket E0 (theta3)
#define M3_STEP   26
#define M3_DIR    28
#define M3_ENABLE 24

// Motor 4 -> Socket E1 (theta4)
#define M4_STEP   36
#define M4_DIR    34
#define M4_ENABLE 30

#define LED_PIN   13

// ==========================================
// 2. CONFIGURACIÓN MECÁNICA POR EJE
// ==========================================
const float PASOS_MOTOR = 200.0; // NEMA 17 estándar (1.8° por paso)

// Micropasos configurados con jumpers debajo de cada DRV8825 (1, 2, 4, 8, 16 o 32)
const float MICROSTEP[4] = {32.0, 4.0, 16.0, 16.0};

// Relación de reducción mecánica de cada eje (Ej. 1.0 directo, 3.0 si tienes polea 20T->60T)
const float REDUCCION[4] = {4.0, 5.0, 1.0, 1.0};

// Invertir sentido de giro si algún motor gira al revés respecto a la gráfica 3D
const bool INVERTIR_DIR[4] = {false, false, false, false};

// Velocidad máxima en pasos/segundo por eje (MultiStepper escala los demás proporcionalmente)
const float VEL_MAX[4] = {2000.0, 2000.0, 2000.0, 2000.0};

float pasosPorGrado[4];

// ==========================================
// 3. INSTANCIAS DE MOTORES
// ==========================================
AccelStepper motor1(AccelStepper::DRIVER, M1_STEP, M1_DIR);
AccelStepper motor2(AccelStepper::DRIVER, M2_STEP, M2_DIR);
AccelStepper motor3(AccelStepper::DRIVER, M3_STEP, M3_DIR);
AccelStepper motor4(AccelStepper::DRIVER, M4_STEP, M4_DIR);

MultiStepper grupoMotores;
String bufferSerial = "";

void procesarComando(String cmd);
void configurarMotor(AccelStepper &m, int idx, int pinEnable);

void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);

  // Calcular factor de conversión (pasos por grado) para cada eje
  for (int i = 0; i < 4; i++) {
    pasosPorGrado[i] = (PASOS_MOTOR * MICROSTEP[i] * REDUCCION[i]) / 360.0;
  }

  // Configurar los 4 drivers DRV8825
  configurarMotor(motor1, 0, M1_ENABLE);
  configurarMotor(motor2, 1, M2_ENABLE);
  configurarMotor(motor3, 2, M3_ENABLE);
  configurarMotor(motor4, 3, M4_ENABLE);

  // Registrar los 4 motores en el controlador sincronizado
  grupoMotores.addStepper(motor1);
  grupoMotores.addStepper(motor2);
  grupoMotores.addStepper(motor3);
  grupoMotores.addStepper(motor4);

  Serial.println("RAMPS 1.6 4-DOF (X, Y, E0, E1) Lista.");
}

void loop() {
  // Lectura serial no bloqueante
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n') {
      procesarComando(bufferSerial);
      bufferSerial = "";
    } else if (c != '\r') {
      bufferSerial += c;
    }
  }

  // Ejecuta los pasos de los 4 motores de forma sincronizada
  grupoMotores.run();
}

void configurarMotor(AccelStepper &m, int idx, int pinEnable) {
  m.setEnablePin(pinEnable);
  // setPinsInverted(directionInvert, stepInvert, enableInvert) -> DRV8825 habilita en LOW
  m.setPinsInverted(INVERTIR_DIR[idx], false, true);
  m.enableOutputs();
  m.setMaxSpeed(VEL_MAX[idx]);
}

void procesarComando(String cmd) {
  cmd.trim();

  if (cmd.startsWith("A:")) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));

    String datos = cmd.substring(2);
    float angulos[4] = {0.0, 0.0, 0.0, 0.0};
    long posicionesObjetivo[4];

    // Extraer los 4 ángulos separados por coma
    int inicio = 0;
    for (int i = 0; i < 4; i++) {
      int coma = datos.indexOf(',', inicio);
      if (coma == -1) {
        angulos[i] = datos.substring(inicio).toFloat();
        break;
      } else {
        angulos[i] = datos.substring(inicio, coma).toFloat();
        inicio = coma + 1;
      }
    }

    // Convertir cada ángulo a pasos absolutos
    for (int i = 0; i < 4; i++) {
      posicionesObjetivo[i] = lround(angulos[i] * pasosPorGrado[i]);
    }

    // Enviar objetivos sincronizados a MultiStepper
    grupoMotores.moveTo(posicionesObjetivo);

    Serial.print("OK -> ");
    Serial.print(angulos[0]); Serial.print(", ");
    Serial.print(angulos[1]); Serial.print(", ");
    Serial.print(angulos[2]); Serial.print(", ");
    Serial.println(angulos[3]);
  }
  else if (cmd.startsWith("CAL:")) {
    String datos = cmd.substring(4);
    float angCal[4] = {0.0, 0.0, 0.0, 0.0};

    // Extraer los 4 ángulos reales de la postura de calibración (ej. CAL:0.0,-90.0,0.0,0.0)
    int inicio = 0;
    for (int i = 0; i < 4; i++) {
      int coma = datos.indexOf(',', inicio);
      if (coma == -1) {
        angCal[i] = datos.substring(inicio).toFloat();
        break;
      } else {
        angCal[i] = datos.substring(inicio, coma).toFloat();
        inicio = coma + 1;
      }
    }

    // Energizar y bloquear los 4 motores
    motor1.enableOutputs();
    motor2.enableOutputs();
    motor3.enableOutputs();
    motor4.enableOutputs();

    // Fijar la posición actual en los pasos equivalentes a los ángulos DH reales
    motor1.setCurrentPosition(lround(angCal[0] * pasosPorGrado[0]));
    motor2.setCurrentPosition(lround(angCal[1] * pasosPorGrado[1]));
    motor3.setCurrentPosition(lround(angCal[2] * pasosPorGrado[2]));
    motor4.setCurrentPosition(lround(angCal[3] * pasosPorGrado[3]));

    Serial.print("CAL_OK -> ");
    Serial.print(angCal[0]); Serial.print(", ");
    Serial.print(angCal[1]); Serial.print(", ");
    Serial.print(angCal[2]); Serial.print(", ");
    Serial.println(angCal[3]);
  }
  else if (cmd == "LOCK") {
    // Re-energiza los motores si se canceló la calibración, conservando su posición previa
    motor1.enableOutputs();
    motor2.enableOutputs();
    motor3.enableOutputs();
    motor4.enableOutputs();
    Serial.println("MOTORES_BLOQUEADOS");
  }
  else if (cmd == "FREE") {
    // Libera los motores para mover el brazo a mano
    motor1.disableOutputs();
    motor2.disableOutputs();
    motor3.disableOutputs();
    motor4.disableOutputs();
    Serial.println("MOTORES_LIBRES");
  }
}