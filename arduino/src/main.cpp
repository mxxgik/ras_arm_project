#include <Arduino.h>
#include <ESP32Servo.h>

// ---------------------------------------------------------------------------
// Configuración
// ---------------------------------------------------------------------------
// Conexiones:
//   base      -> GPIO 14
//   hombro    -> GPIO 12
//   codo      -> GPIO 13
//   garra     -> GPIO 27
// ---------------------------------------------------------------------------
static const uint8_t NUM_JOINTS = 3;
static const uint8_t JOINT_PINS[NUM_JOINTS] = {14, 12, 13};
static const uint8_t GRIPPER_PIN = 27;

// --- Acoplamiento hombro <-> codo (biela) ---------------------------------
// Los servos del hombro (índice 1) y del codo (índice 2) están unidos por una
// biela, así que el ángulo del servo del codo no es el ángulo lógico del codo.
// Esta constante traduce cada comando a su ángulo de servo:
//
//     servo_codo = ángulo_lógico_del_codo + ELBOW_COUPLING × ángulo_del_hombro
//
// Así "codo 90" significa siempre 90° entre antebrazo y brazo, sin importar
// dónde esté el hombro.
//
// Cómo medirla en el brazo (codo fijo en 90, mover el hombro de 0 a 45):
//     el antebrazo se queda nivelado, no gira   -> +1
//     el antebrazo gira junto con el hombro     ->  0 (sin acoplamiento)
//     el antebrazo gira en sentido opuesto      -> -1
static const uint8_t SHOULDER_IDX = 1;
static const uint8_t ELBOW_IDX = 2;
static const float ELBOW_COUPLING = 0.0f;
// --------------------------------------------------------------------------

static const int JOINT_MIN_DEG = 0;
static const int JOINT_MAX_DEG = 180;
// Posición de reposo al encender, idéntica a INITIAL_POSE en el lado ROS
// (base, hombro, codo): el brazo arranca exactamente en la posición inicial.
static const float HOME_DEG[NUM_JOINTS] = {0.0f, 0.0f, 90.0f};
// La geometría de la garra invierte los comandos: 'open' mueve el servo a 90 y
// 'close' a 0, quedando la garra realmente abierta/cerrada como corresponde.
static const int GRIPPER_OPEN_DEG = 90;  // garra totalmente abierta
static const int GRIPPER_CLOSE_DEG = 0;  // garra totalmente cerrada

static const uint32_t SERIAL_BAUD = 115200;
static const size_t LINE_BUF_SIZE = 64;

// Protocolo serial (terminado en salto de línea, ASCII):
//   "J <grados> <grados> ..." -> mueve las articulaciones a los ángulos dados (0..180)
//   "G open" | "G close"      -> abre o cierra la garra
// Respuestas: "OK ..." si todo va bien, "ERR ..." si la entrada no es válida.

Servo jointServos[NUM_JOINTS];
Servo gripperServo;

static char lineBuf[LINE_BUF_SIZE];
static size_t lineLen = 0;
static bool lineOverflow = false;

// Limita un ángulo al rango permitido de las articulaciones.
static int clampDeg(float deg) {
  if (deg < JOINT_MIN_DEG) return JOINT_MIN_DEG;
  if (deg > JOINT_MAX_DEG) return JOINT_MAX_DEG;
  return static_cast<int>(lroundf(deg));
}

// Escribe ángulos lógicos en los servos: aplica el acoplamiento del codo y
// limita al rango seguro (0..180) SIEMPRE al final. Es el único punto que
// mueve las articulaciones, así el arranque y los comandos coinciden siempre.
static void writeJoints(const float angles[NUM_JOINTS]) {
  const float shoulder = angles[SHOULDER_IDX];
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    float logical = angles[i];
    if (i == ELBOW_IDX) {
      logical += ELBOW_COUPLING * shoulder;
    }
    jointServos[i].write(clampDeg(logical));
  }
}

// "J <grados> <grados> ...": primero se analizan todos los ángulos y solo se
// aplican si la cantidad coincide con NUM_JOINTS, para que un comando
// malformado nunca mueva el brazo a medias.
static void handleJoints(char *payload) {
  float angles[NUM_JOINTS];
  uint8_t count = 0;

  char *tok = strtok(payload, " \t");
  while (tok != nullptr && count < NUM_JOINTS) {
    angles[count++] = strtof(tok, nullptr);
    tok = strtok(nullptr, " \t");
  }

  if (count != NUM_JOINTS || tok != nullptr) {
    Serial.printf("ERR expected %u angles, got %u\n",
                  static_cast<unsigned>(NUM_JOINTS),
                  static_cast<unsigned>(count));
    return;
  }

  // Mueve los servos por el camino común (acoplamiento + límites al final)
  writeJoints(angles);
  Serial.print("OK J");
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    Serial.printf(" %.0f", angles[i]);
  }
  Serial.println();
}

// "G open" / "G close": mueve la garra a la posición indicada.
static void handleGripper(char *payload) {
  char *tok = strtok(payload, " \t");
  if (tok == nullptr) {
    Serial.println("ERR G expects open|close");
    return;
  }
  if (strcmp(tok, "open") == 0) {
    gripperServo.write(GRIPPER_OPEN_DEG);
    Serial.println("OK G open");
  } else if (strcmp(tok, "close") == 0) {
    gripperServo.write(GRIPPER_CLOSE_DEG);
    Serial.println("OK G close");
  } else {
    Serial.println("ERR G expects open|close");
  }
}

// Revisa qué comando llegó en la línea y lo despacha a su procesador.
static void handleLine(char *line) {
  while (*line == ' ' || *line == '\t') ++line;
  if (*line == '\0') return;

  if (line[0] == 'J' && (line[1] == ' ' || line[1] == '\t')) {
    handleJoints(line + 2);
  } else if (line[0] == 'G' && (line[1] == ' ' || line[1] == '\t')) {
    handleGripper(line + 2);
  } else {
    Serial.println("ERR unknown command (expected J or G)");
  }
}

void setup() {
  Serial.begin(SERIAL_BAUD);

  // ESP32Servo: reserva hasta 4 temporizadores para generar la señal PWM
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // Adjunta cada servo a su pin y deja el brazo en la posición de reposo,
  // usando el mismo camino de traducción que cualquier comando
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    jointServos[i].setPeriodHertz(50);
    jointServos[i].attach(JOINT_PINS[i], 500, 2400);
  }
  writeJoints(HOME_DEG);

  gripperServo.setPeriodHertz(50);
  gripperServo.attach(GRIPPER_PIN, 500, 2400);
  gripperServo.write(GRIPPER_CLOSE_DEG);

  Serial.println("READY");
}

void loop() {
  // Lee el puerto serial carácter por carácter hasta completar una línea
  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    if (c == '\n' || c == '\r') {
      if (lineOverflow) {
        Serial.println("ERR line too long");
      } else if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < LINE_BUF_SIZE - 1) {
      lineBuf[lineLen++] = c;
    } else {
      lineOverflow = true;
    }
  }
}
