/*
  Control de motores del recolector de nopales (ESP32)
  - 4 x BTS7960 (orugas, dos por lado con la misma señal), 1 x TB6600 (riel),
    2 faros con MOSFET, 2 finales de carrera y lectura de 2 baterías
  - Recibe comandos de texto por USB serial desde la Raspberry Pi

  Comandos (una línea terminada en \n):
    M <izq> <der>   Orugas, de -255 a 255 (negativo = reversa)
    R <pos>         Riel: mover a la posición absoluta en pasos
    V <pasos/s>     Riel: velocidad constante (+ adelante, - atrás, 0 = frenar).
                    La Pi lo repite cada 100 ms; si deja de llegar 400 ms, frena.
    L <del> <tras>  Faros delantero y trasero, de 0 a 255
    P               Pregunta la posición actual del riel (pasos)
    Z               Define la posición actual del riel como 0 (inicio)
    S               Parar todo (inmediato)
    F               Estado de los finales de carrera (1 = presionado)
    B               Voltaje de las dos baterías

  Protecciones de las orugas:
    - Rampa: la potencia sube y baja de forma gradual, sin saltos.
    - Inversión: al cambiar de sentido primero baja a 0, espera una
      pausa con el motor sin potencia y luego sube en el otro sentido.
    - Watchdog: sin comando M durante 400 ms, se detienen.
    - PWM_MAX: límite de potencia.

  Protección del riel:
    - Cada final de carrera bloquea solo el movimiento hacia su extremo.
*/

#include <AccelStepper.h>

// ---------- Pines ----------
// Oruga izquierda (BTS7960)
const int IZQ_RPWM = 25;
const int IZQ_LPWM = 26;
const int IZQ_EN   = 21;   // R_EN y L_EN unidos
// Oruga derecha (BTS7960)
const int DER_RPWM = 32;
const int DER_LPWM = 33;
const int DER_EN   = 19;   // R_EN y L_EN unidos
// Riel (TB6600), cableado de cátodo común:
//   GPIO22 -> PUL+     GPIO23 -> DIR+     (ENA+ / ENA- sin conectar)
//   PUL-  y DIR-  -> GND del ESP32
const int PIN_STEP = 22;   // PUL+
const int PIN_DIR  = 23;   // DIR+
const int PIN_ENA  = 18;   // ENA+ (opcional; en el TB6600 la señal activa deja el motor libre)
// Faros (MOSFET)
const int FARO_DEL  = 16;
const int FARO_TRAS = 17;
// Baterías: divisor de voltaje 47 kΩ / 10 kΩ (motores en 36, control en 39)
const int PIN_BAT1 = 36, PIN_BAT2 = 39;
const float DIV_BAT1 = 5.7, DIV_BAT2 = 5.59;     // factor de cada divisor, calibrado con multímetro

// ---------- Opciones del riel ----------
// Límites por software muy amplios: los extremos reales los marcan los finales de carrera
const long RIEL_MIN_PASOS = -100000;
const long RIEL_MAX_PASOS = 1000000;
const bool WATCHDOG_RIEL = false;  // true = frenar también los movimientos R sin latido
const float VEL_MAX_RIEL = 999;   // pasos/s (unos 25 mm/s con 40 pasos/mm)
const float ACEL_RIEL    = 999;   // pasos/s^2
const int LIM_MIN = 34;          // extremo de inicio
const int LIM_MAX = 35;          // extremo final
const int FC_PULSADO = HIGH;     // HIGH con interruptores NC; LOW con NO

// ---------- Parámetros ----------
const uint32_t FREQ_MOTORES = 20000;   // 20 kHz: sin silbido audible
const uint32_t FREQ_FAROS   = 5000;
const uint8_t  RESOLUCION   = 8;       // 0 a 255

const int PWM_MAX = 200;                    // potencia máxima de las orugas
const int PASO_RAMPA = 5;                   // cambio de PWM en cada paso
const unsigned long INTERVALO_RAMPA = 10;   // ms entre pasos
const unsigned long PAUSA_INVERSION = 150;  // ms sin potencia al invertir
const unsigned long TIEMPO_WATCHDOG = 400;  // ms sin comando M = detener

// ---------- Estado de las orugas ----------
struct Oruga {
  int pinR;
  int pinL;
  int objetivo;               // lo que pide la Pi
  int actual;                 // lo que se aplica ahora
  unsigned long ultimoPaso;
  unsigned long pausaHasta;   // no aplicar potencia antes de este instante
};

Oruga izq = {IZQ_RPWM, IZQ_LPWM, 0, 0, 0, 0};
Oruga der = {DER_RPWM, DER_LPWM, 0, 0, 0, 0};

AccelStepper riel(AccelStepper::DRIVER, PIN_STEP, PIN_DIR);

unsigned long ultimoComandoM = 0;
bool rielEnVelocidad = false;      // true mientras el riel obedece comandos V
unsigned long ultimoV = 0;
char buffer[48];
uint8_t indice = 0;

// ---------- Funciones ----------
void aplicarPWM(const Oruga &o) {
  if (o.actual >= 0) {
    ledcWrite(o.pinR, o.actual);
    ledcWrite(o.pinL, 0);
  } else {
    ledcWrite(o.pinR, 0);
    ledcWrite(o.pinL, -o.actual);
  }
}

// Mueve 'actual' hacia 'objetivo' con rampa y pausa al invertir
void actualizarOruga(Oruga &o) {
  unsigned long ahora = millis();

  if (ahora < o.pausaHasta) {          // en pausa: sin potencia
    o.actual = 0;
    aplicarPWM(o);
    return;
  }
  if (ahora - o.ultimoPaso < INTERVALO_RAMPA) return;
  o.ultimoPaso = ahora;

  int destino = o.objetivo;
  // Si el destino es del sentido contrario, primero bajar a 0
  if ((o.actual > 0 && destino < 0) || (o.actual < 0 && destino > 0)) {
    destino = 0;
  }

  if (o.actual < destino) {
    o.actual = min(o.actual + PASO_RAMPA, destino);
  } else if (o.actual > destino) {
    o.actual = max(o.actual - PASO_RAMPA, destino);
  }

  // Llegó a 0 por una inversión: esperar antes de subir al otro lado
  if (o.actual == 0 && o.objetivo != 0 && destino == 0) {
    o.pausaHasta = ahora + PAUSA_INVERSION;
  }
  aplicarPWM(o);
}

void pedirOruga(Oruga &o, int valor) {
  o.objetivo = constrain(valor, -PWM_MAX, PWM_MAX);
}

// Parada inmediata (sin rampa), con pausa antes de volver a arrancar
void pararOruga(Oruga &o) {
  o.objetivo = 0;
  o.actual = 0;
  o.pausaHasta = millis() + PAUSA_INVERSION;
  aplicarPWM(o);
}

void pararOrugas() {
  pararOruga(izq);
  pararOruga(der);
}

// Voltaje de una batería: promedio de 16 lecturas por el factor del divisor
float leerBateria(int pin, float div) {
  long s = 0;
  for (int i = 0; i < 16; i++) s += analogReadMilliVolts(pin);
  return s / 16.0 / 1000.0 * div;
}

// Riel a velocidad: usa los límites como destino y AccelStepper acelera,
// frena y revierte con rampa. Al llegar a un límite frena solo.
void velocidadRiel(long v) {
  if (v > 0) {
    rielEnVelocidad = true;
    riel.setMaxSpeed(min((float)v, VEL_MAX_RIEL));
    riel.moveTo(RIEL_MAX_PASOS);
  } else if (v < 0) {
    rielEnVelocidad = true;
    riel.setMaxSpeed(min((float)(-v), VEL_MAX_RIEL));
    riel.moveTo(RIEL_MIN_PASOS);
  } else if (rielEnVelocidad) {
    rielEnVelocidad = false;
    riel.stop();                    // frena con rampa
  }
}

// Interpreta un comando recibido por serial
void procesarLinea(char *s) {
  switch (s[0]) {
    case 'M': {
      int a, b;
      if (sscanf(s + 1, "%d %d", &a, &b) == 2) {
        pedirOruga(izq, a);
        pedirOruga(der, b);
        ultimoComandoM = millis();
        Serial.println("OK");
      }
      break;
    }
    case 'R': {
      long pos;
      if (sscanf(s + 1, "%ld", &pos) == 1) {
        rielEnVelocidad = false;
        riel.setMaxSpeed(VEL_MAX_RIEL);
        riel.moveTo(constrain(pos, RIEL_MIN_PASOS, RIEL_MAX_PASOS));
        Serial.println("OK");
      }
      break;
    }
    case 'V': {
      long v;
      if (sscanf(s + 1, "%ld", &v) == 1) {
        ultimoV = millis();
        velocidadRiel(v);
        Serial.println("OK");
      }
      break;
    }
    case 'L': {
      int d, t;
      if (sscanf(s + 1, "%d %d", &d, &t) == 2) {
        ledcWrite(FARO_DEL,  constrain(d, 0, 255));
        ledcWrite(FARO_TRAS, constrain(t, 0, 255));
        Serial.println("OK");
      }
      break;
    }
    case 'Z':
      riel.setCurrentPosition(0);
      Serial.println("OK");
      break;
    case 'P':
      Serial.println(riel.currentPosition());
      break;
    case 'S':
      pararOrugas();
      rielEnVelocidad = false;
      riel.setCurrentPosition(riel.currentPosition());  // frena el riel
      Serial.println("OK");
      break;
    case 'F':      // 1 = interruptor presionado
      Serial.print("MIN="); Serial.print(digitalRead(LIM_MIN) == FC_PULSADO);
      Serial.print(" MAX="); Serial.println(digitalRead(LIM_MAX) == FC_PULSADO);
      break;
    case 'B':
      Serial.print("B ");
      Serial.print(leerBateria(PIN_BAT1, DIV_BAT1), 2);
      Serial.print(" ");
      Serial.println(leerBateria(PIN_BAT2, DIV_BAT2), 2);
      break;
  }
}

// Junta caracteres hasta fin de línea y procesa cada comando completo
void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (indice > 0) {
        buffer[indice] = '\0';
        procesarLinea(buffer);
        indice = 0;
      }
    } else if (indice < sizeof(buffer) - 1) {
      buffer[indice++] = c;
    }
  }
}

// ---------- Programa ----------
void setup() {
  Serial.begin(115200);

  // Finales de carrera (resistencia de pull-up externa)
  pinMode(LIM_MIN, INPUT);
  pinMode(LIM_MAX, INPUT);

  // Habilitar los drivers de las orugas
  pinMode(IZQ_EN, OUTPUT);  digitalWrite(IZQ_EN, HIGH);
  pinMode(DER_EN, OUTPUT);  digitalWrite(DER_EN, HIGH);

  // Rango completo del ADC (hasta ~3.1 V) para leer las baterías
  analogSetPinAttenuation(PIN_BAT1, ADC_11db);
  analogSetPinAttenuation(PIN_BAT2, ADC_11db);

  // Canales PWM de orugas y faros; todo arranca apagado
  ledcAttach(IZQ_RPWM, FREQ_MOTORES, RESOLUCION);
  ledcAttach(IZQ_LPWM, FREQ_MOTORES, RESOLUCION);
  ledcAttach(DER_RPWM, FREQ_MOTORES, RESOLUCION);
  ledcAttach(DER_LPWM, FREQ_MOTORES, RESOLUCION);
  ledcAttach(FARO_DEL,  FREQ_FAROS, RESOLUCION);
  ledcAttach(FARO_TRAS, FREQ_FAROS, RESOLUCION);
  pararOrugas();
  ledcWrite(FARO_DEL, 0);
  ledcWrite(FARO_TRAS, 0);

  // TB6600: la señal ENA activa (con corriente en el opto) DESHABILITA el motor.
  // En LOW (opto apagado) el motor queda habilitado. Sin ENA cableado no tiene efecto.
  pinMode(PIN_ENA, OUTPUT);
  digitalWrite(PIN_ENA, LOW);

  riel.setMaxSpeed(VEL_MAX_RIEL);
  riel.setAcceleration(ACEL_RIEL);
  riel.setMinPulseWidth(10);    // microsegundos (el TB6600 pide >= 2.2 us)
}

void loop() {
  leerSerial();

  // Watchdog: sin comandos de movimiento, detener las orugas
  bool movimiento = (izq.actual != 0 || izq.objetivo != 0 ||
                     der.actual != 0 || der.objetivo != 0);
  if (movimiento && millis() - ultimoComandoM > TIEMPO_WATCHDOG) {
    pararOrugas();
  }

  // Watchdog del riel (si está activado): sin latido, frenar con rampa
  if (WATCHDOG_RIEL && millis() - ultimoComandoM > TIEMPO_WATCHDOG && riel.distanceToGo() != 0) {
    if (riel.speed() == 0) {
      riel.setCurrentPosition(riel.currentPosition());  // aún no arrancó
    } else {
      riel.stop();                                      // frena con rampa
    }
  }
  
  // Watchdog de V: si la Pi deja de mandar V, frenar el riel con rampa
  if (rielEnVelocidad && millis() - ultimoV > TIEMPO_WATCHDOG) {
    rielEnVelocidad = false;
    riel.stop();
  }

  actualizarOruga(izq);
  actualizarOruga(der);

  // Finales de carrera
  bool enMin = (digitalRead(LIM_MIN) == FC_PULSADO);
  bool enMax = (digitalRead(LIM_MAX) == FC_PULSADO);
  long falta = riel.distanceToGo();
  if ((enMin && falta < 0) || (enMax && falta > 0)) {   // solo bloquea hacia ese extremo
    riel.setCurrentPosition(riel.currentPosition());     // frena en seco
    rielEnVelocidad = false;
  }

  riel.run();                                            // genera los pulsos del riel
}
