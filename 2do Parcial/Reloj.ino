#include <Arduino.h>
#include <math.h>

// ============================================
// ARDUINO UNO - 9 ONDAS AUTOMATICAS
// PID ASIMETRICO + FILTRO EMA ADAPTATIVO
// ENCODER + SENSOR IR + L298N + TELEPLOT
// ============================================

// ============================================
// PINES
// ============================================

// L298N CANAL B
const byte IN3 = 9;
const byte IN4 = 8;
// ENB con jumper colocado

// ENCODER
const byte ENC_A = 2;
const byte ENC_B = 3;

// SENSOR INFRARROJO
const byte PIN_IR = 4;
const byte IR_ACTIVO = LOW;

// ============================================
// ENCODER Y CALIBRACION
// ============================================

const float PPR = 374.0f;

// Giro horario positivo
const int SIGNO_ENCODER = -1;

// Sentido del motor durante la busqueda
const int SENTIDO_BUSQUEDA = 1;

// PWM de calibracion
const int PWM_BUSQUEDA = 40;

// Limites de calibracion
const long MAX_PULSOS_BUSQUEDA = 561;

const unsigned long TIMEOUT_BUSQUEDA = 10000UL;
const unsigned long TIMEOUT_ENCODER = 2000UL;

// ============================================
// CONFIGURACION DE ONDAS
// ============================================

const float RPM_MIN = 10.0f;
const float RPM_MAX = 40.0f;

const float RPM_BASE = 25.0f;
const float RPM_AMPLITUD = 15.0f;

// 20 segundos por onda
const unsigned long DURACION_ONDA = 20000UL;
const float PERIODO_ONDA = 20.0f;

// ============================================
// FILTRO EXPONENCIAL ADAPTATIVO
// ============================================

// Respuesta normal del filtro
const float ALFA_SUBIDA = 0.25f;

// Respuesta mas rapida cuando bajan RPM
const float ALFA_BAJADA = 0.55f;

// ============================================
// PID ASIMETRICO
// ============================================

// Mayor KP cuando se necesita desacelerar
const float KP_SUBIDA = 2.3f;
const float KP_BAJADA = 3.4f;

const float KI = 0.8f;
const float KD = 0.18f;

// Compensacion de potencia
// Valores iniciales: ajustar segun motor
const float PWM_FF_INICIAL = 50.0f;
const float GANANCIA_FF = 2.0f;

// Limites del PWM
const int PWM_MIN = 0;
const int PWM_MAX = 175;

// Integral limitada
const float INTEGRAL_MAX = 60.0f;

// Si el motor supera la referencia
// por este margen, puede retirar potencia
const float MARGEN_FRENADO = 3.0f;

// ============================================
// SEGURIDAD
// ============================================

const float RPM_LIMITE = 100.0f;

// ============================================
// PERIODOS
// ============================================

const unsigned long DT_PID = 100UL;
const unsigned long DT_TELEPLOT = 150UL;
const unsigned long DT_RUIDO = 250UL;

// ============================================
// VARIABLES GLOBALES
// ============================================

volatile long encoderRaw = 0;

enum Estado {
  CALIBRANDO,
  EJECUTANDO,
  FALLO
};

Estado estado = CALIBRANDO;

int ondaActual = 1;

int signoMotor = 0;

int pwmActual = 0;

long origenBusqueda = 0;
long ceroEncoder = 0;
long encoderAnterior = 0;

unsigned long inicioBusqueda = 0;
unsigned long inicioOnda = 0;
unsigned long ultimoPID = 0;
unsigned long ultimaGrafica = 0;
unsigned long ultimoPulso = 0;
unsigned long ultimoRuido = 0;

// Variables de velocidad
float rpmObjetivo = 0.0f;
float rpmSinFiltro = 0.0f;
float rpmFiltrada = 0.0f;

// Variables PID
float errorRPM = 0.0f;
float integralPID = 0.0f;
float velocidadFiltradaAnterior = 0.0f;

// Diagnostico
float pwmFeedforward = 0.0f;
float correccionPID = 0.0f;

// Ruido blanco
float ruido = 0.0f;

// ============================================
// MOTOR L298N
// ============================================

void detenerMotor() {

  // IN3 = LOW, IN4 = LOW.
  // Desactiva el accionamiento solicitado.
  analogWrite(IN3, 0);
  digitalWrite(IN4, LOW);

  pwmActual = 0;
}

void moverMotor(int direccion, int pwm) {

  pwm = constrain(pwm, 0, 255);

  if (pwm <= 0 || direccion == 0) {
    detenerMotor();
    return;
  }

  if (direccion > 0) {

    digitalWrite(IN4, LOW);
    analogWrite(IN3, pwm);

  } else {

    digitalWrite(IN4, HIGH);
    analogWrite(IN3, 255 - pwm);
  }

  pwmActual = pwm;
}

// ============================================
// ENCODER
// ============================================

void contarEncoder() {

  if (digitalRead(ENC_B) == HIGH) {
    encoderRaw--;
  } else {
    encoderRaw++;
  }
}

long leerEncoder() {

  noInterrupts();

  long valor = encoderRaw;

  interrupts();

  return valor * SIGNO_ENCODER;
}

// ============================================
// SENSOR INFRARROJO
// SOLO DURANTE LA CALIBRACION
// ============================================

bool detectarIR() {

  return digitalRead(PIN_IR) == IR_ACTIVO;
}

// ============================================
// PARADA POR ERROR
// ============================================

void detenerPorError(const char *mensaje) {

  detenerMotor();

  estado = FALLO;

  Serial.print("ERROR: ");
  Serial.println(mensaje);

  Serial.println("MOTOR DESACTIVADO");
}

// ============================================
// NOMBRES DE LAS ONDAS
// ============================================

const char* nombreOnda(int numero) {

  switch (numero) {

    case 1:
      return "CONSTANTE";

    case 2:
      return "RAMPA LINEAL";

    case 3:
      return "TRAPEZOIDAL";

    case 4:
      return "SENOIDAL";

    case 5:
      return "CUADRADA";

    case 6:
      return "EXPONENCIAL";

    case 7:
      return "GAUSSIANA";

    case 8:
      return "DIENTE DE SIERRA";

    case 9:
      return "RUIDO BLANCO";

    default:
      return "DESCONOCIDA";
  }
}

// ============================================
// INICIAR NUEVA ONDA
// ============================================

void iniciarOnda(int numero) {

  ondaActual = numero;

  inicioOnda = millis();
  ultimoRuido = inicioOnda;

  // Reiniciar la integral para evitar
  // que la onda anterior afecte a la nueva.
  integralPID = 0.0f;

  ruido = 0.0f;

  // No reiniciar rpmFiltrada:
  // la velocidad del motor es continua.

  Serial.println();

  Serial.print("ONDA ");
  Serial.print(ondaActual);
  Serial.print("/9: ");

  Serial.println(nombreOnda(ondaActual));

  Serial.println("DURACION: 20 SEGUNDOS");
}

// ============================================
// BUSQUEDA INICIAL DEL CERO
// ============================================

void buscarCero() {

  unsigned long ahora = millis();

  long actual = leerEncoder();

  // El infrarrojo solo se consulta aqui.
  if (detectarIR()) {

    long pulsoMarca = actual;

    detenerMotor();

    // Confirmar deteccion
    bool marcaValida = true;

    for (byte i = 0; i < 3; i++) {

      delay(3);

      if (!detectarIR()) {
        marcaValida = false;
      }
    }

    if (!marcaValida) {

      detenerPorError("IR INESTABLE");
      return;
    }

    long recorrido =
      pulsoMarca - origenBusqueda;

    if (labs(recorrido) < 2) {

      detenerPorError(
        "NO SE IDENTIFICO EL GIRO"
      );

      return;
    }

    // Relacion entre motor y encoder
    signoMotor =
      (recorrido > 0 ? 1 : -1) *
      SENTIDO_BUSQUEDA;

    // Referencia cero
    ceroEncoder = pulsoMarca;

    Serial.println();
    Serial.println("PUNTO CERO DETECTADO");

    Serial.print("PULSO CERO: ");
    Serial.println(ceroEncoder);

    Serial.println(
      "SENSOR IR DESACTIVADO LOGICAMENTE"
    );

    // Esperar inercia
    delay(400);

    encoderAnterior = leerEncoder();

    rpmSinFiltro = 0;
    rpmFiltrada = 0;

    velocidadFiltradaAnterior = 0;
    integralPID = 0;

    pwmFeedforward = 0;
    correccionPID = 0;

    estado = EJECUTANDO;

    ultimoPID = millis();
    ultimoPulso = ultimoPID;
    ultimaGrafica = ultimoPID;

    iniciarOnda(1);

    return;
  }

  // Encoder durante busqueda
  if (actual != encoderAnterior) {

    encoderAnterior = actual;
    ultimoPulso = ahora;
  }

  // Timeout busqueda
  if (ahora - inicioBusqueda >
      TIMEOUT_BUSQUEDA) {

    detenerPorError(
      "TIEMPO DE CALIBRACION"
    );

    return;
  }

  // Limite de recorrido
  if (labs(actual - origenBusqueda) >
      MAX_PULSOS_BUSQUEDA) {

    detenerPorError(
      "RECORRIDO EXCEDIDO"
    );

    return;
  }

  // Motor sin pulsos
  if (ahora - ultimoPulso >
      TIMEOUT_ENCODER) {

    detenerPorError(
      "ENCODER SIN PULSOS"
    );

    return;
  }

  // Continuar buscando cero
  moverMotor(
    SENTIDO_BUSQUEDA,
    PWM_BUSQUEDA
  );
}

// ============================================
// GENERADOR DE 9 ONDAS
// ============================================

float generarOnda(float t) {

  t = constrain(
    t,
    0.0f,
    PERIODO_ONDA
  );

  float fase =
    2.0f * PI * t / PERIODO_ONDA;

  float rango = RPM_MAX - RPM_MIN;

  switch (ondaActual) {

    // 1 - CONSTANTE
    case 1:
      return RPM_BASE;

    // 2 - RAMPA LINEAL
    case 2:
      return RPM_MIN +
        rango * t / PERIODO_ONDA;

    // 3 - TRAPEZOIDAL
    case 3:

      if (t < 6.0f) {

        return RPM_MIN +
          rango * t / 6.0f;
      }

      if (t < 14.0f) {
        return RPM_MAX;
      }

      return RPM_MAX -
        rango * (t - 14.0f) / 6.0f;

    // 4 - SENOIDAL
    case 4:
      return RPM_BASE +
        RPM_AMPLITUD * sin(fase);

    // 5 - CUADRADA
    case 5:
      return (t < 10.0f)
        ? RPM_MIN
        : RPM_MAX;

    // 6 - EXPONENCIAL
    case 6: {

      float k = 3.0f;
      float u = t / PERIODO_ONDA;

      float normalizado =
        (exp(k * u) - 1.0f) /
        (exp(k) - 1.0f);

      return RPM_MIN +
        rango * normalizado;
    }

    // 7 - GAUSSIANA
    case 7: {

      float x =
        (t - 10.0f) / 3.0f;

      return RPM_MIN +
        rango *
        exp(-0.5f * x * x);
    }

    // 8 - DIENTE DE SIERRA
    case 8:
      return RPM_MIN +
        rango * t / PERIODO_ONDA;

    // 9 - RUIDO BLANCO
    case 9:
      return RPM_BASE + ruido;
  }

  return RPM_BASE;
}

// ============================================
// PID ASIMETRICO + FILTRO EMA ADAPTATIVO
// ============================================

void controlarPID() {

  unsigned long ahora = millis();

  // CAMBIAR DE ONDA CADA 20 SEGUNDOS
  if (ahora - inicioOnda >=
      DURACION_ONDA) {

    int siguiente = ondaActual + 1;

    if (siguiente > 9) {
      siguiente = 1;
    }

    iniciarOnda(siguiente);
  }

  unsigned long dtMs =
    ahora - ultimoPID;

  if (dtMs < DT_PID) {
    return;
  }

  ultimoPID = ahora;

  float dt =
    dtMs / 1000.0f;

  float t =
    (ahora - inicioOnda) / 1000.0f;

  // ====================================
  // RUIDO BLANCO
  // ====================================

  if (ondaActual == 9 &&
      ahora - ultimoRuido >= DT_RUIDO) {

    ultimoRuido = ahora;

    ruido =
      random(-1500, 1501) / 100.0f;
  }

  rpmObjetivo = generarOnda(t);

  // ====================================
  // MEDIR RPM DEL ENCODER
  // ====================================

  long pulsos = leerEncoder();

  long delta =
    pulsos - encoderAnterior;

  encoderAnterior = pulsos;

  rpmSinFiltro =
    delta * signoMotor * SENTIDO_BUSQUEDA *
    60.0f / (PPR * dt);

  // ====================================
  // FILTRO EMA ADAPTATIVO
  // ====================================

  float alfa =
    (rpmSinFiltro < rpmFiltrada)
    ? ALFA_BAJADA
    : ALFA_SUBIDA;

  rpmFiltrada =
    alfa * rpmSinFiltro +
    (1.0f - alfa) * rpmFiltrada;

  // ====================================
  // PROTECCIONES
  // ====================================

  if (fabs(rpmSinFiltro) >
      RPM_LIMITE) {

    detenerPorError("RPM EXCESIVAS");
    return;
  }

  if (delta != 0) {
    ultimoPulso = ahora;
  }

  if (ahora - ultimoPulso >
      TIMEOUT_ENCODER) {

    detenerPorError(
      "ENCODER SIN MOVIMIENTO"
    );

    return;
  }

  // ====================================
  // PID ASIMETRICO
  // ====================================

  errorRPM =
    rpmObjetivo - rpmFiltrada;

  // Mayor ganancia al desacelerar
  float kpActual =
    (errorRPM < 0)
    ? KP_BAJADA
    : KP_SUBIDA;

  // Derivada sobre la velocidad medida
  float derivadaVelocidad =
    (rpmFiltrada -
     velocidadFiltradaAnterior) / dt;

  velocidadFiltradaAnterior =
    rpmFiltrada;

  // Feedforward: potencia aproximada
  // necesaria para velocidad objetivo
  pwmFeedforward =
    PWM_FF_INICIAL +
    GANANCIA_FF * rpmObjetivo;

  // Integral candidata
  float integralNueva = constrain(
    integralPID + errorRPM * dt,
    -INTEGRAL_MAX,
    INTEGRAL_MAX
  );

  // Evaluar saturacion
  float salidaTentativa =
    pwmFeedforward +
    kpActual * errorRPM +
    KI * integralNueva -
    KD * derivadaVelocidad;

  bool saturadoAlto =
    salidaTentativa >= PWM_MAX;

  bool saturadoBajo =
    salidaTentativa <= PWM_MIN;

  // Anti-windup
  if (!((saturadoAlto && errorRPM > 0) ||
        (saturadoBajo && errorRPM < 0))) {

    integralPID = integralNueva;
  }

  // Calcular correccion final
  correccionPID =
    kpActual * errorRPM +
    KI * integralPID -
    KD * derivadaVelocidad;

  float salida =
    pwmFeedforward +
    correccionPID;

  int pwm = constrain(
    (int)roundf(salida),
    PWM_MIN,
    PWM_MAX
  );

  // ====================================
  // MEJORA DURANTE LAS CAIDAS
  // ====================================

  // Si las RPM son bastante mayores
  // que la referencia, permitir quitar
  // completamente el accionamiento.
  if (errorRPM < -MARGEN_FRENADO &&
      pwm < 25) {

    pwm = 0;
  }

  // Aplicar PWM
  moverMotor(
    SENTIDO_BUSQUEDA,
    pwm
  );
}

// ============================================
// TELEPLOT
// ============================================

void enviarTeleplot() {

  unsigned long ahora = millis();

  if (ahora - ultimaGrafica <
      DT_TELEPLOT) {

    return;
  }

  ultimaGrafica = ahora;

  // Velocidad objetivo
  Serial.print(">RPM_Objetivo:");
  Serial.println(rpmObjetivo, 2);

  // Velocidad filtrada
  Serial.print(">RPM_Filtrada:");
  Serial.println(rpmFiltrada, 2);

  // Velocidad sin filtro
  Serial.print(">RPM_Sin_Filtro:");
  Serial.println(rpmSinFiltro, 2);

  // Error
  Serial.print(">Error_RPM:");
  Serial.println(errorRPM, 2);

  // Salida del motor
  Serial.print(">PWM:");
  Serial.println(pwmActual);

  // Compensacion y correccion
  Serial.print(">PWM_Feedforward:");
  Serial.println(pwmFeedforward, 2);

  Serial.print(">PID_Correccion:");
  Serial.println(correccionPID, 2);

  // Identificacion de onda
  Serial.print(">Onda:");
  Serial.println(ondaActual);

  // Vueltas desde el punto cero
  float vueltas =
    (leerEncoder() - ceroEncoder) / PPR;

  Serial.print(">Vueltas:");
  Serial.println(vueltas, 2);
}

// ============================================
// SETUP
// ============================================

void setup() {

  // Arranque con motor apagado
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  detenerMotor();

  // Encoder
  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(ENC_A),
    contarEncoder,
    RISING
  );

  // Sensor infrarrojo
  pinMode(PIN_IR, INPUT_PULLUP);

  // Puerto serial
  Serial.begin(115200);

  randomSeed(analogRead(A0));

  delay(500);

  Serial.println();
  Serial.println("9 ONDAS AUTOMATICAS");
  Serial.println("PID ASIMETRICO");
  Serial.println("FILTRO EMA ADAPTATIVO");
  Serial.println("20 SEGUNDOS POR ONDA");

  // Comenzar fuera de la marca
  if (detectarIR()) {

    detenerPorError(
      "INICIAR FUERA DE LA MARCA IR"
    );

    return;
  }

  // Inicializar busqueda
  estado = CALIBRANDO;

  inicioBusqueda = millis();
  ultimoPulso = inicioBusqueda;

  origenBusqueda = leerEncoder();
  encoderAnterior = origenBusqueda;

  ultimaGrafica = inicioBusqueda;

  Serial.println("BUSCANDO PUNTO CERO...");
}

// ============================================
// LOOP PRINCIPAL
// ============================================

void loop() {

  switch (estado) {

    case CALIBRANDO:
      buscarCero();
      break;

    case EJECUTANDO:
      controlarPID();
      enviarTeleplot();
      break;

    case FALLO:
      detenerMotor();
      break;
  }
}
