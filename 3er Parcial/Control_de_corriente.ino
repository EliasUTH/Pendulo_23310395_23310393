#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

const byte PIN_IN3 = 9;   // PWM en IN3, ENB con jumper
const byte PIN_IN4 = 8;
const byte ENC_A = 2;
const byte ENC_B = 3;
const byte PIN_IR = 4;
const byte PIN_ACS = A0;
const byte IR_ACTIVO = LOW;

// Busqueda y medicion de una vuelta, sin cambiar el sentido.
const int PWM_BUSQUEDA = 55;
const int PWM_VUELTA = 55;
const unsigned long PAUSA_CERO_MS = 2000UL;
const unsigned long PAUSA_SEGUNDO_IR_MS = 500UL;
const unsigned long REBOTE_IR_MS = 12UL;

// Aproximacion lenta (prioridad: evitar pasarse).
const float KP_ACERCAR = 1.55f;
const float KI_ACERCAR = 0.12f;
const float KD_ACERCAR = 0.38f;
const int PWM_MIN_ACERCAR = 42;
const int PWM_MAX_ACERCAR = 72;
const int PWM_MEDIO_ACERCAR = 58;
const int PWM_CERCA_ACERCAR = 48;
const unsigned long PULSO_CICLO_MS = 220UL;
const unsigned long PULSO_ON_MS = 70UL;

// Mantenimiento: mas firme que la aproximacion.
// Estos limites son de prueba, NO representan corriente segura.
const float KP_SOSTENER = 3.3f;
const float KI_SOSTENER = 0.65f;
const float KD_SOSTENER = 0.42f;
const int PWM_MIN_SOSTENER = 46;
const int PWM_MAX_SOSTENER = 95;
const float PWM_APOYO_SOSTENER = 28.0f;

const float OBJETIVO_GRADOS = 90.0f;
const float TOLERANCIA_LLEGADA = 1.5f;
const float TOLERANCIA_REACCIONAR = 1.8f;
const float TOLERANCIA_REPOSO = 0.7f;
const float VELOCIDAD_ESTABLE = 8.0f; // grados/s
const float ALFA_VELOCIDAD = 0.35f;
const float INTEGRAL_MAX = 35.0f;

const unsigned long DT_PID_MS = 40UL;
const unsigned long PAUSA_INVERSION_MS = 70UL;
const unsigned long TIMEOUT_BUSQUEDA_MS = 30000UL;
const unsigned long TIMEOUT_VUELTA_MS = 30000UL;
const unsigned long TIMEOUT_LLEGADA_MS = 40000UL;
const unsigned long TIMEOUT_ENCODER_MS = 2500UL;
const long MIN_PULSOS_VUELTA = 180;
const long MAX_PULSOS_VUELTA = 1200;
const long MAX_PULSOS_BUSQUEDA = 1200;
const float ANGULO_MIN_SEGURIDAD = -30.0f;
const float ANGULO_MAX_SEGURIDAD = 210.0f;

// ACS712-05B: 185 mV/A, con referencia ADC nominal de 5 V.
const float SENSIBILIDAD_ACS = 0.185f;
const float VREF_ADC = 5.0f;
const float ALFA_CORRIENTE = 0.20f;

// =======================================================
// CONSTANTE DE TORQUE (CALIBRACION OBLIGATORIA)
// =======================================================
// Unidad: N*m/A, torque del EJE DE SALIDA por amperio.
// No existe un valor confiable identificado para el XS-451.
// 0.0 = NO CALIBRADO: nunca se inventa un torque.
// Puedes cambiarlo aqui o enviar, por ejemplo, K 0.12
// SOLO cuando hayas medido tu Kt equivalente real.
const float KT_EQUIVALENTE_INICIAL_NM_A = 0.0f;

// Corriente medida en vacio con el mismo montaje, en A.
// Debe obtenerse experimentalmente; no es el offset ADC.
// Opcional: comando I0 0.15 (ejemplo, NO valor real).
const float I_SIN_CARGA_INICIAL_A = 0.0f;

// Estos valores son variables para poder ajustarlos por Serial
// sin detener el ciclo ni agregar otra grafica a Teleplot.
float ktEquivalenteNmA = KT_EQUIVALENTE_INICIAL_NM_A;
float corrienteSinCargaA = I_SIN_CARGA_INICIAL_A;
float corrienteTorqueA = 0.0f;
float torqueEstimadoNm = NAN;

const unsigned long DT_CORRIENTE_MS = 100UL;
const unsigned long DT_TELEPLOT_MS = 200UL;
// 0 = proteccion software DESACTIVADA porque no conocemos
// la corriente nominal/de bloqueo del motor ni la del puente.
// Solo definir tras medir y verificar los limites del hardware.
const float LIMITE_CORRIENTE_A = 0.0f;
const unsigned long TIEMPO_SOBRECORRIENTE_MS = 250UL;

enum Estado {
  BUSCAR_CERO,
  PAUSA_PRIMER_IR,
  MEDIR_VUELTA,
  PAUSA_SEGUNDO_IR,
  ACERCAR_90,
  SOSTENER_90,
  FALLO
};
Estado estado = BUSCAR_CERO;

volatile long pulsosRaw = 0;
long encoderInicio = 0, encoderVigilancia = 0, encoderPIDAnterior = 0;
long primerCero = 0, segundoCero = 0, pulsosPorVuelta = 0;
int signoAvance = 0;

bool irAnteriorRaw = false, irEstable = false;
unsigned long cambioIR = 0;

int pwmActual = 0;
int ultimoSentido = 0, sentidoPendiente = 0;
unsigned long inicioInversion = 0;

float offsetACS = 512.0f, corrienteRaw = 0.0f, corrienteFiltrada = 0.0f;
float velocidadFiltrada = 0.0f, integralPID = 0.0f, anguloActual = 0.0f;
bool corrigiendo = true;
unsigned long inicioPulsos = 0;

unsigned long inicioEstado = 0, ultimoMovimiento = 0, ultimoPID = 0;
unsigned long ultimaCorriente = 0, ultimoTeleplot = 0;
unsigned long inicioSobreCorriente = 0;

// =======================================================
// MOTOR: ENB con jumper. Ambas entradas LOW = freno dinamico
// cuando el L298N esta habilitado; NO es retencion ilimitada.
// =======================================================
void frenarMotor() {
  analogWrite(PIN_IN3, 0);
  digitalWrite(PIN_IN4, LOW);
  pwmActual = 0;
}

void detenerTotal() {
  frenarMotor();
  ultimoSentido = 0;
  sentidoPendiente = 0;
}

void moverMotor(int sentido, int pwm) {
  if (sentido == 0 || pwm <= 0) {
    frenarMotor();
    return;
  }

  pwm = constrain(pwm, 0, 255);
  unsigned long ahora = millis();

  // Pausa sin accionamiento al invertir direccion fisica.
  if (ultimoSentido != 0 && sentido != ultimoSentido) {
    if (sentidoPendiente != sentido) {
      sentidoPendiente = sentido;
      inicioInversion = ahora;
    }
    frenarMotor();
    if (ahora - inicioInversion < PAUSA_INVERSION_MS) return;
  }

  sentidoPendiente = 0;
  ultimoSentido = sentido;
  if (sentido > 0) {
    digitalWrite(PIN_IN4, LOW);
    analogWrite(PIN_IN3, pwm);
  } else {
    digitalWrite(PIN_IN4, HIGH);
    analogWrite(PIN_IN3, 255 - pwm);
  }
  pwmActual = pwm;
}

void contarEncoder() {
  if (digitalRead(ENC_B) == HIGH) pulsosRaw--;
  else pulsosRaw++;
}

long leerEncoder() {
  noInterrupts();
  long p = pulsosRaw;
  interrupts();
  return p;
}

void vigilarEncoder() {
  long p = leerEncoder();
  if (p != encoderVigilancia) {
    encoderVigilancia = p;
    ultimoMovimiento = millis();
  }
}

// Evento solo al entrar a una marca IR estable.
// Si arranca sobre el IR, primero tendra que salir y volver.
bool nuevaMarcaIR() {
  unsigned long ahora = millis();
  bool lectura = (digitalRead(PIN_IR) == IR_ACTIVO);
  if (lectura != irAnteriorRaw) {
    irAnteriorRaw = lectura;
    cambioIR = ahora;
  }
  if (ahora - cambioIR >= REBOTE_IR_MS && lectura != irEstable) {
    irEstable = lectura;
    if (irEstable) return true;
  }
  return false;
}

// =======================================================
// ACS712: offset en reposo, promedio y filtro exponencial.
// Mide corriente de entrada al L298N si esta en su fuente.
// =======================================================
void calibrarACS712() {
  detenerTotal();
  delay(350);
  unsigned long suma = 0;
  for (int i = 0; i < 350; ++i) {
    suma += analogRead(PIN_ACS);
    delay(2);
  }
  offsetACS = suma / 350.0f;
  corrienteRaw = 0.0f;
  corrienteFiltrada = 0.0f;
}

void actualizarCorriente() {
  unsigned long ahora = millis();
  if (ahora - ultimaCorriente < DT_CORRIENTE_MS) return;
  ultimaCorriente = ahora;
  unsigned long suma = 0;
  for (byte i = 0; i < 64; ++i) suma += analogRead(PIN_ACS);
  float adc = suma / 64.0f;
  corrienteRaw = ((adc - offsetACS) * VREF_ADC / 1023.0f) /
                 SENSIBILIDAD_ACS;
  corrienteFiltrada = ALFA_CORRIENTE * corrienteRaw +
                      (1.0f - ALFA_CORRIENTE) * corrienteFiltrada;

  // Utilizacion real de Kt para estimar el torque equivalente:
  //     tau = Kt_equiv * max(0, |I_fuente| - I_sin_carga)
  // Advertencia: solo orientativo si el ACS712 esta en VS del
  // L298N, y NO representa torque real durante el frenado PWM.
  corrienteTorqueA = fabs(corrienteFiltrada) - corrienteSinCargaA;
  if (corrienteTorqueA < 0.0f) corrienteTorqueA = 0.0f;
  if (ktEquivalenteNmA > 0.0f && pwmActual > 0) {
    torqueEstimadoNm = ktEquivalenteNmA * corrienteTorqueA;
  } else {
    torqueEstimadoNm = NAN;
  }
}

void enviarTeleplot() {
  unsigned long ahora = millis();
  if (ahora - ultimoTeleplot < DT_TELEPLOT_MS) return;
  ultimoTeleplot = ahora;
  Serial.print(F(">Corriente_A:"));
  Serial.println(corrienteFiltrada, 3);
}

void fallar(const __FlashStringHelper *mensaje) {
  detenerTotal();
  estado = FALLO;
  Serial.print(F("ERROR: "));
  Serial.println(mensaje);
}

// =======================================================
// COMANDOS OPCIONALES (NO SON NECESARIOS PARA ARRANCAR)
//  S            parada por software
//  K 0.12       fijar Kt equivalente en N*m/A (ejemplo)
//  I0 0.15      corriente sin carga en amperios (ejemplo)
//  T            imprimir una sola lectura de torque
// Solo Corriente_A se envia a Teleplot como serie grafica.
// =======================================================
char lineaSerial[28];
byte largoLinea = 0;
unsigned long ultimoCaracterSerial = 0;

void procesarComando(char *linea) {
  while (*linea == ' ' || *linea == '\t') ++linea;
  size_t n = strlen(linea);
  while (n > 0 && (linea[n - 1] == ' ' ||
                   linea[n - 1] == '\t')) linea[--n] = '\0';

  if ((linea[0] == 'S' || linea[0] == 's') && linea[1] == '\0') {
    fallar(F("PARADA POR USUARIO"));
    return;
  }

  if ((linea[0] == 'T' || linea[0] == 't') && linea[1] == '\0') {
    Serial.print(F("CORRIENTE_FUENTE_A: "));
    Serial.println(corrienteFiltrada, 3);
    if (ktEquivalenteNmA > 0.0f && isfinite(torqueEstimadoNm)) {
      Serial.print(F("TORQUE_EQUIVALENTE_ESTIMADO_Nm: "));
      Serial.println(torqueEstimadoNm, 5);
    } else {
      Serial.println(F("TORQUE: SIN CALIBRAR Kt O SIN PWM"));
    }
    return;
  }

  bool comandoKt = (linea[0] == 'K' || linea[0] == 'k') &&
                   (linea[1] == ' ' || linea[1] == '=');
  bool comandoI0 = (linea[0] == 'I' || linea[0] == 'i') &&
                   linea[1] == '0' &&
                   (linea[2] == ' ' || linea[2] == '=');

  if (comandoKt || comandoI0) {
    char *numero = linea + (comandoKt ? 2 : 3);
    while (*numero == ' ' || *numero == '=') ++numero;
    char *fin = numero;
    double valor = strtod(numero, &fin);
    while (*fin == ' ') ++fin;
    if (fin == numero || *fin != '\0' || !isfinite(valor) ||
        valor < 0.0 || valor > (comandoKt ? 1000.0 : 5.0)) {
      Serial.println(F("PARAMETRO INVALIDO"));
      return;
    }
    if (comandoKt) {
      ktEquivalenteNmA = (float)valor;
      Serial.print(F("Kt_equivalente_Nm_A = "));
      Serial.println(ktEquivalenteNmA, 6);
    } else {
      corrienteSinCargaA = (float)valor;
      Serial.print(F("I_sin_carga_A = "));
      Serial.println(corrienteSinCargaA, 3);
    }
  }
}

void revisarParadaSerial() {
  while (Serial.available() > 0) {
    char c = Serial.read();
    if (c == '\r' || c == '\n') {
      if (largoLinea > 0) {
        lineaSerial[largoLinea] = '\0';
        procesarComando(lineaSerial);
        largoLinea = 0;
      }
    } else if (largoLinea < sizeof(lineaSerial) - 1) {
      lineaSerial[largoLinea++] = c;
      ultimoCaracterSerial = millis();
    } else {
      largoLinea = 0;
    }
  }
  // Para terminales que no envian salto de linea.
  if (largoLinea > 0 && millis() - ultimoCaracterSerial > 180UL) {
    lineaSerial[largoLinea] = '\0';
    procesarComando(lineaSerial);
    largoLinea = 0;
  }
}

void vigilarSeguridad() {
  if (estado == FALLO) return;
  // El sensor no detecta necesariamente los picos rapidos por PWM.
  if (LIMITE_CORRIENTE_A > 0.0f &&
      fabs(corrienteRaw) > LIMITE_CORRIENTE_A) {
    if (inicioSobreCorriente == 0) inicioSobreCorriente = millis();
    if (millis() - inicioSobreCorriente >= TIEMPO_SOBRECORRIENTE_MS) {
      fallar(F("CORRIENTE SOBRE EL LIMITE"));
    }
  } else {
    inicioSobreCorriente = 0;
  }
}

// =======================================================
// SECUENCIA INICIAL: IR -> pausa -> IR -> aprender vuelta.
// =======================================================
void buscarCero() {
  unsigned long ahora = millis();
  if (nuevaMarcaIR()) {
    detenerTotal();
    primerCero = leerEncoder();
    estado = PAUSA_PRIMER_IR;
    inicioEstado = ahora;
    Serial.println(F("PRIMER IR = 0 GRADOS"));
    return;
  }
  if (ahora - inicioEstado > TIMEOUT_BUSQUEDA_MS ||
      labs(leerEncoder() - encoderInicio) > MAX_PULSOS_BUSQUEDA) {
    fallar(F("PRIMER IR NO ENCONTRADO"));
    return;
  }
  if (ahora - ultimoMovimiento > TIMEOUT_ENCODER_MS) {
    fallar(F("ENCODER SIN PULSOS BUSCANDO IR"));
    return;
  }
  moverMotor(1, PWM_BUSQUEDA);
}

void esperarPrimerIR() {
  detenerTotal();
  nuevaMarcaIR();
  if (millis() - inicioEstado < PAUSA_CERO_MS) return;
  estado = MEDIR_VUELTA;
  inicioEstado = millis();
  ultimoMovimiento = inicioEstado;
  Serial.println(F("CONTANDO PULSOS HASTA SEGUNDO IR"));
  moverMotor(1, PWM_VUELTA);
}

void medirVuelta() {
  unsigned long ahora = millis();
  long p = leerEncoder();
  long avance = p - primerCero;
  long pulsos = labs(avance);
  if (signoAvance == 0 && pulsos >= 4) signoAvance = avance > 0 ? 1 : -1;

  if (nuevaMarcaIR() && pulsos >= MIN_PULSOS_VUELTA) {
    detenerTotal();
    segundoCero = leerEncoder();
    pulsosPorVuelta = labs(segundoCero - primerCero);
    if (pulsosPorVuelta < MIN_PULSOS_VUELTA || signoAvance == 0) {
      fallar(F("CALIBRACION DE VUELTA INVALIDA"));
      return;
    }
    Serial.print(F("PULSOS POR VUELTA: "));
    Serial.println(pulsosPorVuelta);
    estado = PAUSA_SEGUNDO_IR;
    inicioEstado = ahora;
    return;
  }
  if (ahora - inicioEstado > TIMEOUT_VUELTA_MS ||
      pulsos > MAX_PULSOS_VUELTA) {
    fallar(F("SEGUNDO IR NO ENCONTRADO"));
    return;
  }
  if (ahora - ultimoMovimiento > TIMEOUT_ENCODER_MS) {
    fallar(F("ENCODER SIN PULSOS EN VUELTA"));
    return;
  }
  moverMotor(1, PWM_VUELTA);
}

void preparar90() {
  detenerTotal();
  nuevaMarcaIR();
  if (millis() - inicioEstado < PAUSA_SEGUNDO_IR_MS) return;
  encoderPIDAnterior = leerEncoder();
  velocidadFiltrada = 0.0f;
  integralPID = 0.0f;
  corrigiendo = true;
  inicioPulsos = millis();
  ultimoPID = millis();
  ultimoMovimiento = ultimoPID;
  inicioEstado = ultimoPID;
  estado = ACERCAR_90;
  Serial.println(F("ACERCAMIENTO LENTO A 90 GRADOS"));
}

// =======================================================
// PID CON DOS MODOS:
// ACERCAR: PWM bajo, amortiguacion y pulsos cortos.
// SOSTENER: mayor PWM disponible y respuesta mas firme.
// =======================================================
void controlarPID() {
  unsigned long ahora = millis();
  unsigned long dtMs = ahora - ultimoPID;
  if (dtMs < DT_PID_MS) return;
  ultimoPID = ahora;
  float dt = dtMs / 1000.0f;

  long p = leerEncoder();
  long delta = p - encoderPIDAnterior;
  encoderPIDAnterior = p;
  anguloActual = (p - segundoCero) * signoAvance *
                 360.0f / pulsosPorVuelta;
  if (anguloActual < ANGULO_MIN_SEGURIDAD ||
      anguloActual > ANGULO_MAX_SEGURIDAD) {
    fallar(F("ANGULO FUERA DE RANGO"));
    return;
  }

  float vel = delta * signoAvance * 360.0f / (pulsosPorVuelta * dt);
  velocidadFiltrada = ALFA_VELOCIDAD * vel +
                      (1.0f - ALFA_VELOCIDAD) * velocidadFiltrada;
  float error = OBJETIVO_GRADOS - anguloActual;
  float magnitud = fabs(error);
  bool sostener = (estado == SOSTENER_90);

  // Primer alcance: pasar a modo firme, sin dejar de supervisar.
  if (!sostener && magnitud <= TOLERANCIA_LLEGADA &&
      fabs(velocidadFiltrada) <= VELOCIDAD_ESTABLE) {
    estado = SOSTENER_90;
    corrigiendo = false;
    integralPID = 0.0f;
    frenarMotor();
    Serial.println(F("90 GRADOS: RETENCION PID ACTIVADA"));
    return;
  }

  if (!sostener && ahora - inicioEstado > TIMEOUT_LLEGADA_MS) {
    fallar(F("NO SE ALCANZARON 90 GRADOS"));
    return;
  }

  if (sostener) {
    if (!corrigiendo) {
      // Freno electrico y vigilancia, sin vibrar con cada pulso.
      frenarMotor();
      integralPID *= 0.98f;
      if (magnitud < TOLERANCIA_REACCIONAR) return;
      corrigiendo = true;
    }
    if (magnitud <= TOLERANCIA_REPOSO &&
        fabs(velocidadFiltrada) <= VELOCIDAD_ESTABLE) {
      corrigiendo = false;
      integralPID *= 0.7f;
      frenarMotor();
      return;
    }
  } else if (magnitud <= TOLERANCIA_LLEGADA ||
             (magnitud < 12.0f && error * velocidadFiltrada > 0 &&
              fabs(velocidadFiltrada) > 12.0f)) {
    frenarMotor();
    integralPID *= 0.95f;
    return;
  }

  // Freno anticipado si el motor ya viene rapido hacia 90.
  if (magnitud < (sostener ? 5.0f : 12.0f) &&
      error * velocidadFiltrada > 0.0f &&
      fabs(velocidadFiltrada) > (sostener ? 16.0f : 12.0f)) {
    frenarMotor();
    return;
  }

  float kp = sostener ? KP_SOSTENER : KP_ACERCAR;
  float ki = sostener ? KI_SOSTENER : KI_ACERCAR;
  float kd = sostener ? KD_SOSTENER : KD_ACERCAR;
  int pwmMin = sostener ? PWM_MIN_SOSTENER : PWM_MIN_ACERCAR;
  int pwmMax = sostener ? PWM_MAX_SOSTENER : PWM_MAX_ACERCAR;
  float apoyo = sostener ? PWM_APOYO_SOSTENER : 0.0f;

  float integralNueva = integralPID;
  if (magnitud > TOLERANCIA_REPOSO && magnitud < 20.0f)
    integralNueva += error * dt;
  integralNueva = constrain(integralNueva, -INTEGRAL_MAX, INTEGRAL_MAX);

  float pidTentativo = kp * error + ki * integralNueva -
                       kd * velocidadFiltrada;
  float esfuerzoTentativo = fabs(pidTentativo) + apoyo;
  if (!(esfuerzoTentativo >= pwmMax && pidTentativo * error > 0.0f))
    integralPID = integralNueva;

  float salida = kp * error + ki * integralPID -
                 kd * velocidadFiltrada;
  if (salida * error <= 0.0f) {
    frenarMotor();
    return;
  }

  int pwm = constrain((int)roundf(fabs(salida) + apoyo), pwmMin, pwmMax);

  if (!sostener) {
    if (magnitud < 10.0f && pwm > PWM_CERCA_ACERCAR)
      pwm = PWM_CERCA_ACERCAR;
    else if (magnitud < 35.0f && pwm > PWM_MEDIO_ACERCAR)
      pwm = PWM_MEDIO_ACERCAR;
    // Pulsos cortos para contar mejor cerca del objetivo.
    if (magnitud < 10.0f) {
      if ((ahora - inicioPulsos) % PULSO_CICLO_MS >= PULSO_ON_MS) {
        frenarMotor();
        return;
      }
    } else {
      inicioPulsos = ahora;
    }
  }

  // La comprobacion de encoder solo aplica cuando realmente
  // se esta accionando y lejos del objetivo (no durante reposo).
  if (magnitud > 10.0f && pwmActual > 0 &&
      ahora - ultimoMovimiento > TIMEOUT_ENCODER_MS) {
    fallar(F("SIN PULSOS BAJO ACCIONAMIENTO"));
    return;
  }

  moverMotor(error > 0.0f ? 1 : -1, pwm);
}

void setup() {
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  detenerTotal();

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), contarEncoder, RISING);
  pinMode(PIN_IR, INPUT_PULLUP);
  pinMode(PIN_ACS, INPUT);
  Serial.begin(115200);

  calibrarACS712();
  encoderInicio = leerEncoder();
  encoderVigilancia = encoderInicio;
  bool lectura = (digitalRead(PIN_IR) == IR_ACTIVO);
  irAnteriorRaw = lectura;
  irEstable = lectura;
  cambioIR = millis();

  inicioEstado = millis();
  ultimoMovimiento = inicioEstado;
  ultimaCorriente = inicioEstado;
  ultimoTeleplot = inicioEstado;
  estado = BUSCAR_CERO;
  Serial.println(F("BUSCANDO PRIMER INFRARROJO"));
  if (ktEquivalenteNmA <= 0.0f) {
    Serial.println(F("Kt SIN CALIBRAR. Use K valor para configurarlo."));
  }
}

void loop() {
  revisarParadaSerial();
  actualizarCorriente();
  vigilarEncoder();
  vigilarSeguridad();

  switch (estado) {
    case BUSCAR_CERO: buscarCero(); break;
    case PAUSA_PRIMER_IR: esperarPrimerIR(); break;
    case MEDIR_VUELTA: medirVuelta(); break;
    case PAUSA_SEGUNDO_IR: preparar90(); break;
    case ACERCAR_90:
    case SOSTENER_90: controlarPID(); break;
    case FALLO: detenerTotal(); break;
  }
  enviarTeleplot();
}
