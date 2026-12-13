#include <Arduino.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <EEPROM.h>


const byte PIN_IN3 = 9;
const byte PIN_IN4 = 8;
const byte PIN_ENB = 10;
const byte ENC_A = 2;
const byte ENC_B = 3;
const byte PIN_IR = 4;
const byte PIN_ACS = A0;
const byte IR_ACTIVO = LOW;

// --- CALIBRACION ADAPTATIVA: velocidad exterior -> referencia de corriente ---
// Durante las DOS etapas con infrarrojo, la velocidad medida por encoder
// ajusta la corriente solicitada: al perder velocidad por carga SUBE I_ref;
// si el eje se aligera / acelera, BAJA I_ref.
// PI de corriente (10 ms) convierte I_ref en PWM del ENB.
// Esta corriente es una estimacion bajo PWM, NO control de torque certificado.
const float VELOCIDAD_CAL_PPS = 24.0f;
const unsigned long DT_VELOCIDAD_CAL_MS = 150UL;
const float ALFA_VELOCIDAD_CAL = 0.40f;
const float GANANCIA_CORRIENTE_POR_ERROR_PPS = 0.0040f; // A/(pulso/s)/ciclo
const float CORRIENTE_CAL_INICIAL_A = 0.30f;
const float CORRIENTE_CAL_MIN_A = 0.20f;
const float CORRIENTE_CAL_MAX_A = 1.00f; // SOLO ENSAYO: requiere validacion
const float PASO_I_CAL_MAX_SUBIR = 0.08f;  // A por 150 ms
const float PASO_I_CAL_MAX_BAJAR = 0.12f; // A por 150 ms
const int PWM_CAL_MAX = 95;  // techo; el PI decide PWM real segun corriente
const int PWM_CAL_MIN_CONTINUO = 28;
// Techo preventivo de PWM: baja con corriente alta y se recupera lentamente.
// Evita los ciclos apagar 300 ms -> arrancar -> repetir durante la subida.
const int PWM_CAL_REDUCCION_PREVENTIVA = 8;
const int PWM_CAL_RECUPERACION_PASO = 1;
const int PWM_RAMPA_INICIAL = 18;
const int PWM_RAMPA_PASO = 4;
const unsigned long PWM_RAMPA_INTERVALO_MS = 15UL;
const unsigned long PAUSA_CERO_MS = 2000UL;
const unsigned long PAUSA_SEGUNDO_IR_MS = 500UL;
const unsigned long REBOTE_IR_MS = 12UL;

const float ANGULO_OBJETIVO = 90.0f;
const float TOLERANCIA_LLEGADA = 1.5f;
const float TOLERANCIA_REPOSO = 0.7f;
const float VELOCIDAD_ESTABLE = 8.0f;          // grados/s
const float ALFA_VELOCIDAD = 0.35f;
const float ANGULO_MIN_SEGURIDAD = -30.0f;
const float ANGULO_MAX_SEGURIDAD = 210.0f;

// --- PID exterior: entrega una referencia de CORRIENTE [A] ---
// Las ganancias se expresan en A/grado, A/(grado*s) y A/(grado/s).
// Acercar: menor exigencia, reduce corriente cerca de 90.
const float KP_POS_ACERCAR = 0.018f;
const float KI_POS_ACERCAR = 0.008f;
const float KD_POS_ACERCAR = 0.0035f;
// Sostener: un poco mas firme frente a perturbaciones.
const float KP_POS_SOSTENER = 0.065f;
const float KI_POS_SOSTENER = 0.080f;
const float KD_POS_SOSTENER = 0.0050f;
const float LIMITE_INTEGRAL_POS = 4.0f;       // grados*s

// --- PI interior: error de corriente [A] -> PWM (0..255) ---
// Se reutiliza durante calibracion y durante el control a 90 grados.
const float KP_CORRIENTE = 90.0f;             // PWM/A
const float KI_CORRIENTE = 135.0f;            // PWM/(A*s)
const float PWM_FF_BASE = 15.0f;              // ayuda inicial; ajustar en banco
const float PWM_FF_POR_AMP = 100.0f;
const float LIMITE_INTEGRAL_PWM = 55.0f;
const int PWM_MIN_CONTROL = 28;
const int PWM_MAX_ACERCAR = 72;
const int PWM_MAX_SOSTENER = 95;

// --- Limitadores de corriente para ENSAYO INICIAL (NO especificaciones) ---
// Verificar corrientes nominal, de bloqueo y de carga del motor y puente.
// Estos limites pueden impedir que el motor arranque bajo friccion/carga.
// PERFIL DE ENSAYO para consumo observado cercano a 1 A.
// VALORES NO VALIDADOS: solo usar con fuente limitada, proteccion fisica,
// corriente nominal del motor verificada y supervisando temperatura.
// Se conservara corte por sobrecorriente: NUNCA eliminar esta proteccion.
const float I_MAX_ACERCAR_A = 1.00f;
const float I_MAX_SOSTENER_A = 1.00f;
const float I_CORTE_A = 1.30f;               // umbral de prueba NO certificado
const byte MUESTRAS_CORTE = 4;                // ~40ms de corriente excesiva
// Reduccion PREVENTIVA (NO reemplaza el corte anterior):
// En calibracion recorta PWM gradualmente sin pausas largas; en PID de 90
// permanece la pausa protectora y el limite de reintentos anterior.
const float I_PREVENTIVA_A = 1.12f;
const float I_PREVENTIVA_RAW_A = 1.20f;
const unsigned long PAUSA_POR_CORRIENTE_MS = 300UL;
const byte MAX_REDUCCIONES_CORRIENTE = 4;
const unsigned long VENTANA_REDUCCIONES_MS = 12000UL;
const float I_MIN_ACTIVACION_A = 0.040f;

// --- Adquisicion ACS712-05B ---
const float ACS_V_POR_A = 0.185f;
const float ADC_REF_V = 5.0f;
const float ALFA_CORRIENTE = 0.35f;
const byte MUESTRAS_ADC = 24;                // promedia fases distintas del PWM
const unsigned long DT_CORRIENTE_MS = 10UL;
const unsigned long DT_POSICION_MS = 40UL;
const unsigned long DT_TELEPLOT_MS = 200UL;

const unsigned long PAUSA_INVERSION_MS = 70UL;
const unsigned long TIMEOUT_BUSQUEDA_MS = 120000UL;
const unsigned long TIMEOUT_VUELTA_MS = 120000UL;
const unsigned long TIMEOUT_LLEGADA_MS = 40000UL;
const unsigned long TIMEOUT_ENCODER_MS = 2500UL;
const long MIN_PULSOS_VUELTA = 180;
const long MAX_PULSOS_VUELTA = 1200;
const long MAX_PULSOS_BUSQUEDA = 1200;

// DATOS DE CALIBRACION: sustituir ceros por MEDICIONES REALES del equipo.
// El resultado equivale al torque en el EJE DE SALIDA por ampere util.
// m [kg], r [m], corriente medida sosteniendo carga [A], I0 [A].
// IMPORTANTE: usar el mismo montaje/sentido y no inventar mediciones.
const float MASA_CAL_KG = 0.0f;          // PENDIENTE: registrar en README
const float RADIO_CAL_M = 0.0f;         // PENDIENTE: registrar en README
const float CORRIENTE_CARGA_CAL_A = 0.0f;// PENDIENTE: registrar en README
const float I0_INICIAL_A = 0.0f;        // PENDIENTE: corriente sin carga
const float GRAVEDAD_M_S2 = 9.80665f;
const float KT_EQUIVALENTE_INICIAL_NM_A =
  (MASA_CAL_KG > 0.0f && RADIO_CAL_M > 0.0f &&
   CORRIENTE_CARGA_CAL_A > I0_INICIAL_A) ?
   MASA_CAL_KG * GRAVEDAD_M_S2 * RADIO_CAL_M /
   (CORRIENTE_CARGA_CAL_A - I0_INICIAL_A) : 0.0f;

// Opcional: comando CAL masa_kg radio_m corriente_A calcula y guarda Kt.
// EEPROM conserva valores de K e I0 programados por serial tras reiniciar.
// Modo torque sin corte automatico por tiempo.
// Permanecen los cortes por corriente, velocidad y angulo.
const unsigned long DT_SUPERVISION_TORQUE_MS = 150UL;
const float VELOCIDAD_MAX_TORQUE_PPS = 90.0f; // corte por aceleracion
const float I_MAX_TORQUE_DIRECTO_A = 1.00f;  // NO VALIDADO, como el PI previo
// Base para indicador relativo: 1 A = 100% en la grafica relativa.
// No representa el torque nominal/maximo del motor ni un limite seguro.
const float I_BASE_TORQUE_RELATIVO_A = 1.00f;
float ktEquivalenteNmA = KT_EQUIVALENTE_INICIAL_NM_A;
float corrienteSinCargaA = I0_INICIAL_A;

enum Estado {
  BUSCAR_CERO,
  PAUSA_PRIMER_IR,
  MEDIR_VUELTA,
  PAUSA_SEGUNDO_IR,
  ACERCAR_90,
  SOSTENER_90,
  MODO_TORQUE,
  FALLO
};
Estado estado = BUSCAR_CERO;

volatile long pulsosRaw = 0;
long encoderInicio = 0;
long encoderVigilancia = 0;
long encoderPosAnterior = 0;
long primerCero = 0;
long segundoCero = 0;
long pulsosPorVuelta = 0;
int signoAvance = 0;

bool irRawAnterior = false;
bool irEstable = false;
unsigned long cambioIR = 0;

int pwmActual = 0;
int ultimoSentido = 0;
int inversionPendiente = 0;
unsigned long inicioInversion = 0;
unsigned long inicioAccionamiento = 0;
unsigned long ultimoAumentoPWM = 0;
extern float corrienteMotorAbsA; // definida mas adelante, lectura ACS712
// Regulacion adaptativa para las DOS etapas de calibracion.
float referenciaCalA = CORRIENTE_CAL_INICIAL_A;
int techoPwmCal = PWM_CAL_MAX;
long encoderAnteriorCal = 0;
unsigned long ultimoCalVel = 0;
float velocidadCalFiltrada = 0.0f;
unsigned long ultimoReporteCal = 0;
unsigned long ultimaReduccionCorriente = 0;
unsigned long inicioVentanaReducciones = 0;
byte reduccionesEnVentana = 0;

float offsetACS = 512.0f;
float corrienteMotorRawA = 0.0f;       // lectura promedio con signo
float corrienteMotorFiltradaA = 0.0f; // filtro EMA con signo
float corrienteMotorAbsA = 0.0f;      // magnitud para el PI
float anguloActual = 0.0f;
float velocidadFiltrada = 0.0f;
float integralPos = 0.0f;
float integralCorriente = 0.0f;
float referenciaCorrienteA = 0.0f;
float torqueEstimadoNm = NAN;
float torqueReferenciaNm = NAN;
float torqueObjetivoNm = 0.0f;
unsigned long ultimaSupervisionTorque = 0;
long encoderAnteriorTorque = 0;
byte muestrasVelAltaTorque = 0;
int sentidoSolicitado = 0;
byte conteoSobreCorriente = 0;

unsigned long inicioEstado = 0;
unsigned long ultimoMovimiento = 0;
unsigned long ultimoPosicion = 0;
unsigned long ultimaCorriente = 0;
unsigned long ultimoTeleplot = 0;
unsigned long inicioAltaCorriente = 0;
// Corte por sobrecarga sostenida. NO reemplaza un termostato del motor.
const float I_ALTA_SOSTENIDA_A = 1.10f;
const unsigned long TIEMPO_ALTA_CORRIENTE_MS = 4000UL;

struct CalibracionGuardada {
  uint32_t firma;
  float kt;
  float i0;
};
const uint32_t FIRMA_EEPROM = 0x451712AAUL;

void cargarCalibracion() {
  // Si ya escribieron medidas reales en el codigo, darles prioridad.
  if (KT_EQUIVALENTE_INICIAL_NM_A > 0.0f) {
    Serial.println(F("CALIBRACION DEFINIDA EN CODIGO"));
    return;
  }
  CalibracionGuardada datos;
  EEPROM.get(0, datos);
  if (datos.firma == FIRMA_EEPROM &&
      isfinite(datos.kt) && datos.kt > 0.0f && datos.kt <= 100.0f &&
      isfinite(datos.i0) && datos.i0 >= 0.0f && datos.i0 <= 3.0f) {
    ktEquivalenteNmA = datos.kt;
    corrienteSinCargaA = datos.i0;
    Serial.println(F("CALIBRACION EEPROM RECUPERADA"));
  }
}

void guardarCalibracion() {
  if (!(isfinite(ktEquivalenteNmA) && ktEquivalenteNmA > 0.0f)) return;
  CalibracionGuardada datos = {FIRMA_EEPROM, ktEquivalenteNmA, corrienteSinCargaA};
  EEPROM.put(0, datos); // put actualiza solo bytes diferentes
}

// ------------------------------------------------------------------------
// MOTOR. PWM por ENB. Al detener: puente deshabilitado (coast).
// IMPORTANTE: el puente NO aplica torque infinito con el motor parado.
// ------------------------------------------------------------------------
void motorOFF() {
  analogWrite(PIN_ENB, 0);
  pwmActual = 0;
}

void detenerTotal() {
  motorOFF();
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  ultimoSentido = 0;
  inversionPendiente = 0;
  referenciaCorrienteA = 0.0f;
  sentidoSolicitado = 0;
  integralCorriente = 0.0f;
}

void aplicarPWM(int sentido, int pwm) {
  pwm = constrain(pwm, 0, 255);
  if (sentido == 0 || pwm == 0) {
    motorOFF();
    return;
  }

  const unsigned long ahora = millis();
  if (ultimoSentido != 0 && sentido != ultimoSentido) {
    if (inversionPendiente != sentido) {
      inversionPendiente = sentido;
      inicioInversion = ahora;
      motorOFF();
      return;
    }
    if (ahora - inicioInversion < PAUSA_INVERSION_MS) {
      motorOFF();
      return;
    }
  }

  // Arranque progresivo. Una solicitud de menos PWM se aplica DE INMEDIATO
  // por seguridad; una solicitud de mayor PWM sube gradualmente.
  const int pwmAnterior = pwmActual;
  const bool arranque = (pwmAnterior == 0 || ultimoSentido != sentido);
  if (arranque) {
    if (pwm > PWM_RAMPA_INICIAL) pwm = PWM_RAMPA_INICIAL;
    ultimoAumentoPWM = ahora;
  } else if (pwm > pwmAnterior) {
    if (ahora - ultimoAumentoPWM < PWM_RAMPA_INTERVALO_MS) {
      pwm = pwmAnterior;
    } else {
      if (pwm > pwmAnterior + PWM_RAMPA_PASO)
        pwm = pwmAnterior + PWM_RAMPA_PASO;
      ultimoAumentoPWM = ahora;
    }
  }

  if (pwm == pwmAnterior && sentido == ultimoSentido) return;

  // Deshabilitar ENB al cambiar el sentido; evita transitorios de puente.
  analogWrite(PIN_ENB, 0);
  if (sentido > 0) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  }
  analogWrite(PIN_ENB, pwm);
  if (arranque) inicioAccionamiento = ahora;
  pwmActual = pwm;
  ultimoSentido = sentido;
  inversionPendiente = 0;
}

long leerEncoder(); // declaracion adelantada para el regulador de velocidad

// Reinicio al buscar cero y al medir la vuelta: no arrastrar integrales.
void iniciarVelocidadCal() {
  referenciaCalA = CORRIENTE_CAL_INICIAL_A;
  referenciaCorrienteA = referenciaCalA;
  sentidoSolicitado = 1;
  integralCorriente = 0.0f;
  techoPwmCal = PWM_CAL_MAX;
  encoderAnteriorCal = leerEncoder();
  ultimoCalVel = millis();
  ultimoReporteCal = millis();
  velocidadCalFiltrada = 0.0f;
}

bool etapaCalibracion() {
  return estado == BUSCAR_CERO || estado == MEDIR_VUELTA;
}

bool pausaPorCorrienteActiva() {
  return ultimaReduccionCorriente != 0 &&
         millis() - ultimaReduccionCorriente < PAUSA_POR_CORRIENTE_MS;
}

// Lazo EXTERIOR DE VELOCIDAD (150ms): ajusta la corriente objetivo [A].
// El PI INTERIOR de corriente se ejecuta por separado cada 10ms.
// Al subir y reducirse las pulsaciones/s, demanda progresivamente mas
// corriente; al bajar y acelerarse, demanda menos.
void moverCalibracionLenta() {
  const unsigned long ahora = millis();
  const unsigned long dtMs = ahora - ultimoCalVel;
  if (dtMs >= DT_VELOCIDAD_CAL_MS) {
    const long actual = leerEncoder();
    const float pps = (float)labs(actual - encoderAnteriorCal) *
                      1000.0f / (float)dtMs;
    encoderAnteriorCal = actual;
    ultimoCalVel = ahora;
    velocidadCalFiltrada = ALFA_VELOCIDAD_CAL * pps +
                            (1.0f - ALFA_VELOCIDAD_CAL) * velocidadCalFiltrada;
    const float errorPps = VELOCIDAD_CAL_PPS - velocidadCalFiltrada;
    float cambioI = GANANCIA_CORRIENTE_POR_ERROR_PPS * errorPps;
    cambioI = constrain(cambioI, -PASO_I_CAL_MAX_BAJAR,
                                PASO_I_CAL_MAX_SUBIR);

    // Si esta cerca del umbral preventivo no incrementar la exigencia.
    if (corrienteMotorAbsA >= I_PREVENTIVA_A * 0.95f && cambioI > 0.0f)
      cambioI = 0.0f;
    referenciaCalA = constrain(referenciaCalA + cambioI,
                              CORRIENTE_CAL_MIN_A, CORRIENTE_CAL_MAX_A);

    // Recuperar muy poco a poco el techo despues de una sobrecorriente.
    // No superar el techo declarado ni aumentar si la corriente sigue alta.
    if (corrienteMotorAbsA < I_PREVENTIVA_A * 0.85f &&
        techoPwmCal < PWM_CAL_MAX)
      techoPwmCal = min(PWM_CAL_MAX,
                       techoPwmCal + PWM_CAL_RECUPERACION_PASO);
  }

  referenciaCorrienteA = referenciaCalA;
  sentidoSolicitado = 1;
  // Se elimina el reporte periodico CAL_PPS del monitor.
  // Los datos de telemetria solo se envian si se selecciona opcion 8.
  // No requiere un segundo programa ni un puente serial en Python.
}

void contarEncoder() {
  if (digitalRead(ENC_B) == HIGH) --pulsosRaw;
  else ++pulsosRaw;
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

bool nuevaMarcaIR() {
  unsigned long ahora = millis();
  bool lectura = (digitalRead(PIN_IR) == IR_ACTIVO);
  if (lectura != irRawAnterior) {
    irRawAnterior = lectura;
    cambioIR = ahora;
  }
  if ((ahora - cambioIR >= REBOTE_IR_MS) &&
      lectura != irEstable) {
    irEstable = lectura;
    if (irEstable) return true;
  }
  return false;
}

void fallar(const __FlashStringHelper *mensaje) {
  detenerTotal();
  torqueObjetivoNm = 0.0f;
  estado = FALLO;
  Serial.print(F("ERROR: "));
  Serial.println(mensaje);
}

// ------------------------------------------------------------------------
// SENSOR DE CORRIENTE. Sensor instalado EN SERIE CON UN CABLE DEL MOTOR.
// Se mide magnitud de corriente de armadura APROXIMADA y promediada,
// no su valor instantaneo. El filtrado incluye efecto de PWM/freno.
// ------------------------------------------------------------------------
void calibrarACS712() {
  detenerTotal();
  delay(500);
  unsigned long suma = 0;
  const int N = 400;
  for (int i = 0; i < N; ++i) {
    suma += analogRead(PIN_ACS);
    delay(2);
  }
  offsetACS = (float)suma / N;
  corrienteMotorRawA = 0.0f;
  corrienteMotorFiltradaA = 0.0f;
  corrienteMotorAbsA = 0.0f;
}

// La proteccion no se elimina: reporta por que y donde hizo el corte.
void diagnosticarCorte(float adcPromedio) {
  Serial.print(F("CORTE_ETAPA: "));
  switch (estado) {
    case BUSCAR_CERO: Serial.println(F("BUSCAR PRIMER IR")); break;
    case PAUSA_PRIMER_IR: Serial.println(F("PAUSA PRIMER IR")); break;
    case MEDIR_VUELTA: Serial.println(F("MEDIR 360")); break;
    case PAUSA_SEGUNDO_IR: Serial.println(F("PAUSA SEGUNDO IR")); break;
    case ACERCAR_90: Serial.println(F("ACERCAR 90")); break;
    case SOSTENER_90: Serial.println(F("SOSTENER 90")); break;
    case MODO_TORQUE: Serial.println(F("TORQUE DIRECTO")); break;
    case FALLO: Serial.println(F("FALLO")); break;
  }
  Serial.print(F("CORTE_I_RAW_A: "));
  Serial.println(corrienteMotorRawA, 3);
  Serial.print(F("CORTE_I_FILTRADA_A: "));
  Serial.println(corrienteMotorAbsA, 3);
  Serial.print(F("CORTE_PWM: "));
  Serial.println(pwmActual);
  Serial.print(F("CORTE_I_REFERENCIA_A: "));
  Serial.println(referenciaCorrienteA, 3);
  Serial.print(F("CORTE_ADC_ACTUAL: "));
  Serial.println(adcPromedio, 1);
  Serial.print(F("CORTE_ADC_CERO: "));
  Serial.println(offsetACS, 1);
  Serial.print(F("CORTE_PULSOS: "));
  Serial.println(leerEncoder());
}

bool actualizarCorriente() {
  unsigned long ahora = millis();
  if (ahora - ultimaCorriente < DT_CORRIENTE_MS) return false;
  ultimaCorriente = ahora;

  unsigned long suma = 0;
  for (byte i = 0; i < MUESTRAS_ADC; ++i)
    suma += analogRead(PIN_ACS);
  float adc = (float)suma / MUESTRAS_ADC;
  corrienteMotorRawA = ((adc - offsetACS) * ADC_REF_V / 1023.0f) /
                       ACS_V_POR_A;
  corrienteMotorFiltradaA = ALFA_CORRIENTE * corrienteMotorRawA +
                            (1.0f - ALFA_CORRIENTE) * corrienteMotorFiltradaA;
  // Filtrar MAGNITUD, no abs(promedio con signo). Al invertir sentido,
  // promediar con signo puede cancelar medidas y subestimar corriente.
  corrienteMotorAbsA = ALFA_CORRIENTE * fabsf(corrienteMotorRawA) +
                       (1.0f - ALFA_CORRIENTE) * corrienteMotorAbsA;

  if (ktEquivalenteNmA > 0.0f) {
    float iUtil = corrienteMotorAbsA - corrienteSinCargaA;
    if (iUtil < 0.0f) iUtil = 0.0f;
    // Signo estimado segun la direccion accionada; el ACS712 bajo PWM
    // NO mide directamente el torque mecanico ni el signo real de la carga.
    const int signoMedidoAprox = (pwmActual > 0) ? ultimoSentido : 0;
    torqueEstimadoNm = signoMedidoAprox * ktEquivalenteNmA * iUtil;
    float iRefUtil = referenciaCorrienteA - corrienteSinCargaA;
    if (iRefUtil < 0.0f) iRefUtil = 0.0f;
    torqueReferenciaNm = (estado == MODO_TORQUE) ? torqueObjetivoNm :
                          sentidoSolicitado * ktEquivalenteNmA * iRefUtil;
  } else {
    torqueEstimadoNm = NAN;
    torqueReferenciaNm = NAN;
  }

  // Corte POR CORRIENTE PROMEDIADA. No sustituye fusible/fuente limitada.
  // Durante el arranque, calibracion y PID se vigila por igual.
  if (estado != FALLO && fabsf(corrienteMotorRawA) > I_CORTE_A) {
    if (conteoSobreCorriente < 255) ++conteoSobreCorriente;
    if (conteoSobreCorriente >= MUESTRAS_CORTE) {
      diagnosticarCorte(adc);
      fallar(F("SOBRECORRIENTE MOTOR"));
    }
  } else {
    conteoSobreCorriente = 0;
  }
  // Evitar sostener una corriente alta mucho tiempo en el mismo ensayo.
  // En busqueda/calibracion tambien cuenta una sobrecarga prolongada.
  if (estado != FALLO && corrienteMotorAbsA > I_ALTA_SOSTENIDA_A) {
    if (inicioAltaCorriente == 0) inicioAltaCorriente = ahora;
    else if (ahora - inicioAltaCorriente >= TIEMPO_ALTA_CORRIENTE_MS) {
      diagnosticarCorte(adc);
      fallar(F("CORRIENTE ALTA SOSTENIDA"));
    }
  } else inicioAltaCorriente = 0;

  // Por arriba del aviso, en calibracion recortar PWM sin apagar por
  // 300ms y reiniciar repetidamente: asi no se pierde todo el avance
  // cuando el eje esta subiendo. No reemplaza los cortes duros previos.
  if (estado != FALLO && pwmActual > 0 &&
      (fabsf(corrienteMotorRawA) >= I_PREVENTIVA_RAW_A ||
       corrienteMotorAbsA >= I_PREVENTIVA_A)) {
    if (etapaCalibracion()) {
      int siguiente = max(0, pwmActual - PWM_CAL_REDUCCION_PREVENTIVA);
      if (siguiente < PWM_MIN_CONTROL) {
        diagnosticarCorte(adc);
        fallar(F("CAL: CORRIENTE ALTA A PWM MINIMO"));
        return true;
      }
      techoPwmCal = min(techoPwmCal, siguiente);
      referenciaCalA = fminf(referenciaCalA, 0.90f);
      referenciaCorrienteA = referenciaCalA;
      if (integralCorriente > 0.0f) integralCorriente = 0.0f;
      aplicarPWM(1, siguiente); // bajar PWM inmediatamente, sin subirlo
      if (ahora - ultimaReduccionCorriente >= 600UL) {
        ultimaReduccionCorriente = ahora;
        Serial.print(F("AVISO CAL I_A: "));
        Serial.print(corrienteMotorAbsA, 2);
        Serial.print(F(" PWM_TECHO: "));
        Serial.println(techoPwmCal);
      }
    } else {
      const int pwmAntes = pwmActual;
      motorOFF();
      ultimaReduccionCorriente = ahora;
      integralCorriente = 0.0f;
      if (inicioVentanaReducciones == 0 ||
          ahora - inicioVentanaReducciones > VENTANA_REDUCCIONES_MS) {
        inicioVentanaReducciones = ahora;
        reduccionesEnVentana = 0;
      }
      if (reduccionesEnVentana < 255) ++reduccionesEnVentana;
      Serial.print(F("AVISO CORRIENTE: I_A="));
      Serial.print(corrienteMotorAbsA, 3);
      Serial.print(F(" PWM_ANTERIOR="));
      Serial.println(pwmAntes);
      if (reduccionesEnVentana >= MAX_REDUCCIONES_CORRIENTE) {
        diagnosticarCorte(adc);
        fallar(F("CORRIENTE ALTA REPETIDA; REVISAR MOTOR/SENSOR"));
      }
    }
  }
  return true;
}

bool graficasTeleplot = false;  // MENU por defecto; cargado de EEPROM al iniciar
const int EEPROM_GRAFICAS_ADDR = 32;
const byte EEPROM_GRAFICAS_ON = 0xA5;

void enviarTeleplot() {
  if (!graficasTeleplot) return;  // No llenar el menu con telemetria
  if (millis() - ultimoTeleplot < DT_TELEPLOT_MS) return;
  ultimoTeleplot = millis();
  // Primera grafica: magnitud de corriente [A].
  Serial.print(F(">Corriente_A:"));
  Serial.println(corrienteMotorAbsA, 3);

  // Segunda grafica SIEMPRE VISIBLE: indicador de torque relativo.
  // 100% = 1 A de corriente util de referencia (solo comparacion).
  // Puede superar 100% durante un pico; no es torque real en N*m.
  const float corrienteUtil = fmaxf(0.0f,
                                   corrienteMotorAbsA - corrienteSinCargaA);
  const float torqueRelativoPct =
      100.0f * corrienteUtil / I_BASE_TORQUE_RELATIVO_A;
  Serial.print(F(">Torque_relativo_pct:"));
  Serial.println(torqueRelativoPct, 1);

  // Graficas solicitadas por el profesor: comparar torque objetivo vs
  // estimado en N*m. Solo cuando Kt haya sido calibrada.
  if (ktEquivalenteNmA > 0.0f && isfinite(torqueEstimadoNm) &&
      isfinite(torqueReferenciaNm)) {
    Serial.print(F(">Torque_objetivo_Nm:"));
    Serial.println(torqueReferenciaNm, 5);
    Serial.print(F(">Torque_estimado_Nm:"));
    Serial.println(torqueEstimadoNm, 5);
  }
}

// ------------------------------------------------------------------------
// PID DE POSICION EXTERIOR (40ms) Y PI DE CORRIENTE INTERIOR (10ms).
// La referencia del PID exterior esta en amperios (torque proporcional).
// Kt calibrada convierte referencia y medida a unidades N*m; el PI
// funciona en A aunque Kt aun no sea conocida.
// ------------------------------------------------------------------------
void prepararPID() {
  encoderPosAnterior = leerEncoder();
  velocidadFiltrada = 0.0f;
  integralPos = 0.0f;
  integralCorriente = 0.0f;
  referenciaCorrienteA = 0.0f;
  sentidoSolicitado = 0;
  ultimoPosicion = millis();
  ultimaCorriente = millis();
  inicioEstado = millis();
  ultimoMovimiento = millis();
  motorOFF();
  estado = ACERCAR_90;
  Serial.println(F("PID POSICION + PI CORRIENTE ACTIVOS"));
  Serial.println(F("ACERCAMIENTO LENTO A 90 GRADOS"));
}

void controlarPosicion() {
  unsigned long ahora = millis();
  unsigned long transcurrido = ahora - ultimoPosicion;
  if (transcurrido < DT_POSICION_MS) return;
  ultimoPosicion = ahora;
  float dt = (float)transcurrido / 1000.0f;
  if (dt > 0.30f) dt = 0.30f;

  long p = leerEncoder();
  long delta = p - encoderPosAnterior;
  encoderPosAnterior = p;
  anguloActual = (float)(p - segundoCero) * signoAvance *
                 360.0f / (float)pulsosPorVuelta;

  if (anguloActual < ANGULO_MIN_SEGURIDAD ||
      anguloActual > ANGULO_MAX_SEGURIDAD) {
    fallar(F("ANGULO FUERA DE RANGO"));
    return;
  }

  float velocidad = (float)delta * signoAvance *
                    360.0f / ((float)pulsosPorVuelta * dt);
  velocidadFiltrada = ALFA_VELOCIDAD * velocidad +
                      (1.0f - ALFA_VELOCIDAD) * velocidadFiltrada;
  float error = ANGULO_OBJETIVO - anguloActual;
  float magnitud = fabsf(error);
  bool sostener = (estado == SOSTENER_90);

  if (!sostener && magnitud <= TOLERANCIA_LLEGADA &&
      fabsf(velocidadFiltrada) <= VELOCIDAD_ESTABLE) {
    estado = SOSTENER_90;
    sostener = true;
    integralPos = 0.0f;
    integralCorriente = 0.0f;
    referenciaCorrienteA = 0.0f;
    sentidoSolicitado = 0;
    motorOFF();
    Serial.println(F("90 GRADOS: CONTROL DE TORQUE ACTIVADO"));
    return;
  }

  if (!sostener && ahora - inicioEstado > TIMEOUT_LLEGADA_MS) {
    fallar(F("NO SE ALCANZARON 90 GRADOS"));
    return;
  }

  // La integral acumula el torque requerido para cargas persistentes.
  // Anti-windup: no seguir integrando si saturamos en la misma direccion.
  const float kp = sostener ? KP_POS_SOSTENER : KP_POS_ACERCAR;
  const float ki = sostener ? KI_POS_SOSTENER : KI_POS_ACERCAR;
  const float kd = sostener ? KD_POS_SOSTENER : KD_POS_ACERCAR;
  const float maxI = sostener ? I_MAX_SOSTENER_A : I_MAX_ACERCAR_A;

  float integralTentativa = integralPos;
  if (magnitud < 15.0f) {
    integralTentativa += error * dt;
    integralTentativa = constrain(integralTentativa,
                                 -LIMITE_INTEGRAL_POS,
                                  LIMITE_INTEGRAL_POS);
  } else {
    // Si hay error grande no se almacena integral excesiva.
    integralTentativa *= 0.98f;
  }

  float esfuerzoTentativo = kp * error + ki * integralTentativa -
                            kd * velocidadFiltrada;
  if (!(fabsf(esfuerzoTentativo) >= maxI &&
        esfuerzoTentativo * error > 0.0f)) {
    integralPos = integralTentativa;
  }

  float esfuerzo = kp * error + ki * integralPos -
                   kd * velocidadFiltrada;

  // Zona tranquila para evitar vibraciones. Si la integral contiene
  // esfuerzo de sujecion NO se descarta automaticamente.
  if (sostener && magnitud < TOLERANCIA_REPOSO &&
      fabsf(velocidadFiltrada) < VELOCIDAD_ESTABLE &&
      fabsf(ki * integralPos) < 0.045f) {
    referenciaCorrienteA = 0.0f;
    sentidoSolicitado = 0;
    integralPos *= 0.995f;
    return;
  }

  // Si se acerca al objetivo con inercia, dejar de impulsar.
  if (magnitud < (sostener ? 4.0f : 12.0f) &&
      error * velocidadFiltrada > 0.0f &&
      fabsf(velocidadFiltrada) > (sostener ? 16.0f : 12.0f)) {
    referenciaCorrienteA = 0.0f;
    sentidoSolicitado = 0;
    return;
  }

  if (fabsf(esfuerzo) <= I_MIN_ACTIVACION_A) {
    referenciaCorrienteA = 0.0f;
    sentidoSolicitado = 0;
    return;
  }

  // La calibracion mostro que el motor necesita ~1 A para moverse.
  // A distancia se solicita al menos la corriente de movimiento observada,
  // pero se reduce al aproximarse a 90 para evitar oscilaciones.
  // Son valores experimentales: se deben afinar segun el eje/carga real.
  float corrienteMaxima = maxI;
  float corrienteMinMovimiento = 0.0f;
  if (!sostener) {
    if (magnitud < 3.0f) {
      corrienteMaxima = fminf(corrienteMaxima, 0.65f);
      corrienteMinMovimiento = 0.30f;
    } else if (magnitud < 12.0f) {
      corrienteMaxima = fminf(corrienteMaxima, 0.90f);
      corrienteMinMovimiento = 0.65f;
    } else {
      corrienteMinMovimiento = 0.90f;
    }
  } else if (magnitud >= 3.0f) {
    // Solo reforzar la sujecion cuando hay perturbacion significativa.
    corrienteMinMovimiento = 0.70f;
  }

  float iSolicitada = fabsf(esfuerzo);
  if (iSolicitada > I_MIN_ACTIVACION_A)
    iSolicitada = fmaxf(iSolicitada, corrienteMinMovimiento);
  referenciaCorrienteA = constrain(iSolicitada, 0.0f, corrienteMaxima);
  sentidoSolicitado = esfuerzo > 0.0f ? 1 : -1;
}

void controlarCorriente() {
  // Se llama solo despues de actualizar la lectura del ACS712.
  const bool calibrando = etapaCalibracion();
  if (!calibrando && estado != ACERCAR_90 && estado != SOSTENER_90 &&
      estado != MODO_TORQUE)
    return;

  if (!calibrando && pausaPorCorrienteActiva()) {
    motorOFF();
    return;
  }
  if (sentidoSolicitado == 0 ||
      referenciaCorrienteA < I_MIN_ACTIVACION_A) {
    motorOFF();
    integralCorriente = 0.0f;
    return;
  }

  // Error de torque proporcional a error de corriente.
  // Si Kt esta calibrada: e_tau = Kt*(I_ref-I_med).
  // Se regula en A para no inventar la constante fisica.
  float errorI = referenciaCorrienteA - corrienteMotorAbsA;
  float ff = PWM_FF_BASE + PWM_FF_POR_AMP * referenciaCorrienteA;
  float provisional = ff + KP_CORRIENTE * errorI + integralCorriente;
  const int pwmMax = calibrando ? min(PWM_CAL_MAX, techoPwmCal) :
                      (estado == SOSTENER_90 || estado == MODO_TORQUE) ?
                        PWM_MAX_SOSTENER : PWM_MAX_ACERCAR;
  if (pwmMax < PWM_MIN_CONTROL) {
    motorOFF(); // proteccion prioritaria sobre velocidad
    return;
  }

  // Anti-windup del PI de corriente.
  if (!((provisional >= pwmMax && errorI > 0.0f) ||
        (provisional <= PWM_MIN_CONTROL && errorI < 0.0f))) {
    integralCorriente += KI_CORRIENTE * errorI *
                         (DT_CORRIENTE_MS / 1000.0f);
    integralCorriente = constrain(integralCorriente,
                                -LIMITE_INTEGRAL_PWM,
                                 LIMITE_INTEGRAL_PWM);
  }

  float mando = ff + KP_CORRIENTE * errorI + integralCorriente;
  // Si ya hay demasiada corriente, la salida SI puede llegar a 0.
  // No forzar PWM minimo cuando I_medida supera I_referencia.
  if (mando < PWM_MIN_CONTROL) {
    if (calibrando && corrienteMotorAbsA < I_PREVENTIVA_A * 0.90f &&
        pwmMax >= PWM_CAL_MIN_CONTINUO) {
      // Mantener un PWM pequeno y continuo en vez de dar arrancadas.
      aplicarPWM(1, PWM_CAL_MIN_CONTINUO);
    } else {
      motorOFF();
    }
    return;
  }
  int pwm = constrain((int)roundf(mando), PWM_MIN_CONTROL, pwmMax);
  aplicarPWM(sentidoSolicitado, pwm);
}

// ------------------------------------------------------------------------
// SECUENCIA ORIGINAL INFRARROJO / VUELTA / POSICION.
// ------------------------------------------------------------------------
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
  if (ahora - ultimoMovimiento > TIMEOUT_ENCODER_MS &&
      ahora - inicioEstado > TIMEOUT_ENCODER_MS &&
      (pwmActual > 0 || referenciaCalA >= CORRIENTE_CAL_MAX_A - 0.05f ||
       techoPwmCal < PWM_MIN_CONTROL)) {
    fallar(F("SIN AVANCE EN BUSQUEDA; REVISAR CARGA/LIMITE"));
    return;
  }
  moverCalibracionLenta();
}

void esperarPrimerIR() {
  motorOFF();
  nuevaMarcaIR();
  if (millis() - inicioEstado < PAUSA_CERO_MS) return;
  estado = MEDIR_VUELTA;
  inicioEstado = millis();
  ultimoMovimiento = inicioEstado;
  Serial.println(F("CONTANDO PULSOS HASTA SEGUNDO IR"));
  iniciarVelocidadCal();
  moverCalibracionLenta();
}

void medirVuelta() {
  unsigned long ahora = millis();
  long p = leerEncoder();
  long avance = p - primerCero;
  long pulsos = labs(avance);
  if (signoAvance == 0 && pulsos >= 4)
    signoAvance = avance > 0 ? 1 : -1;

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
  if (ahora - ultimoMovimiento > TIMEOUT_ENCODER_MS &&
      ahora - inicioEstado > TIMEOUT_ENCODER_MS &&
      (pwmActual > 0 || referenciaCalA >= CORRIENTE_CAL_MAX_A - 0.05f ||
       techoPwmCal < PWM_MIN_CONTROL)) {
    fallar(F("SIN AVANCE EN VUELTA; REVISAR CARGA/LIMITE"));
    return;
  }
  moverCalibracionLenta();
}

void esperarSegundoIR() {
  motorOFF();
  nuevaMarcaIR();
  if (millis() - inicioEstado < PAUSA_SEGUNDO_IR_MS) return;
  prepararPID();
}

// En modo torque, NUNCA se llama al PID de posicion; solo PI de corriente.
// Los limites del encoder se usan como PARADAS DE SEGURIDAD, no control.
void vigilarModoTorque() {
  const unsigned long ahora = millis();
  if (pulsosPorVuelta > 0 && signoAvance != 0) {
    const float grados = (float)(leerEncoder() - segundoCero) * signoAvance *
                          360.0f / (float)pulsosPorVuelta;
    if (grados < ANGULO_MIN_SEGURIDAD || grados > ANGULO_MAX_SEGURIDAD) {
      fallar(F("TORQUE: ANGULO FUERA DE RANGO"));
      return;
    }
  }
  const unsigned long dt = ahora - ultimaSupervisionTorque;
  if (dt >= DT_SUPERVISION_TORQUE_MS) {
    const long p = leerEncoder();
    const float pps = (float)labs(p - encoderAnteriorTorque) *
                      1000.0f / (float)dt;
    encoderAnteriorTorque = p;
    ultimaSupervisionTorque = ahora;
    if (pps > VELOCIDAD_MAX_TORQUE_PPS) {
      if (muestrasVelAltaTorque < 255) ++muestrasVelAltaTorque;
    } else {
      muestrasVelAltaTorque = 0;
    }
    if (muestrasVelAltaTorque >= 2) {
      fallar(F("TORQUE: EXCESO VELOCIDAD"));
    }
  }
}

void reiniciarBusqueda() {
  detenerTotal();
  integralPos = 0.0f;
  torqueObjetivoNm = 0.0f;
  encoderInicio = leerEncoder();
  encoderVigilancia = encoderInicio;
  primerCero = 0;
  segundoCero = 0;
  pulsosPorVuelta = 0;
  signoAvance = 0;
  const bool lectura = (digitalRead(PIN_IR) == IR_ACTIVO);
  irRawAnterior = lectura;
  irEstable = lectura;
  cambioIR = millis();
  inicioEstado = millis();
  ultimoMovimiento = inicioEstado;
  inicioAltaCorriente = 0;
  ultimaReduccionCorriente = 0;
  conteoSobreCorriente = 0;
  reduccionesEnVentana = 0;
  estado = BUSCAR_CERO;
  iniciarVelocidadCal();
  Serial.println(F("REINICIO AUTOMATICO: BUSCANDO PRIMER IR"));
}

// Comandos: T torque_Nm (modo de torque independiente), T (diagnostico),
// P (regresar a secuencia automatica), K valor, I0 valor,
// CAL masa_kg radio_m corriente_A (calcular Kt con medicion real), S parar.
// Menu integrado en el mismo Arduino. Se muestra UNA vez, no en cada ciclo.
// Durante el menu se suspende solo la IMPRESION de graficas, no el PID ni PI.
enum PasoMenu { ELEGIR_OPCION, PEDIR_TORQUE, PEDIR_KT, PEDIR_I0, PEDIR_CAL };
PasoMenu pasoMenu = ELEGIR_OPCION;

void mostrarMenu() {
  Serial.println(F(""));
  Serial.println(F("======== CONTROL DE TORQUE - EQUIPO 8 ========"));
  Serial.println(F("1. Ver estado, corriente y torque"));
  Serial.println(F("2. Especificar torque objetivo [N*m]"));
  Serial.println(F("3. Torque a cero [T 0]"));
  Serial.println(F("4. Calcular Kt (masa, radio, corriente)"));
  Serial.println(F("5. Configurar Kt manualmente"));
  Serial.println(F("6. Configurar corriente sin carga I0"));
  Serial.println(F("7. Reiniciar busqueda IR y posicion 90"));
  Serial.println(F("8. Encender graficas Teleplot"));
  Serial.println(F("9. DETENER MOTOR (fallo enclavado)"));
  Serial.println(F("0. Mostrar este menu"));
  Serial.println(F("Escribe numero y ENTER (o M para volver al menu)."));
  Serial.println(F("NOTA: torque directo solo tras alcanzar 90 y calibrar Kt."));
  Serial.print(F("Opcion: "));
}

void configurarGraficas(bool activar) {
  graficasTeleplot = activar;
  EEPROM.update(EEPROM_GRAFICAS_ADDR, activar ? EEPROM_GRAFICAS_ON : 0x00);
  if (activar) {
    Serial.println(F("GRAFICAS ON. Series >... para Teleplot en el mismo COM."));
    Serial.println(F("Para recuperar el menu, enviar M desde monitor serial."));
    Serial.println(F("Al abrir otro programa en COM, UNO puede reiniciarse."));
  } else {
    Serial.println(F("GRAFICAS OFF. Terminal libre para menu."));
    pasoMenu = ELEGIR_OPCION;
    mostrarMenu();
  }
}

char bufferSerial[64];
byte longitudSerial = 0;
unsigned long ultimoCaracterSerial = 0;

bool leerFloatValido(char *texto, float &resultado) {
  while (*texto == ' ' || *texto == '=' || *texto == '\t') ++texto;
  char *fin = texto;
  const double d = strtod(texto, &fin);
  while (*fin == ' ' || *fin == '\t') ++fin;
  if (fin == texto || *fin != '\0' || !isfinite(d) ||
      d < -1000.0 || d > 1000.0) return false;
  resultado = (float)d;
  return true;
}

// Se introducen datos medidos, no se estima Kt con una corriente al azar.
// Usar CAL m_kg radio_m corriente_manteniendo_A tras medir I0.
void calcularKtConDatos(char *texto) {
  float valores[3];
  for (byte i = 0; i < 3; ++i) {
    while (*texto == ' ' || *texto == '\t') ++texto;
    if (!*texto) { Serial.println(F("USO: CAL masa_kg radio_m I_carga_A")); return; }
    char *fin = texto;
    const double d = strtod(texto, &fin);
    if (fin == texto || !isfinite(d)) {
      Serial.println(F("CAL: DATO INVALIDO")); return;
    }
    valores[i] = (float)d;
    if (i < 2 && *fin != ' ' && *fin != '\t') {
      Serial.println(F("CAL: SEPARAR CON ESPACIOS")); return;
    }
    texto = fin;
  }
  while (*texto == ' ' || *texto == '\t') ++texto;
  if (*texto || valores[0] <= 0.0f || valores[0] > 5.0f ||
      valores[1] <= 0.0f || valores[1] > 1.0f ||
      valores[2] <= corrienteSinCargaA + 0.05f ||
      valores[2] > I_MAX_TORQUE_DIRECTO_A) {
    Serial.println(F("CAL INVALIDA: m>0, r>0, I_carga>I0+0.05 y <=1A"));
    return;
  }
  const float torqueMedido = valores[0] * GRAVEDAD_M_S2 * valores[1];
  const float ktCalculada = torqueMedido /
                            (valores[2] - corrienteSinCargaA);
  if (!isfinite(ktCalculada) || ktCalculada <= 0.0f ||
      ktCalculada > 100.0f) {
    Serial.println(F("CAL: RESULTADO INVALIDO")); return;
  }
  if (estado == MODO_TORQUE) {
    motorOFF();
    referenciaCorrienteA = 0;
    sentidoSolicitado = 0;
    torqueObjetivoNm = 0;
    // No cambiar Kt mientras el lazo activo gira.
    fallar(F("CAMBIO CALIBRACION EN MODO TORQUE: REINICIAR"));
    return;
  }
  ktEquivalenteNmA = ktCalculada;
  guardarCalibracion();
  Serial.print(F("CAL_m_kg: ")); Serial.println(valores[0], 4);
  Serial.print(F("CAL_r_m: ")); Serial.println(valores[1], 4);
  Serial.print(F("CAL_I0_A: ")); Serial.println(corrienteSinCargaA, 4);
  Serial.print(F("CAL_I_carga_A: ")); Serial.println(valores[2], 4);
  Serial.print(F("CAL_torque_Nm: ")); Serial.println(torqueMedido, 6);
  Serial.print(F("CAL_Kt_Nm_A: ")); Serial.println(ktEquivalenteNmA, 6);
  Serial.println(F("CAL: GUARDADA EEPROM. COPIAR DATOS A README Y CODIGO"));
}

void procesarComando(char *linea) {
  while (*linea == ' ' || *linea == '\t') ++linea;
  size_t n = strlen(linea);
  while (n && (linea[n-1] == ' ' || linea[n-1] == '\t'))
    linea[--n] = '\0';

  if ((linea[0] == 'S' || linea[0] == 's') && linea[1] == '\0') {
    fallar(F("PARADA POR USUARIO"));
    return;
  }
  if ((linea[0] == 'P' || linea[0] == 'p') && linea[1] == '\0') {
    if (estado == FALLO) {
      Serial.println(F("FALLO ENCLAVADO: REVISAR Y REINICIAR ARDUINO"));
    } else {
      reiniciarBusqueda();
    }
    return;
  }
  if ((linea[0] == 'C' || linea[0] == 'c') &&
      (linea[1] == 'A' || linea[1] == 'a') &&
      (linea[2] == 'L' || linea[2] == 'l') &&
      (linea[3] == ' ' || linea[3] == '\t')) {
    calcularKtConDatos(linea + 4);
    return;
  }
  if ((linea[0] == 'T' || linea[0] == 't') &&
      (linea[1] == ' ' || linea[1] == '=')) {
    float tau = 0.0f;
    if (!leerFloatValido(linea + 2, tau)) {
      Serial.println(F("USO: T 0.05 (N*m); T 0 para liberar")); return;
    }
    if (estado == FALLO) {
      Serial.println(F("FALLO ENCLAVADO: REINICIAR ARDUINO")); return;
    }
    // Requerir la secuencia completa para conocer el angulo y las barreras.
    if (estado != SOSTENER_90 && estado != MODO_TORQUE) {
      Serial.println(F("MODO TORQUE SOLO TRAS ALCANZAR 90 GRADOS")); return;
    }
    if (ktEquivalenteNmA <= 0.0f) {
      Serial.println(F("TORQUE RECHAZADO: CALIBRAR Kt PRIMERO")); return;
    }
    const float iReq = (fabsf(tau) < 0.00001f) ? 0.0f :
                       fabsf(tau) / ktEquivalenteNmA + corrienteSinCargaA;
    if (!isfinite(iReq) || iReq > I_MAX_TORQUE_DIRECTO_A ||
        (iReq > 0.0f && iReq < I_MIN_ACTIVACION_A)) {
      Serial.print(F("TORQUE RECHAZADO, I_REQUERIDA_A: "));
      Serial.println(iReq, 3);
      Serial.println(F("FUERA DEL RANGO DEL PI O DEL LIMITE PROVISIONAL"));
      return;
    }
    // Evita que cambiar bruscamente el modo aplique el PI acumulado.
    if (estado != MODO_TORQUE) {
      detenerTotal();
      estado = MODO_TORQUE;
    }
    integralCorriente = 0.0f;
    integralPos = 0.0f;
    torqueObjetivoNm = tau;
    referenciaCorrienteA = iReq;
    sentidoSolicitado = (tau > 0.0f) ? 1 : (tau < 0.0f ? -1 : 0);
    if (fabsf(tau) < 0.00001f) {
      motorOFF();
      referenciaCorrienteA = 0.0f;
      sentidoSolicitado = 0;
    }
    ultimaSupervisionTorque = millis();
    encoderAnteriorTorque = leerEncoder();
    muestrasVelAltaTorque = 0;
    Serial.print(F("MODO TORQUE DIRECTO: OBJ_Nm="));
    Serial.print(torqueObjetivoNm, 5);
    Serial.print(F(" I_OBJ_A="));
    Serial.println(referenciaCorrienteA, 3);
    Serial.println(F("SIN PID DE POSICION; SIN TIEMPO MAXIMO. VIGILAR MOTOR"));
    return;
  }
  if ((linea[0] == 'T' || linea[0] == 't') && linea[1] == '\0') {
    Serial.print(F("CORRIENTE_MOTOR_A: "));
    Serial.println(corrienteMotorAbsA, 3);
    Serial.print(F("REFERENCIA_CORRIENTE_A: "));
    Serial.println(referenciaCorrienteA, 3);
    if (ktEquivalenteNmA > 0.0f) {
      Serial.print(F("TORQUE_REF_EST_Nm: "));
      Serial.println(torqueReferenciaNm, 5);
      Serial.print(F("TORQUE_MED_EST_Nm: "));
      Serial.println(torqueEstimadoNm, 5);
    } else {
      Serial.println(F("TORQUE N*m: SIN Kt CALIBRADA"));
    }
    return;
  }

  bool esK = (linea[0] == 'K' || linea[0] == 'k') &&
             (linea[1] == ' ' || linea[1] == '=');
  bool esI0 = (linea[0] == 'I' || linea[0] == 'i') &&
              linea[1] == '0' &&
              (linea[2] == ' ' || linea[2] == '=');
  if (!esK && !esI0) return;

  char *texto = linea + (esK ? 2 : 3);
  while (*texto == ' ' || *texto == '=') ++texto;
  char *fin = texto;
  double valor = strtod(texto, &fin);
  while (*fin == ' ') ++fin;
  if (fin == texto || *fin != '\0' || !isfinite(valor) ||
      valor < 0.0 || valor > (esK ? 100.0 : 3.0)) {
    Serial.println(F("PARAMETRO INVALIDO"));
    return;
  }
  if (estado == MODO_TORQUE) {
    Serial.println(F("SALIR DE MODO TORQUE CON P ANTES DE CAMBIAR K/I0"));
    return;
  }
  if (esK) {
    ktEquivalenteNmA = (float)valor;
    Serial.print(F("Kt_equivalente_Nm_A: "));
    Serial.println(ktEquivalenteNmA, 6);
  } else {
    corrienteSinCargaA = (float)valor;
    Serial.print(F("Corriente_sin_carga_A: "));
    Serial.println(corrienteSinCargaA, 3);
  }
  if (esK && ktEquivalenteNmA == 0.0f) {
    EEPROM.update(0, 0); // invalida firma; no recargar Kt vieja al reiniciar
    Serial.println(F("Kt DESACTIVADA; EEPROM INVALIDADA"));
  } else if (ktEquivalenteNmA > 0.0f) {
    guardarCalibracion();
    Serial.println(F("CALIBRACION GUARDADA EEPROM"));
  }
}

// Solo convierte entradas del menu en los comandos que YA entiende el Arduino.
// No cambia el regulador, estados del motor ni limites de proteccion.
void comandoDesdeMenu(const char *prefijo, const char *dato) {
  char comando[70];
  strncpy(comando, prefijo, sizeof(comando) - 1);
  comando[sizeof(comando) - 1] = '\0';
  strncat(comando, dato, sizeof(comando) - strlen(comando) - 1);
  procesarComando(comando);
}

void gestionarLineaSerial(char *linea) {
  while (*linea == ' ' || *linea == '\t') ++linea;
  size_t n = strlen(linea);
  while (n && (linea[n-1] == ' ' || linea[n-1] == '\t'))
    linea[--n] = '\0';
  if (!n) return;

  if ((linea[0] == 'M' || linea[0] == 'm') && linea[1] == '\0') {
    pasoMenu = ELEGIR_OPCION;
    if (graficasTeleplot) configurarGraficas(false);
    else mostrarMenu();
    return;
  }
  if (linea[0] == '8' && linea[1] == '\0') {
    configurarGraficas(!graficasTeleplot);
    return;
  }
  // En modo graficas tambien se aceptan los comandos antiguos si el cliente
  // conectado puede transmitir texto serial. Para menu enviar M.
  if (graficasTeleplot) {
    procesarComando(linea);
    return;
  }
  if (pasoMenu != ELEGIR_OPCION) {
    switch (pasoMenu) {
      case PEDIR_TORQUE: comandoDesdeMenu("T ", linea); break;
      case PEDIR_KT: comandoDesdeMenu("K ", linea); break;
      case PEDIR_I0: comandoDesdeMenu("I0 ", linea); break;
      case PEDIR_CAL: comandoDesdeMenu("CAL ", linea); break;
      default: break;
    }
    pasoMenu = ELEGIR_OPCION;
    mostrarMenu();
    return;
  }

  // Compatible con comandos anteriores, p.ej. 'T 0.05' o 'CAL 0.2 0.05 0.8'.
  if (linea[1] != '\0' || (linea[0] < '0' || linea[0] > '9')) {
    procesarComando(linea);
    mostrarMenu();
    return;
  }
  switch (linea[0]) {
    case '0': mostrarMenu(); break;
    case '1': {
      Serial.print(F("ESTADO MOTOR: "));
      switch (estado) {
        case BUSCAR_CERO: Serial.println(F("BUSCAR_CERO")); break;
        case PAUSA_PRIMER_IR: Serial.println(F("PAUSA_PRIMER_IR")); break;
        case MEDIR_VUELTA: Serial.println(F("MEDIR_VUELTA")); break;
        case PAUSA_SEGUNDO_IR: Serial.println(F("PAUSA_SEGUNDO_IR")); break;
        case ACERCAR_90: Serial.println(F("ACERCAR_90")); break;
        case SOSTENER_90: Serial.println(F("SOSTENER_90")); break;
        case MODO_TORQUE: Serial.println(F("MODO_TORQUE")); break;
        case FALLO: Serial.println(F("FALLO")); break;
      }
      Serial.print(F("Kt [Nm/A]: ")); Serial.println(ktEquivalenteNmA, 6);
      Serial.print(F("I0 [A]: ")); Serial.println(corrienteSinCargaA, 3);
      char cmdT[] = "T";
      procesarComando(cmdT);
      mostrarMenu();
      break;
    }
    case '2':
      pasoMenu = PEDIR_TORQUE;
      Serial.println(F("Torque objetivo en N*m (ej. 0.05, -0.05 o 0):"));
      break;
    case '3': {
      char cmd[] = "T 0";
      procesarComando(cmd);
      mostrarMenu();
      break;
    }
    case '4':
      pasoMenu = PEDIR_CAL;
      Serial.println(F("Ingresa MASA_kg RADIO_m CORRIENTE_A, separados por espacios:"));
      break;
    case '5':
      pasoMenu = PEDIR_KT;
      Serial.println(F("Introduce Kt calibrada [N*m/A]:"));
      break;
    case '6':
      pasoMenu = PEDIR_I0;
      Serial.println(F("Introduce corriente SIN carga [A]:"));
      break;
    case '7': {
      char cmd[] = "P";
      procesarComando(cmd);
      mostrarMenu();
      break;
    }
    case '9': {
      char cmd[] = "S";
      procesarComando(cmd);
      mostrarMenu();
      break;
    }
    default:
      Serial.println(F("Opcion desconocida"));
      mostrarMenu();
      break;
  }
}

void recibirSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (longitudSerial) {
        bufferSerial[longitudSerial] = '\0';
        gestionarLineaSerial(bufferSerial);
        longitudSerial = 0;
      }
    } else if (longitudSerial < sizeof(bufferSerial) - 1) {
      bufferSerial[longitudSerial++] = c;
      ultimoCaracterSerial = millis();
    } else longitudSerial = 0;
  }
  if (longitudSerial && millis() - ultimoCaracterSerial > 180UL) {
    bufferSerial[longitudSerial] = '\0';
    gestionarLineaSerial(bufferSerial);
    longitudSerial = 0;
  }
}

void setup() {
  digitalWrite(PIN_ENB, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  detenerTotal();

  pinMode(ENC_A, INPUT_PULLUP);
  pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), contarEncoder, RISING);
  pinMode(PIN_IR, INPUT_PULLUP);
  pinMode(PIN_ACS, INPUT);
  Serial.begin(115200);
  graficasTeleplot = (EEPROM.read(EEPROM_GRAFICAS_ADDR) == EEPROM_GRAFICAS_ON);
  cargarCalibracion();

  calibrarACS712();
  // Con corriente cero el ACS712-05B debe quedar cerca de Vcc/2.
  if (offsetACS < 350.0f || offsetACS > 700.0f) {
    fallar(F("OFFSET ACS712 FUERA DE RANGO"));
    return;
  }

  encoderInicio = leerEncoder();
  encoderVigilancia = encoderInicio;
  bool lectura = (digitalRead(PIN_IR) == IR_ACTIVO);
  irRawAnterior = lectura;
  irEstable = lectura;
  cambioIR = millis();
  inicioEstado = millis();
  ultimoMovimiento = inicioEstado;
  ultimaCorriente = inicioEstado;
  ultimoPosicion = inicioEstado;
  ultimoTeleplot = inicioEstado;
  iniciarVelocidadCal();
  Serial.print(F("ACS_ADC_CERO: "));
  Serial.println(offsetACS, 1);
  Serial.print(F("CORTE_PROVISIONAL_A: "));
  Serial.println(I_CORTE_A, 2);
  Serial.println(F("ATENCION: PERFIL 1A SOLO PARA ENSAYOS SUPERVISADOS"));
  Serial.println(F("CAL: VELOCIDAD -> I_REF -> PI CORRIENTE -> PWM"));
  Serial.println(F("CAL: MAX I_SOLICITADA 1A, CORTE 1.30A PROVISIONALES"));
  Serial.println(F("BUSCANDO PRIMER INFRARROJO A VELOCIDAD REDUCIDA"));
  Serial.print(F("VELOCIDAD_CAL_PPS_OBJ: "));
  Serial.println(VELOCIDAD_CAL_PPS, 1);
  Serial.println(F("CONTROL CORRIENTE/TORQUE DISPONIBLE EN PID"));
  Serial.println(F("COMANDOS: K valor, I0 valor, CAL m r I, T tau, P, S"));
  Serial.println(F("T tau SOLO TRAS 90 GRADOS, SIN CONTROL DE POSICION"));
  if (ktEquivalenteNmA <= 0.0f)
    Serial.println(F("Kt SIN CALIBRAR: TORQUE NO SE GRAFICA. CONFIGURAR K valor"));
  if (graficasTeleplot) {
    Serial.println(F("GRAFICAS TELEPLOT ACTIVADAS DESDE EEPROM. Enviar M para menu."));
  } else {
    mostrarMenu();
  }
}

void loop() {
  recibirSerial();
  bool nuevaCorriente = actualizarCorriente();
  vigilarEncoder();

  if (estado != FALLO) {
    switch (estado) {
      case BUSCAR_CERO:
        buscarCero();
        if (estado == BUSCAR_CERO && nuevaCorriente) controlarCorriente();
        break;
      case PAUSA_PRIMER_IR: esperarPrimerIR(); break;
      case MEDIR_VUELTA:
        medirVuelta();
        if (estado == MEDIR_VUELTA && nuevaCorriente) controlarCorriente();
        break;
      case PAUSA_SEGUNDO_IR: esperarSegundoIR(); break;
      case MODO_TORQUE:
        vigilarModoTorque();
        if (estado == MODO_TORQUE && nuevaCorriente)
          controlarCorriente();
        break;
      case ACERCAR_90:
      case SOSTENER_90:
        controlarPosicion();
        // Un unico paso del PI por lectura nueva (cada ~10ms).
        if (nuevaCorriente) controlarCorriente();
        if (estado == ACERCAR_90 &&
            fabsf(ANGULO_OBJETIVO - anguloActual) > 10.0f &&
            pwmActual > 0 &&
            millis() - ultimoMovimiento > TIMEOUT_ENCODER_MS &&
            millis() - inicioAccionamiento > TIMEOUT_ENCODER_MS) {
          fallar(F("ENCODER SIN PULSOS EN APROXIMACION"));
        }
        break;
      case FALLO: break;
    }
  } else {
    motorOFF();
  }
  enviarTeleplot();
}
