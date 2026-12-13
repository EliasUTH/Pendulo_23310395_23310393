Control de posición a 90° con PID y medición de corriente
Proyecto de control de un motorreductor DC XS-451 de 12 V mediante Arduino UNO, L298N, encoder, sensor infrarrojo y ACS712 de 5 A. El sistema aprende cuántos pulsos del encoder corresponden a una vuelta del eje, se posiciona a 90° respecto a la referencia infrarroja y continúa corrigiendo desviaciones mediante un PID de posición.

La única gráfica de Teleplot es la corriente leída por el ACS712 (Corriente_A). El código también permite configurar una constante de torque equivalente Kt y consultar una estimación orientativa de torque mediante un comando serial, sin agregar una segunda gráfica. No se utiliza pantalla LCD.
Objetivo
Calibrar una referencia angular mediante el infrarrojo, medir los pulsos de una vuelta completa y mantener una posición de 90° frente a perturbaciones dentro de la capacidad real del motor, el puente H y la fuente. La lectura de corriente permite observar cómo cambia el consumo durante la búsqueda, el giro, el posicionamiento y las correcciones.
Componentes
- Arduino UNO R3.
- Motorreductor DC XS-451 de 12 V, con encoder.
- Puente H L298N.
- Sensor infrarrojo digital con salida OUT.
- Sensor de corriente ACS712-05B (±5 A, sensibilidad nominal de 185 mV/A).
- Fuente externa de 12 V adecuada para el motor y el puente H.
- Cables, conexión USB, protección de alimentación y mecanismo de corte físico.
- Visual Studio Code con PlatformIO y la extensión Teleplot.
Conexiones
Dispositivo	Terminal	Conexión
L298N	IN3	Arduino D9 (PWM)
L298N	IN4	Arduino D8
L298N	ENB	Jumper de habilitación instalado
L298N	OUT3 y OUT4	Terminales del motor DC
Encoder	A	Arduino D2
Encoder	B	Arduino D3
Infrarrojo	OUT	Arduino D4
ACS712	OUT	Arduino A0
ACS712	VCC y GND	5 V y GND del Arduino
Fuente externa	+12 V	ACS712 IP+
ACS712	IP−	Entrada +12V/`VS` del L298N
Fuente externa	Negativo	GND del L298N
Arduino	GND	GND común con el L298N


Importante: comprueba los requisitos de alimentación del encoder y del módulo IR antes de conectarlos. El ACS712 se instala en serie, nunca en paralelo con el motor. En esta ubicación mide la corriente de entrada del puente H; no equivale necesariamente a la corriente instantánea del devanado, particularmente con PWM y frenado eléctrico. No conectes 12 V a A0 ni al pin 5 V del Arduino.
Secuencia automática
1. Al encender o reiniciar el Arduino, el motor permanece apagado mientras se calibra el offset del ACS712.
2. El motor gira hasta detectar por primera vez la marca infrarroja; se registra el 0°.
3. Se detiene durante 2 segundos.
4. Vuelve a girar hasta la siguiente detección de la marca; el programa cuenta los pulsos entre ambas detecciones para obtener una vuelta de 360°.
5. Espera 0.5 segundos y se aproxima lentamente al objetivo 90° desde la segunda marca.
6. Una vez que llega dentro de la tolerancia, activa el modo de retención PID, que continúa leyendo el encoder y corrige desviaciones de posición.
7. Si detecta una condición de fallo, desactiva el accionamiento. No vuelve a arrancar automáticamente desde el estado de fallo.
La referencia de 90° depende de la ubicación física de la marca IR. La medición angular también depende de que el encoder no pierda pulsos.
Control PID
El archivo src/main.cpp utiliza dos modos de control:
Modo	KP	KI	KD	PWM máximo
Aproximación lenta (ACERCAR_90)	1.55	0.12	0.38	72
Retención (SOSTENER_90)	3.30	0.65	0.42	95


Para reducir sobrepasos y vibraciones, el control usa una medición de velocidad angular filtrada con EMA, limitación de integral (anti-windup), frenado anticipado, pulsos cortos cerca del objetivo y márgenes distintos para reaccionar y volver al reposo.

La precisión inicial de llegada se configura con TOLERANCIA_LLEGADA = 1.5 grados. En retención, la corrección se reactiva cuando la desviación alcanza aproximadamente 1.8° y descansa cuando vuelve a una desviación de 0.7° o menos, con velocidad suficientemente baja.
Límite físico: el motor no puede sostener cualquier fuerza. La capacidad de retención está limitada por el torque disponible, la alimentación, el L298N y la temperatura. Cerca del objetivo, el código puede aplicar frenado eléctrico en lugar de PWM de avance continuo; esto no representa torque de sujeción ilimitado.

Medición de corriente y Teleplot
El ACS712-05B se calibra al inicio tomando muestras con el motor sin accionamiento. La corriente se estima usando la sensibilidad nominal del sensor y se suaviza con un filtro EMA.

El puerto serial funciona a 115200 baudios. La única serie para Teleplot es:
>Corriente_A:0.325
El número anterior es un ejemplo; la lectura real puede ser positiva o negativa según el sentido de circulación, el offset y el ruido. Teleplot grafica Corriente_A aproximadamente cada 200 ms. Los mensajes de texto sobre cambios de estado o errores no agregan nuevas gráficas.

El código puede calcular una estimación orientativa de torque en N·m cuando se configura una constante Kt obtenida experimentalmente. El valor inicial de Kt es 0.0 (sin calibrar), así que no se inventan datos de torque. No hay un lazo PI de corriente: el motor sigue controlado por el PID de posición a 90°.
Constante de torque en el programa
Se usan estas variables en src/main.cpp:
const float KT_EQUIVALENTE_INICIAL_NM_A = 0.0f; // Calibrar
const float I_SIN_CARGA_INICIAL_A = 0.0f;       // Medir
Cuando Kt > 0, la estimación interna de torque equivalente se calcula como:
I_util = max(0, abs(Corriente_A) - I_sin_carga)
Torque_estimado_Nm = Kt_equivalente_Nm_A * I_util
Importante sobre la física: esto no es una medición directa del torque. El ACS712 está colocado en la fuente del L298N, así que mide corriente de alimentación, no la corriente de armadura durante todo el ciclo PWM. Por tanto, Kt_equivalente tendría que calibrarse experimentalmente para este montaje, y puede cambiar su validez con el PWM y el régimen de funcionamiento. Tampoco representa la fuerza que el motor puede sostener durante el frenado eléctrico con PWM cero. Para medir torque electromagnético mediante la constante física del motor, se requiere medir la corriente real del devanado con la técnica adecuada.

Si se dispone de una prueba mecánica controlada con una fuerza perpendicular aplicada a un brazo de longitud r, el torque aplicado es tau = m * 9.81 * r (m en kg; r en m). Una estimación equivalente de Kt puede obtenerse al dividir ese torque entre el incremento de corriente medido respecto al ensayo sin carga, solo si la relación se valida en las mismas condiciones. Evita bloquear el eje o ejercer fuerza con la mano.

Puedes modificar las dos constantes directamente en el código o usar los comandos opcionales siguientes; los valores introducidos por serial se pierden al reiniciar el Arduino:
Comando serial	Función
K 0.12	Asignar Kt = 0.12 N·m/A solo a modo de ejemplo, no es un valor verificado del XS-451.
I0 0.15	Asignar I_sin_carga = 0.15 A solo a modo de ejemplo.
T	Mostrar una sola vez la corriente y, si está calibrado, el torque equivalente estimado.
S	Detener el sistema por software.


La única señal que sigue graficando Teleplot es >Corriente_A:valor. Los resultados de T se imprimen como texto de diagnóstico y no generan otra curva.
Instalación con PlatformIO
Estructura sugerida:
Control_de_torque/
├── platformio.ini
├── README.md
└── src/
    └── main.cpp
Contenido de platformio.ini (ajusta COM6 si el puerto cambió):
[env:uno]
platform = atmelavr
board = uno
framework = arduino
upload_port = COM6
monitor_port = COM6
monitor_speed = 115200
1. Abre la carpeta completa Control_de_torque en Visual Studio Code.
2. Copia el programa a src/main.cpp y este archivo a README.md en la raíz.
3. Compila con PlatformIO: Build y verifica SUCCESS.
4. Con el montaje revisado y una zona de movimiento despejada, carga con PlatformIO: Upload.
5. Abre Teleplot, selecciona el puerto del Arduino y configura 115200 baudios.
6. Observa únicamente Corriente_A durante la secuencia automática. Si ya había otras gráficas de una sesión anterior, elimínalas del panel.
No abras Teleplot y el Monitor Serial de PlatformIO sobre el mismo puerto simultáneamente. Abrir el puerto serie puede reiniciar un Arduino UNO; en ese caso la secuencia automática vuelve a comenzar.
Comando de parada
Envía S o s por el puerto serie para solicitar una parada por software. Solo el comando S hace que el programa entre en estado de fallo y desactive el motor. Para volver a ejecutar toda la secuencia es necesario reiniciar el Arduino después de revisar que sea seguro hacerlo. También se admiten K, I0 y T para configurar y consultar la estimación de torque; estos comandos no detienen el motor ni modifican el PID de posición.

Este comando no sustituye un interruptor físico de emergencia.
Parámetros principales
Los parámetros de ajuste están al inicio de src/main.cpp:
- PWM_BUSQUEDA = 55 y PWM_VUELTA = 55: velocidad de los recorridos de calibración.
- PWM_MAX_ACERCAR = 72: límite de potencia en la aproximación.
- PWM_MAX_SOSTENER = 95: límite de potencia en retención.
- OBJETIVO_GRADOS = 90.0: posición angular solicitada.
- MIN_PULSOS_VUELTA = 180, MAX_PULSOS_VUELTA = 1200: límites de calibración de una vuelta.
- TIMEOUT_ENCODER_MS = 2500: vigilancia de ausencia de pulsos en las condiciones contempladas por el programa.
- SENSIBILIDAD_ACS = 0.185: sensibilidad nominal del ACS712 de 5 A, en V/A.
- KT_EQUIVALENTE_INICIAL_NM_A = 0.0: constante de torque equivalente todavía sin calibrar.
- I_SIN_CARGA_INICIAL_A = 0.0: corriente de referencia sin carga pendiente de medir.
- LIMITE_CORRIENTE_A = 0.0: protección de sobrecorriente por software deshabilitada de manera predeterminada.
No aumentes el PWM ni habilites un límite de corriente arbitrario sin verificar las especificaciones y el consumo real del motor, el puente H y la fuente. El promedio del ACS712 puede no detectar picos rápidos de corriente.
Precauciones
- El programa inicia el movimiento automáticamente al arrancar. Mantén el área despejada y evita cargas peligrosas durante las pruebas.
- No sujetes, bloquees ni fuerces el eje con la mano. Si deseas probar la retención, usa una carga mecánica controlada y protegida.
- Usa una fuente de 12 V con limitación de corriente, fusible adecuado y un medio físico accesible para cortar alimentación al motor.
- Revisa que el sentido de giro, el cableado del encoder, la polaridad de alimentación y la posición del sensor IR correspondan al montaje real.
- La protección de corriente por software está deshabilitada inicialmente y el ACS712 no es un dispositivo de protección.
- Ante calentamiento, vibraciones, ruidos extraños o errores de encoder, detén el montaje y revisa el hardware antes de repetir la prueba.
Estado del proyecto
Implementado: búsqueda del cero por infrarrojo, aprendizaje de pulsos por vuelta, posicionamiento a 90°, PID de aproximación y retención, medición filtrada con ACS712, gráfica exclusiva de corriente en Teleplot y cálculo opcional de torque equivalente con Kt calibrable.

Pendiente de validación experimental: precisión angular bajo carga, constantes PID definitivas, límites eléctricos y térmicos, calibración de corriente frente a un instrumento de referencia y determinación de Kt equivalente bajo condiciones controladas.