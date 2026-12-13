Control de posición y corriente/torque con Arduino UNO
Motorreductor XS-451 de 12 V · Encoder · Sensor infrarrojo · ACS712 · L298N · PlatformIO · Teleplot

Este proyecto controla la posición angular de un motorreductor de corriente directa mediante dos lazos en cascada: un PID de posición (encoder) y un PI de corriente (ACS712). El sistema detecta una marca de referencia, mide los pulsos de una vuelta completa, se desplaza a 90° y trata de conservar esa posición ante perturbaciones externas.

Además, transmite a Teleplot la corriente del motor y un indicador de torque relativo. Si se proporciona una constante de torque equivalente calibrada, también calcula una estimación del torque en N·m.
Estado: prototipo experimental. El indicador de torque relativo no mide directamente torque mecánico y los límites de corriente del programa no son especificaciones certificadas del motor o del puente H.

1. Funcionamiento
1. Búsqueda del primer infrarrojo: el motor gira a velocidad reducida hasta detectar la marca de referencia y la toma como 0°.
2. Pausa de 2 segundos: el motor se detiene.
3. Calibración de 360°: completa una vuelta hasta volver a detectar la marca infrarroja; cuenta los pulsos del encoder para calcular la relación pulsos/vuelta real del montaje.
4. Posicionamiento: avanza desde el segundo cero hasta 90°, con un PID configurado para aproximación suave.
5. Mantenimiento: cambia a las ganancias del PID de sujeción e intenta corregir cualquier desviación mediante una referencia de corriente que regula el PI interno.
6. Monitoreo: envía las señales a Teleplot durante todo el proceso.
En las dos etapas de calibración, el programa usa la velocidad calculada mediante el encoder para aumentar la corriente solicitada cuando pierde velocidad (por ejemplo, durante una subida) y disminuirla cuando el motor acelera. Esto no garantiza que pueda vencer cualquier carga.
2. Componentes
Componente	Función
Arduino UNO R3	Control de la secuencia, PID/PI y comunicación serial
Motorreductor DC XS-451, 12 V	Accionamiento mecánico
Encoder de dos canales (A/B)	Conteo de pulsos y estimación de posición/velocidad
Sensor infrarrojo digital	Referencia física de 0° y detección de cada vuelta
Puente H L298N, canal B	Control de dirección y PWM
Sensor ACS712-05B (5 A)	Medición aproximada de corriente del cable del motor
Fuente de 12 V con limitación de corriente	Alimentación del motor
Cable USB	Programación y datos para Teleplot


La capacidad de medición de 5 A del ACS712 NO significa que el motor o el L298N puedan trabajar a 5 A.
3. Conexiones
Señal	Pin Arduino / conexión
L298N IN3	D9 (salida digital)
L298N IN4	D8 (salida digital)
L298N ENB	D10 (PWM), retirar jumper ENB
Encoder A	D2 (interrupción)
Encoder B	D3
Infrarrojo OUT	D4 (activo en LOW)
ACS712 OUT	A0
ACS712 VCC / GND	5 V / GND del Arduino
Fuente positiva 12 V	VS / alimentación de motor del L298N
Fuente negativa 12 V	GND del L298N
Tierras	GND de fuente, L298N y Arduino en común


Circuito de medición de corriente del motor:
L298N OUT3 ── ACS712 IP+  [sensor]  IP- ── terminal 1 del motor
L298N OUT4 ──────────────────────────────── terminal 2 del motor
El ACS712 se instala en serie con un cable del motor, no en serie con el positivo general de la fuente. Nunca conectes OUT3 ni OUT4 directamente a GND. Revisa además la alimentación lógica y el jumper de 5 V del L298N según tu módulo específico.
4. Estructura del proyecto
Control_de_torque/
├── platformio.ini
├── README.md
└── src/
    └── main.cpp
Configuración de platformio.ini:
[env:uno]
platform = atmelavr
board = uno
framework = arduino

monitor_speed = 115200
upload_port = COM6
monitor_port = COM6
COM6 es el puerto usado anteriormente. Si Windows asigna otro puerto, modifica upload_port y monitor_port. El código utiliza únicamente el framework Arduino y bibliotecas estándar incluidas con él.
5. Instalación y ejecución
1. Instala Visual Studio Code con la extensión PlatformIO IDE y la extensión Teleplot.
2. Abre la carpeta Control_de_torque en VS Code.
3. Verifica que src/main.cpp y platformio.ini correspondan a esta versión.
4. Conecta el Arduino y pulsa Build (✓) en PlatformIO.
5. Cierra Teleplot y el monitor serial antes de pulsar Upload (→), para que el puerto COM esté disponible.
6. Abre Teleplot en el puerto del Arduino a 115200 baudios.
7. Al abrir el puerto, el Arduino puede reiniciarse y comenzar la búsqueda del primer infrarrojo.
Prueba primero sin carga y después con una carga pequeña, apoyada mecánicamente. Evita dejar pesos suspendidos sin una retención independiente del motor.
6. Gráficas de Teleplot
El programa envía los datos cada 200 ms en el formato de Teleplot:
>Corriente_A:0.850
>Torque_relativo_pct:85.0
Estas dos señales se transmiten desde el arranque, incluso si la constante de torque todavía no está calibrada.
Serie	Unidad	Interpretación
Corriente_A	A	Magnitud aproximada y filtrada de la corriente medida por el ACS712
Torque_relativo_pct	% de una base de corriente	Indicador proporcional a la corriente útil. No es el porcentaje del torque máximo del motor.
Torque_estimado_Nm	N·m	Estimación opcional; solo se transmite si Kt es positiva y está configurada


Torque relativo (visible sin Kt)
I_util = max(0, Corriente_A - I0)
Torque_relativo_pct = 100 × I_util / I_BASE_TORQUE_RELATIVO_A
En esta versión, I_BASE_TORQUE_RELATIVO_A = 1.00f: una corriente útil de 1.00 A corresponde a 100% en esta escala comparativa. El valor podría superar 100%; no es un indicador de esfuerzo seguro o capacidad máxima.
Torque estimado en N·m (requiere calibración)
Torque_estimado_Nm = Kt_equivalente × max(0, Corriente_A - I0)
- Kt_equivalente: constante experimental del torque en el eje de salida, en N·m/A. Debe representar la reducción y las pérdidas del mecanismo.
- I0: corriente de referencia sin carga, en amperios.
El valor predeterminado de Kt es 0.0 N·m/A, por lo que Torque_estimado_Nm no aparece hasta configurar una constante positiva calibrada. No se utiliza una constante inventada para producir una gráfica aparentemente real.
Limitación de medición: el ACS712 lee una corriente conmutada por PWM y el programa la promedia y filtra. Esta estimación puede diferir del torque real del eje y no mide picos instantáneos. Para obtener torque mecánico confiable se requiere calibración con una carga/torquímetro de referencia.

7. Comandos por puerto serial
Desde un monitor serial a 115200 baudios:
Comando	Acción
T	Muestra corriente, referencia y, si hay Kt, torque estimado
K valor	Configura Kt_equivalente en N·m/A
I0 valor	Configura la corriente sin carga en A
S	Detiene el programa por software


Ejemplo de sintaxis (los números no corresponden a una calibración real del XS-451):
K 0.12
I0 0.10
T
Después de configurar una Kt positiva, Teleplot también recibirá mensajes como:
>Torque_estimado_Nm:0.09000
Los parámetros enviados con K e I0 no se guardan en memoria permanente: se restablecen al reiniciar el Arduino. Para definirlos al compilar, modifica estas constantes en src/main.cpp:
const float KT_EQUIVALENTE_INICIAL_NM_A = 0.0f;
const float I0_INICIAL_A = 0.0f;
const float I_BASE_TORQUE_RELATIVO_A = 1.00f;
El comando S es una parada de software y no sustituye un interruptor físico de emergencia.
8. Parámetros principales del controlador
Parámetro	Valor de esta versión	Propósito
VELOCIDAD_CAL_PPS	24 pulsos/s	Velocidad objetivo al buscar IR y medir la vuelta
DT_VELOCIDAD_CAL_MS	150 ms	Actualización del regulador de velocidad de calibración
CORRIENTE_CAL_MAX_A	1.00 A	Máximo solicitado durante calibración
DT_POSICION_MS	40 ms	Periodo del PID de posición
DT_CORRIENTE_MS	10 ms	Periodo nominal de actualización del PI de corriente
I_MAX_ACERCAR_A	1.00 A	Máximo solicitado al aproximarse a 90°
I_MAX_SOSTENER_A	1.00 A	Máximo solicitado al mantener 90°
PWM_MAX_ACERCAR	72	Límite PWM de aproximación
PWM_MAX_SOSTENER	95	Límite PWM de mantenimiento
I_CORTE_A	1.30 A	Umbral de corte provisional, no certificado
I_ALTA_SOSTENIDA_A	1.10 A	Umbral de corriente alta mantenida durante 4 s
DT_TELEPLOT_MS	200 ms	Periodo de transmisión de gráficas


El lazo externo de posición calcula una referencia de corriente según el error angular y la velocidad del encoder. El lazo interno de corriente intenta seguirla mediante PWM. La proporcionalidad entre corriente y torque permite aproximar el esfuerzo, pero el sistema no entrega un torque garantizado en N·m sin una medición y calibración adecuadas.
9. Diagnóstico rápido
Problema	Qué revisar
No aparecen las gráficas	Puerto COM, velocidad de 115200 baudios y que ningún otro programa ocupe el serial
Aparece corriente, pero no torque relativo	Confirmar que se cargó el main.cpp de esta versión, que transmite >Torque_relativo_pct:
No aparece Torque_estimado_Nm	Es normal con Kt=0; configurar una Kt equivalente calibrada
Motor gira en sentido contrario	Cableado del motor, secuencia del puente H y sentido del encoder
No se detecta el infrarrojo	Señal D4, nivel activo LOW, marca física y rebote del sensor
ERROR: SOBRECORRIENTE MOTOR	Revisar corriente real, bloqueo, cableado del ACS712, límite seguro del motor y capacidad del L298N
El peso hace caer el eje en 90°	Revisar corriente y PWM disponibles; no asumir que subir las ganancias permitirá superar el torque físico del motor


10. Seguridad y limitaciones
- 1.00 A de referencia y 1.30 A de corte son valores experimentales, no capacidades certificadas del motorreductor XS-451, del L298N ni del cableado.
- Utiliza una fuente con límite de corriente, protección contra sobretemperatura y un corte físico accesible.
- El corte programado depende de lecturas filtradas y no garantiza protección frente a picos de corriente o sobrecalentamiento.
- El motor no puede sostener una carga superior a su torque disponible: en ese caso hacen falta una reducción distinta, contrapeso, freno mecánico o accionamiento de mayor capacidad.
- No sostengas ni detengas el eje con la mano y no coloques una carga que pueda caer libremente ante una pérdida de energía.
Resumen: control de posición a 90°, calibración automática de 0° a 360°, regulación de corriente y visualización de corriente, torque relativo y, tras calibrar Kt, torque estimado en Teleplot.