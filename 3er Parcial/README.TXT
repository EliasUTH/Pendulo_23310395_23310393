Control de posición y torque — Equipo 8 | Microrobótica
Arduino UNO R3 · Motorreductor XS-451 (12 V) · Encoder · Infrarrojo · ACS712-05B · L298N · PlatformIO · Teleplot

Proyecto académico de control de posición y regulación de corriente/torque, con calibración angular automática, menú serial integrado en main.cpp y visualización de corriente y torque estimado en Teleplot.
Versión documentada: main.cpp con menú serial y sin detención automática a los 15 segundos en el modo de torque. Se mantienen las protecciones programadas por corriente, velocidad y recorrido. No significa que el motor sea apto para mantener una carga por tiempo ilimitado.

1. Objetivo
Desarrollar un sistema que:
1. Localice la referencia física de 0° mediante un sensor infrarrojo.
2. Complete una revolución hasta la segunda detección del sensor y calcule los pulsos reales del encoder por vuelta.
3. Se posicione lentamente en 90° utilizando un PID de posición.
4. Intente mantener esa posición con un PI interno de corriente.
5. Permita cambiar a un modo independiente de torque, introduciendo un valor objetivo en N·m desde un menú serial.
6. Muestre en Teleplot la corriente, un indicador relativo y la comparación entre torque objetivo y torque estimado.
En modo torque directo se desactiva el PID de posición. El eje puede girar, bajar la carga o sobrepasar los 90°. Un controlador de torque no equivale a un freno de retención.
2. Materiales
Elemento	Uso
Arduino UNO R3	Control y lectura de sensores
Motorreductor XS-451 de 12 V	Actuador
Encoder integrado o acoplado	Medición de posición y velocidad
Sensor infrarrojo digital	Detección de una marca por revolución
L298N	Puente H para accionar el motor
ACS712-05B (5 A)	Medición aproximada de corriente del motor
Fuente de 12 V con limitación de corriente	Alimentación del motor
Brazo, masa conocida y soporte mecánico	Ensayo de calibración de torque
Cable USB y computadora con VS Code	Programación y monitoreo


El rango de 5 A del ACS712 no es la corriente admisible del motor ni del L298N.
3. Conexiones
Arduino UNO y puente H
Señal	Pin del Arduino	Conexión
IN3	D9	L298N, entrada de sentido
IN4	D8	L298N, entrada de sentido
ENB	D10 (PWM)	L298N, retirar el jumper ENB
Encoder A	D2	Entrada con interrupción
Encoder B	D3	Lectura de dirección
IR OUT	D4	Sensor infrarrojo digital, activo en LOW
ACS712 OUT	A0	Salida analógica del sensor
ACS712 VCC	5 V	Alimentación del sensor
ACS712 GND	GND	Tierra común


Potencia y medición de corriente
Fuente +12 V  ──────────────────> L298N VS (+12 V)
Fuente GND    ──────────────────> L298N GND ───> Arduino GND

L298N OUT3 ──> ACS712 IP+  [sensor]  ACS712 IP- ──> Motor terminal 1
L298N OUT4 ────────────────────────────────────> Motor terminal 2

ACS712 OUT ──> Arduino A0
ACS712 VCC ──> Arduino 5 V
ACS712 GND ──> Arduino GND
El ACS712 va en serie con uno de los cables del motor, no en serie con el positivo de alimentación del puente H en esta versión. No conectar OUT3 u OUT4 a GND. Verificar polaridad, cableado y alimentación antes de energizar el motor.
4. Estructura del proyecto
Control_de_torque/
├── platformio.ini
├── README.md
└── src/
    └── main.cpp
Todo el control y el menú están dentro de src/main.cpp. No hace falta un puente serial en Python.
platformio.ini
[env:uno]
platform = atmelavr
board = uno
framework = arduino
monitor_speed = 115200
upload_port = COM6
monitor_port = COM6
COM6 es el puerto utilizado durante el desarrollo; comprobarlo en el Administrador de dispositivos si el Arduino aparece con otro número. El programa incluye EEPROM.h, incluida con el framework Arduino; no requiere una dependencia adicional de PlatformIO.

Carga: abrir el proyecto en PlatformIO, compilar con Build, subir con Upload y abrir el monitor serial a 115200 baudios. Cerrar otros programas conectados al mismo puerto antes de cargarlo.

Si cuesta escribir en el monitor serial de PlatformIO, es posible agregar:
monitor_filters = send_on_enter
monitor_echo = yes
Se escriben los comandos dentro del monitor serial, no en PowerShell directamente.
5. Secuencia automática
INICIO
   │
   ▼
Buscar marca IR → fijar primer cero (0°)
   │
   ▼
Pausa de 2 segundos
   │
   ▼
Dar una vuelta hasta detectar de nuevo la marca IR
   │   └─ Contar pulsos del encoder → pulsos por vuelta
   ▼
Pausa breve
   │
   ▼
Acercamiento lento a 90° (PID posición + PI corriente)
   │
   ▼
Sostener 90° (PID posición + PI corriente)
   │
   └─ Menú: entrar a MODO TORQUE (PI corriente, SIN PID posición)
Durante las etapas de búsqueda y vuelta, el programa mide la velocidad en pulsos por segundo y modifica la referencia de corriente: pide más cuando disminuye la velocidad, y reduce la demanda cuando el eje gira con menos resistencia. Esta respuesta está limitada por los valores de protección.
6. Arquitectura de control
6.1 Control de posición
El encoder permite calcular la posición a partir de los pulsos medidos por revolución:
ángulo = (pulsos_actuales − pulsos_cero) × signo × 360 / pulsos_por_vuelta
El PID exterior de posición utiliza el error respecto a 90° y la velocidad para calcular una referencia de corriente. El PI interior compara esa referencia con la corriente aproximada medida por el ACS712 y ajusta el PWM de ENB.
6.2 Control independiente de torque
Al solicitar un torque objetivo τ_obj desde el menú, el sistema deja de usar el PID de posición y calcula la corriente solicitada a partir de la constante equivalente del eje de salida:
\[
I_{\mathrm{obj}} = \frac{|\tau_{\mathrm{obj}}|}{K_t} + I_0
\]
Donde:
- K_t es la constante equivalente de torque calibrada en N·m/A.
- I_0 es la corriente de referencia sin carga, en A.
- El signo del torque establece el sentido de giro solicitado.
El PI regula corriente aproximada, no mide el torque mecánico con un transductor. La lectura filtrada del ACS712 bajo PWM introduce incertidumbre.
7. Menú serial integrado
El menú aparece al iniciar, salvo que las gráficas hayan quedado activadas en EEPROM.
======== CONTROL DE TORQUE - EQUIPO 8 ========
1. Ver estado, corriente y torque
2. Especificar torque objetivo [N*m]
3. Torque a cero [T 0]
4. Calcular Kt (masa, radio, corriente)
5. Configurar Kt manualmente
6. Configurar corriente sin carga I0
7. Reiniciar busqueda IR y posicion 90
8. Encender graficas Teleplot
9. DETENER MOTOR (fallo enclavado)
0. Mostrar este menu
Opción	Acción	Consideración
1	Consultar estado y variables	No cambia de modo
2	Solicitar torque en N·m	Requiere Kt > 0 y haber llegado antes a 90°
3	Establecer torque objetivo cero	Libera el accionamiento, no sostiene la carga
4	Calibrar Kt con masa, radio y corriente	Guardar y registrar los datos reales
5	Introducir Kt directamente	Usar únicamente un valor medido/calibrado
6	Introducir corriente sin carga I0	Medirla en el montaje real
7	Reiniciar secuencia de cero → 360° → 90°	El motor puede comenzar a moverse
8	Activar/desactivar datos para Teleplot	Se guarda la selección en EEPROM
9	Detención por software	Queda en estado de fallo; revisar antes de reiniciar
0	Volver a mostrar el menú	No afecta el control


Para elegir torque, escribir 2, Enter, luego por ejemplo 0.20, Enter. Valores negativos solicitan el sentido contrario. Probar primero sin carga suspendida para verificar qué signo corresponde a elevar el brazo.

También se admiten los comandos originales, por ejemplo T 0.20, T 0, K 0.367749, I0 0.05, CAL 0.100 0.300 0.800, P y S, en el puerto serial correcto.
Modo torque sin límite de 15 segundos
Esta versión no incluye el corte automático de 15 s. Una vez activado, el modo de torque continúa hasta que el usuario indique otra acción o se produzca una condición de protección. No hay protección térmica automática del motor en el código. La duración permisible del ensayo debe decidirse según la capacidad real del motor, el puente H y la disipación de calor; no dejarlo energizado sin supervisión.
8. Calibración experimental de Kt
Para un brazo horizontal, con la carga actuando perpendicularmente al brazo, el torque gravitacional es:
\[
\tau = m g r
\]
Y la constante equivalente estimada:
\[
K_t = \frac{m g r}{I_{\mathrm{carga}} - I_0}
\]
Registro aportado durante el desarrollo
Dato	Valor informado
Masa m	0.1000 kg
Radio del brazo r	0.3000 m
Corriente sin carga I0	0.0000 A
Corriente con carga I_carga	0.8000 A
Torque calculado	0.294199 N·m
Constante Kt calculada	0.367749 N·m/A


Sustituyendo los datos:
\[
K_t \approx \frac{0.1000\,(9.80665)\,(0.3000)}{0.8000-0.0000}
     = 0.367749\;\mathrm{N\cdot m/A}
\]
Estado de validación: estos valores fueron compartidos durante la conversación y corresponden a la salida indicada por el programa. No constituyen por sí solos una medición verificada en laboratorio. Se debe confirmar que I0 = 0 A realmente fue medido, que el brazo estuvo horizontal, que la carga se mantuvo estable, que la corriente se obtuvo del mismo sensor/circuito y que no se superaron los límites del hardware. Para mayor confianza, repetir la medición con varias masas y comparar resultados.

Si los valores se confirman, ingresar desde el menú la Kt obtenida mediante la opción 5. La calibración introducida por comandos puede almacenarse en EEPROM. Para cumplir la entrega académica, también deben anotarse los datos validados y la constante final en el código fuente y en este README.
Ejemplo de referencia de corriente
Con Kt = 0.367749 N·m/A e I0 = 0 A:
Torque solicitado	Corriente objetivo teórica
0.05 N·m	0.136 A
0.10 N·m	0.272 A
0.20 N·m	0.544 A
0.2942 N·m	≈ 0.800 A


Las cifras son cálculos, no garantías de que el motor entregue físicamente esos torques.
9. Gráficas en Teleplot
El Arduino envía los datos cada 200 ms, pero únicamente mientras el modo de gráficas esté activado con la opción 8.
Serie	Contenido
Corriente_A	Magnitud aproximada y filtrada de corriente del ACS712
Torque_relativo_pct	Indicador de corriente útil relativa a 1 A, no porcentaje del torque nominal
Torque_objetivo_Nm	Referencia de torque calculada/solicitada, si Kt es válida
Torque_estimado_Nm	Estimación a partir de Kt y corriente medida, si Kt es válida


Formato emitido (ejemplo ilustrativo, no captura real):
>Corriente_A:0.544
>Torque_relativo_pct:54.4
>Torque_objetivo_Nm:0.20000
>Torque_estimado_Nm:0.20008
Para ver las gráficas:
1. Conectar el Arduino al puerto serial correspondiente, a 115200 baudios.
2. Llegar a la opción 8 del menú y activar las gráficas. El estado queda guardado en EEPROM.
3. Cerrar el monitor serial de PlatformIO antes de conectar Teleplot al mismo COM.
4. En Teleplot, crear una fuente Serial sobre ese COM a 115200 baudios y agregar las series disponibles al gráfico.
5. Para enviar comandos desde un cliente serial que lo permita, usar M para regresar al menú; esto desactiva temporalmente las gráficas, que se reactivan con 8.
Nota: el Arduino UNO puede reiniciarse al abrir el puerto serial. Si se cambia entre PlatformIO y Teleplot, la secuencia automática puede volver a comenzar; mantener despejado el recorrido. No conectar ambos programas simultáneamente al mismo puerto. Si Teleplot no muestra las curvas en N·m, comprobar Kt > 0, el estado de la opción 8 y que las series estén agregadas al panel.

Evidencias experimentales pendientes
Guardar capturas reales del ensayo, preferentemente en evidencias/:
- evidencias/01_calibracion_Kt.png — medición y cálculo de la constante.
- evidencias/02_torque_objetivo_vs_estimado.png — dos curvas durante un escalón de referencia.
- evidencias/03_variacion_carga.png — respuesta del controlador frente a una carga controlada.
Las capturas no se incluyen porque todavía no se han proporcionado mediciones ni imágenes experimentales del equipo. Sustituir esta sección por los resultados, condiciones y observaciones reales del banco.
10. Protecciones y límites actuales del código
Parámetro	Configuración de ensayo
Referencia máxima modo torque directo	1.00 A
Corriente máxima solicitada en control de posición	1.00 A
Umbral de corte de corriente	1.30 A, con 4 lecturas consecutivas
Alerta preventiva (corriente filtrada)	1.12 A
Alerta preventiva (corriente sin filtrar)	1.20 A
Corriente alta sostenida	1.10 A durante 4 s
Rango angular supervisado en modo torque	−30° a 210° respecto al segundo cero
Corte por velocidad del encoder en modo torque	Umbral de 90 pulsos/s según lógica programada
Corte por tiempo en modo torque	No disponible en esta versión


Todos los límites eléctricos indicados son provisionales y no certificados. La corriente promediada por software no sustituye una protección eléctrica externa contra picos. El corte por velocidad/recorrido es una supervisión por encoder y no un tope mecánico físico.
Precauciones obligatorias en el banco
- No suspender una masa sin un apoyo físico capaz de evitar su caída. T 0, S, un error, un reinicio o la desconexión de alimentación pueden liberar el eje.
- No frenar el eje con la mano ni acercar dedos a los elementos móviles; usar un brazo y una carga controlados, con resguardo.
- Utilizar una fuente con límite de corriente, fusible/corte físico accesible y observar temperatura del motor y del L298N.
- El programa no verifica la temperatura del motor; sin límite temporal, el sistema podría sobrecalentarse durante una sujeción prolongada.
- Si el torque requerido excede la capacidad del conjunto motorreductor/puente, hay que reducir carga o mejorar el actuador/transmisión, no elevar arbitrariamente la corriente.
11. Resolución de problemas
Síntoma	Revisión sugerida
PowerShell indica que T no existe	Enviar la orden dentro del monitor serial o la consola serial de Teleplot, no en PowerShell.
No puedes escribir en PlatformIO Monitor	Dar foco a la terminal, verificar puerto y agregar send_on_enter / monitor_echo.
No aparece ninguna curva	Activar opción 8, seleccionar COM correcto, configurar 115200 y agregar series.
Solo aparece torque relativo	Verificar calibración Kt > 0; las curvas en N·m se omiten cuando Kt = 0.
Torque directo no arranca	Debe completarse primero la secuencia a 90° y existir Kt válida.
Carga baja al seleccionar un torque	Modo torque no controla posición; verificar sentido del motor, magnitud de referencia, fuerza disponible y apoyo de carga.
ERROR: SOBRECORRIENTE MOTOR	No elevar límites sin validar corriente nominal, conexión del ACS712 y lectura real.
El motor se detiene por velocidad/ángulo	Se activó una protección; revisar datos y mecánica antes de reiniciar.
