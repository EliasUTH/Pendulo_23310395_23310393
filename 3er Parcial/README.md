# Control de torque calculado a partir de la corriente

**Microrobótica | Tercer parcial | Equipo 8**  
**Integrantes: Marco Antonio Gil Martínez - 23310393 & Elías Uriel Torres Hernández - 23310395**  
**Plataforma:** Arduino UNO R3 · **Programa:** `Control_de_corriente.ino`  

## Descripción

Control de un **péndulo accionado por un motorreductor DC XS-451 de 12 V**. Un Arduino UNO adquiere los pulsos del encoder y la corriente del motor mediante un **ACS712-05B**, calcula el torque con una constante `Kt` determinada experimentalmente y regula el PWM de un puente H L298N.

El sistema dispone de **dos modos**:

- **Posición:** identifica 0° con el infrarrojo, mide una vuelta de 360° con el encoder y se posiciona a **90°** mediante un **PID de posición en cascada con un PI de corriente**.
- **Torque independiente:** recibe una referencia en **N·m** por el menú serial, convierte ese torque en corriente objetivo y utiliza exclusivamente el **PI de corriente** para regularla, sin imponer una posición fija.

## Tecnologías implementadas

| Elemento | Función |
| --- | --- |
| **Arduino UNO / Arduino C++ (`.ino`)** | Lectura de sensores, interrupciones, máquina de estados, menú y controladores. |
| **Motorreductor XS-451 (12 V) y L298N** | Accionamiento del péndulo; sentido de giro y PWM. |
| **Encoder incremental e infrarrojo digital** | Posición, velocidad y referencias angulares de 0° y 360°. |
| **ACS712-05B (185 mV/A)** | Medición de corriente con calibración de *offset* y filtrado. |
| **PID de posición + PI de corriente** | Control en cascada a 90° y regulación independiente de corriente/torque. |
| **EEPROM** | Conservación de `Kt`, corriente de referencia sin carga y configuración de gráficas. |
| **Comunicación serial y Teleplot** | Menú interactivo y visualización de las señales a **115200 baudios**. |

### Conexiones principales

| Dispositivo | Arduino UNO |
| --- | --- |
| L298N `IN3`, `IN4`, `ENB` | D9, D8, D10 (PWM; **retirar jumper ENB**) |
| Encoder A / B | D2 / D3 |
| Sensor infrarrojo `OUT` | D4 |
| ACS712 `OUT` | A0 |
| ACS712 alimentación | 5 V y GND |

La fuente de **12 V** alimenta el L298N. El ACS712 está **en serie con un cable del motor**: `OUT3` del puente → `IP+` del ACS712 → `IP−` → motor; el otro cable del motor se conecta a `OUT4`. Arduino, fuente y puente comparten tierra.

## Funcionamiento y método de control

1. **Calibración angular:** busca el primer infrarrojo (0°), se detiene **2 s**, gira hasta la segunda detección y obtiene los pulsos correspondientes a 360°.
2. **Velocidad adaptativa:** durante la búsqueda y la vuelta, usa el encoder para comparar con una referencia de **24 pulsos/s** y ajustar la corriente solicitada según la resistencia mecánica.
3. **Posicionamiento a 90°:** el PID calcula el error angular y genera una referencia de corriente; el PI compara esa referencia con la medición del ACS712 y ajusta el PWM.
4. **Torque directo:** al introducir un torque objetivo, el PID de posición deja de intervenir y el PI mantiene la **corriente objetivo** dentro de las limitaciones del accionamiento.

El ACS712 obtiene su *offset* con **400 lecturas en reposo**. Durante el funcionamiento se promedian **24 muestras por actualización**, cada **10 ms**, y se aplica un filtro exponencial de coeficiente **0.35**. El PID de posición se ejecuta cada **40 ms**.

La estimación del torque se obtiene de la corriente filtrada, por lo que **no equivale a una lectura directa de un torquímetro**. La medición con PWM tampoco representa necesariamente todos los picos instantáneos de corriente.

## Calibración experimental de la constante `Kt`

La constante equivalente del **eje de salida del péndulo** se determinó experimentalmente, utilizando una masa conocida a una distancia medida del eje y la corriente de sostenimiento registrada.

| Dato registrado | Valor |
| --- | ---: |
| Masa `m` | **0.100 kg** |
| Brazo `r` | **0.300 m** |
| Corriente con carga `I` | **0.800 A** |
| Referencia de corriente sin carga `I₀` empleada en la calibración | **0.000 A** |
| Gravedad `g` usada en el programa | **9.80665 m/s²** |

Con el brazo horizontal y la fuerza perpendicular:

\[
\tau = m g r = (0.100)(9.80665)(0.300) = \mathbf{0.2941995\ N\cdot m}
\]

\[
K_t = \frac{\tau}{I-I_0} = \frac{0.2941995}{0.800-0.000}
= \mathbf{0.367749\ N\cdot m/A}
\]

**Resultado experimental verificado: `Kt = 0.3677 N·m/A`.** Los datos se registraron en el controlador mediante `CAL 0.100 0.300 0.800`. El programa almacena la calibración en **EEPROM** y la recupera al encender el equipo; los valores iniciales en cero del archivo `.ino` no sustituyen el registro experimental guardado.

En modo torque, la referencia de corriente se obtiene mediante:

\[
I_{\mathrm{objetivo}}=\frac{|\tau_{\mathrm{objetivo}}|}{K_t}+I_0
\]

El signo del torque solicitado establece el sentido de giro.

## Menú serial y operación

El menú está **integrado en `Control_de_corriente.ino`**; no requiere programas auxiliares. Se utiliza a **115200 baudios**.

| Opción | Acción |
| --- | --- |
| `1` | Consultar corriente, torque y estado. |
| `2` | Establecer torque objetivo (N·m). |
| `3` | Solicitar torque cero. |
| `4` | Calcular `Kt` con masa, radio y corriente. |
| `5` / `6` | Configurar `Kt` / corriente sin carga `I₀`. |
| `7` | Reiniciar calibración y posicionamiento a 90°. |
| `8` | Activar o desactivar gráficas en Teleplot. |
| `9` | Detener el motor. |
| `0` | Mostrar el menú. |

También se admiten comandos seriales como `T 0.05`, `T 0`, `CAL 0.100 0.300 0.800`, `K 0.367749`, `P`, `S` y `M` (regreso al menú). **El modo de torque se habilita después de completar la secuencia de 90°** y no mantiene un ángulo fijo.

## Gráficas y evidencias de Teleplot

La opción **8** habilita la emisión periódica de `Corriente_A`, `Torque_relativo_pct`, `Torque_objetivo_Nm` y `Torque_estimado_Nm`. Las dos series en N·m requieren `Kt` configurada. El torque relativo es un indicador basado en corriente (**1 A = 100 % de referencia**), no un porcentaje del torque nominal del motor.

Las siguientes son **capturas experimentales del equipo**, registradas durante el funcionamiento del péndulo. Las curvas de torque objetivo y estimado permiten observar la referencia solicitada y la respuesta calculada por corriente; los valores negativos expresan el sentido definido en el control.

| Torque objetivo (N·m) | Torque estimado (N·m) |
| --- | --- |
| ![Teleplot: Torque_objetivo_Nm](evidencias/torque_objetivo.webp) | ![Teleplot: Torque_estimado_Nm](evidencias/torque_estimado.webp) |

| Torque relativo: registro 1 | Torque relativo: registro 2 |
| --- | --- |
| ![Teleplot: torque relativo, primera captura](evidencias/torque_relativo_1.webp) | ![Teleplot: torque relativo, segunda captura](evidencias/torque_relativo_2.webp) |

**Video de demostración:** [Ver video de evidencia](https://drive.google.com/file/d/1TAekKq4x7LK_XkXwy1bJaS00rXxVMyww/view?usp=sharing)

## Ejecución y seguridad

Abrir `Control_de_corriente.ino` en el **Arduino IDE**, seleccionar **Arduino Uno**, compilar y cargar. Utilizar el menú por serial y conectar Teleplot al mismo puerto a **115200 baudios**; el monitor serial y Teleplot no deben abrir simultáneamente el puerto COM.

El código incluye una referencia máxima provisional de **1.00 A**, corte por sobrecorriente de **1.30 A**, supervisión de corriente elevada, velocidad y recorrido. El modo torque **no tiene límite automático de 15 segundos**. Estos umbrales son ajustes del proyecto, no especificaciones certificadas del motor o el puente; deben utilizarse soporte mecánico, alimentación protegida y supervisión térmica, ya que al detenerse el motor la carga podría descender.
