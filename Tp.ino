/*
 * =============================================================================
 *  TP1 - IoT - 4K4 - 2026
 * =============================================================================
 *
 *  Descripción:
 *    Control de LED integrado (PWM 12 bits) con potenciómetro,
 *    lectura de sensor DHT22, display OLED SH1106 128x64 I2C,
 *    configuración táctil (touch) y alarma por LED externo.
 *
 *  Placa: ESP32 - Placa integrada de la cátedra
 *
 *  MODOS (se cambia con el pulsador — GPIO 19):
 *    Modo 1: Visualizar brillo del LED y valor del potenciómetro
 *    Modo 2: Visualizar temperatura, humedad y uptime
 *    Modo 3: Configurar umbral de brillo MÁXIMO (M) con touch
 *    Modo 4: Configurar umbral de brillo MÍNIMO (m) con touch
 *
 *  ALARMA: Si el brillo supera M o baja de m → LED externo ON
 *          Se muestra en el display en TODOS los modos.
 *
 * =============================================================================
 *  CORRECCIONES APLICADAS (respecto a versión anterior):
 *
 *  [C1] API de PWM actualizada a ESP32 Arduino Core v3+:
 *       ledcSetup() + ledcAttachPin() → ledcAttach()
 *       ledcWrite(canal, val)         → ledcWrite(pin, val)
 *       La API anterior fue deprecada y no compila en el core nuevo.
 *
 *  [C2] Sección crítica en leerTouch():
 *       Las banderas volatile (touchDetectadoMas / touchDetectadoMenos)
 *       se copian y limpian dentro de portDISABLE_INTERRUPTS() /
 *       portENABLE_INTERRUPTS() para evitar la race condition en la que
 *       la ISR escribe "true" justo entre la lectura y la limpieza desde
 *       el loop(), lo que causaría perder un toque silenciosamente.
 *
 *  [C3] Copia atómica de modoActual en el loop():
 *       modoActual es volatile y lo escribe la ISR del pulsador.
 *       Se copia a "modoLocal" al inicio de cada vuelta del loop()
 *       para evitar que su valor cambie a mitad del switch/case.
 *
 *  [C4] Corregido especificador de formato %lu → %u con cast explícito:
 *       En ESP32 (Xtensa gcc) %lu puede producir warnings o resultados
 *       incorrectos para unsigned long de 32 bits. Se usa %u con cast
 *       a unsigned int, que es suficiente para un uptime de ~49 días.
 *
 *  [C5] Agregado #include <cmath> para isnan():
 *       Aunque Arduino suele exponer isnan() globalmente, la función
 *       pertenece al estándar C++ <cmath>. Incluirlo explícitamente
 *       garantiza portabilidad entre versiones del toolchain.
 *
 *  [C6] delay(50) al final del loop reemplazado por delay(10):
 *       El delay fijo de 50 ms sumaba latencia no declarada a todos los
 *       intervalos gestionados con millis(). Con 10 ms el procesador
 *       descansa igualmente sin distorsionar el timing.
 * =============================================================================
 */

// =============================================================================
//  INCLUDES
// =============================================================================

#include <DHT.h>             // Sensor DHT22 — Adafruit DHT sensor library
#include <Adafruit_GFX.h>    // Gráficos base para el display OLED
#include <Adafruit_SH110X.h> // Driver específico para el controlador SH1106

// [C5] isnan() pertenece a <cmath>. Incluirlo explícitamente garantiza que el
//      compilador lo encuentre independientemente de la versión del toolchain.
#include <cmath>

// =============================================================================
//  PINES — Placa integrada de la cátedra
// =============================================================================

const int DHT_PIN      = 33;  // Sensor de Humedad y Temperatura (GPIO_NUM_33)
const int PIN_ADC      = 32;  // Potenciómetro — ADC1_CH4 (no afectado por WiFi)
const int PIN_PULSADOR = 19;  // Pulsador del encoder (PIN_ENC_PUSH)
const int PIN_LED_EXT  = 23;  // LED externo rojo (PIN_LED_R) — indica alarma

//  LED_BUILTIN = 2  → LED integrado azul — se controla por PWM
//  SCL display = 22
//  SDA display = 21

// Touch capacitivos (convención de la cátedra, igual que el sketch de ejemplo)
const int TOUCH_MAS   = 12;   // Touch5 — PIN+ (incrementa el umbral activo)
const int TOUCH_MENOS =  4;   // Touch0 — PIN- (decrementa el umbral activo)

// =============================================================================
//  DISPLAY OLED SH1106 — 128x64 — I2C
// =============================================================================

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT  64

// Wire usa por defecto SDA=21 y SCL=22 en ESP32, que coincide con la placa.
Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire);

// =============================================================================
//  SENSOR DHT22
// =============================================================================

DHT dht(DHT_PIN, DHT22);

// =============================================================================
//  PWM — LED integrado (12 bits: 0–4095)
// =============================================================================

// [C1] A partir de ESP32 Arduino Core v3, ledcSetup() y ledcAttachPin() fueron
//      reemplazados por ledcAttach(pin, freq, bits). El canal ya no es un
//      parámetro explícito: ledcWrite() recibe el pin directamente.
#define PWM_BITS  12        // Resolución: 2^12 = 4096 niveles (0–4095)
#define PWM_MAX   4095      // Valor máximo de 12 bits
#define PWM_FREQ  5000      // Frecuencia portadora PWM en Hz

// =============================================================================
//  MODOS DE OPERACIÓN
// =============================================================================

#define MODO_1  1   // LED + potenciómetro
#define MODO_2  2   // Variables ambientales
#define MODO_3  3   // Configurar brillo MÁXIMO (M) con touch
#define MODO_4  4   // Configurar brillo MÍNIMO (m) con touch

// =============================================================================
//  CONSTANTES DE COMPORTAMIENTO
// =============================================================================

#define TOUCH_UMBRAL    40   // Umbral capacitivo: valor raw menor a éste → toque
                             // Valores típicos en reposo: 50–80. Ajustar si hay
                             // falsas detecciones en el ambiente de trabajo.
#define PASO_PCT         5   // Porcentaje que sube/baja cada toque touch
#define DEBOUNCE_BTN   300   // Tiempo mínimo entre pulsaciones válidas [ms]
#define DEBOUNCE_TOUCH 300   // Tiempo mínimo entre toques touch válidos [ms]
#define INTERVAL_DISP  150   // Período de refresco del display [ms]
#define INTERVAL_DHT  2000   // Mínimo intervalo entre lecturas del DHT22 [ms]
                             // El DHT22 necesita al menos 2 s entre muestras.

// =============================================================================
//  VARIABLES GLOBALES
// =============================================================================

// --- Modo de operación ---
// volatile: es escrita desde la ISR del pulsador y leída en loop().
// El qualifier volatile impide que el compilador cachee el valor en un
// registro y garantiza lectura fresca desde memoria en cada acceso.
volatile int modoActual   = MODO_1;
int          modoAnterior = MODO_1;  // Para detectar transiciones de modo

// --- Brillo del LED integrado ---
// Valor ADC crudo (0–4095). Se actualiza en el loop() global para que la
// alarma tenga el dato al día en cualquier modo de operación.
int brilloActual = 0;

// --- Estado de alarma ---
// true cuando el brillo supera M o baja de m. Calculado en verificarAlarma(),
// consultado por mostrarEstadoAlarma() en cada uno de los cuatro modos.
bool alarmaActiva = false;

// --- Umbrales de brillo en porcentaje (0–100) ---
int brilloMaxPct = 100;  // M: umbral máximo (inicialmente 100 %)
int brilloMinPct =   0;  // m: umbral mínimo (inicialmente   0 %)

// --- Banderas de toque (touch) ---
// volatile: escritas en ISR (touchAttachInterrupt) y leídas/limpiadas en
// leerTouch(). La sección crítica en leerTouch() protege la race condition.
volatile bool touchDetectadoMas   = false;
volatile bool touchDetectadoMenos = false;

// --- Cache de lecturas del DHT22 ---
// Se actualiza cada INTERVAL_DHT ms en ejecutarModo2(). Se usan floats porque
// la librería DHT devuelve float y conservar la precisión decimal tiene sentido
// para la visualización con un decimal en display y Serial.
float tempActual = 0.0;
float humActual  = 0.0;

// =============================================================================
//  RUTINAS DE INTERRUPCIÓN (ISR)
// =============================================================================

/*
 * isrPulsador()
 * Avanza el modo de operación de forma cíclica: 1→2→3→4→1.
 * El debounce se implementa por tiempo (millis) dentro de la propia ISR
 * para evitar registrar múltiples pulsaciones por rebote mecánico del botón.
 *
 * IRAM_ATTR: fuerza al compilador a ubicar esta función en RAM interna (IRAM)
 * en lugar de flash. Las ISR deben residir en RAM para garantizar tiempo de
 * respuesta determinístico; desde flash el acceso puede quedar bloqueado si
 * el bus está ocupado por otra operación (ej: escritura a EEPROM/SPIFFS).
 */
void IRAM_ATTR isrPulsador() {
  static uint32_t ultimaVez = 0;
  uint32_t ahora = millis();  // millis() es seguro dentro de ISR en ESP32
  if (ahora - ultimaVez > DEBOUNCE_BTN) {
    ultimaVez  = ahora;
    modoActual = (modoActual % 4) + 1;  // ciclo: 1→2→3→4→1
  }
}

/*
 * isrTouchMas() / isrTouchMenos()
 * Solo levantan la bandera correspondiente. No procesan ningún valor.
 * La lógica de debounce y el consumo de la bandera se hacen en leerTouch(),
 * que corre en el contexto del loop() con interrupciones habilitadas.
 * Mantener las ISR lo más cortas posible es una buena práctica: minimiza el
 * tiempo con interrupciones globales inhibidas y reduce el riesgo de WDT.
 */
void IRAM_ATTR isrTouchMas() {
  touchDetectadoMas = true;
}

void IRAM_ATTR isrTouchMenos() {
  touchDetectadoMenos = true;
}

// =============================================================================
//  SETUP
// =============================================================================

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println(F("TP1 IoT - 4K4 - 2026 - Iniciando..."));

  // --- Pines digitales ---
  pinMode(PIN_PULSADOR, INPUT_PULLUP);  // Activo LOW: reposo=HIGH, pulso=LOW
  pinMode(PIN_LED_EXT,  OUTPUT);
  digitalWrite(PIN_LED_EXT, LOW);       // Alarma apagada al arrancar

  // --- [C1] PWM del LED integrado con la API de ESP32 Core v3+ ---
  // ledcAttach(pin, frecuencia_Hz, bits_de_resolución)
  // No hay canal explícito: el driver lo asigna internamente.
  // La resolución de 12 bits (0–4095) iguala la del ADC para un mapeo directo.
  ledcAttach(LED_BUILTIN, PWM_FREQ, PWM_BITS);
  ledcWrite(LED_BUILTIN, 0);  // LED apagado al arrancar

  // --- ADC a 12 bits (misma resolución que el PWM, mapeo 1:1) ---
  analogReadResolution(PWM_BITS);
  pinMode(PIN_ADC, INPUT);

  // --- Interrupciones ---
  // FALLING: el pulsador con INPUT_PULLUP va HIGH→LOW al presionar.
  attachInterrupt(PIN_PULSADOR, isrPulsador, FALLING);

  // touchAttachInterrupt registra una ISR que se dispara cuando el valor
  // capacitivo raw del pin cae por debajo del umbral (TOUCH_UMBRAL).
  touchAttachInterrupt(TOUCH_MAS,   isrTouchMas,   TOUCH_UMBRAL);
  touchAttachInterrupt(TOUCH_MENOS, isrTouchMenos, TOUCH_UMBRAL);

  // --- Sensor DHT22 ---
  dht.begin();
  delay(500);  // El DHT22 necesita ~500 ms después de begin() para estabilizarse

  // --- Display OLED SH1106 ---
  // begin(dirección_I2C, reset). reset=true fuerza reset por software al inicio.
  display.begin(0x3C, true);
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);
  display.setCursor(0, 0);
  display.println(F("  TP1  IoT  -  4K4"));
  display.println(F("   Catedra  ESP32"));
  display.printf("Fecha: %s\n", __DATE__);  // __DATE__: fecha de compilación
  display.printf("Hora:  %s\n", __TIME__);  // __TIME__: hora de compilación
  display.display();
  delay(2500);  // Splash screen visible 2,5 s

  Serial.println(F("Sistema listo."));
}

// =============================================================================
//  FUNCIONES AUXILIARES
// =============================================================================

/*
 * adcAPct()
 * Convierte un valor ADC crudo (0–4095) a porcentaje entero (0–100).
 *
 * Se usa long en la multiplicación intermedia para evitar overflow:
 *   4095 * 100 = 409.500  →  supera el límite de int (32.767 en plataformas
 *   de 16 bits) aunque en ESP32 int ya es 32 bits. El cast a long es buena
 *   práctica defensiva por si el código se porta a otra plataforma.
 *
 * constrain() garantiza que si analogRead() devolviera un valor fuera del
 * rango esperado (ej: ruido en el pin), el resultado quede en [0, 100].
 */
int adcAPct(int adc) {
  int pct = (int)((long)constrain(adc, 0, PWM_MAX) * 100L / PWM_MAX);
  return pct;
}

/*
 * verificarAlarma()
 * Evalúa si el brillo actual está fuera del rango configurado [m, M],
 * actualiza la variable global alarmaActiva y acciona el LED externo.
 *
 * Se llama en cada vuelta del loop(), ANTES de ejecutar el modo activo,
 * para que alarmaActiva esté siempre al día cuando los displays la muestren.
 */
void verificarAlarma() {
  int pct      = adcAPct(brilloActual);
  alarmaActiva = (pct > brilloMaxPct || pct < brilloMinPct);
  digitalWrite(PIN_LED_EXT, alarmaActiva ? HIGH : LOW);
}

/*
 * mostrarEstadoAlarma()
 * Imprime una línea de estado de alarma al pie del display.
 * Se invoca al final de cada ejecutarModoX() para que la alarma sea visible
 * en TODOS los modos, cumpliendo el punto 5 de la consigna corregida.
 *
 * No llama a display.display(): esa responsabilidad queda en el modo que
 * invoca esta función, evitando refrescos dobles innecesarios.
 */
void mostrarEstadoAlarma() {
  if (alarmaActiva) {
    display.println(F("** ALARMA: LED EXT ON **"));
  } else {
    display.println(F("   Alarma: LED ext off"));
  }
}

/*
 * leerTouch()
 * Lee y consume las banderas touch con debounce temporal.
 *
 * [C2] SECCIÓN CRÍTICA:
 * Las banderas son escritas por ISR y leídas aquí. Sin protección existe
 * una race condition clásica: la ISR podría escribir "true" justo después
 * de que este código lea "false", y la bandera quedaría sin consumir.
 * Peor aún: podría escribir "true" entre la lectura (if) y la limpieza
 * (= false), causando que se pierda silenciosamente ese toque.
 *
 * Solución: deshabilitar interrupciones globalmente durante la copia y
 * limpieza de las banderas. La ventana crítica es de apenas 2–3 instrucciones
 * de máquina, por lo que el impacto en la latencia es despreciable.
 *
 * Retorna: +1 si tocó MAS, -1 si tocó MENOS, 0 si no hay toque válido.
 * Si ambas se disparan simultáneamente, MAS tiene prioridad.
 */
int leerTouch() {
  static unsigned long ultTouch = 0;

  // Verificación rápida antes de entrar a la sección crítica.
  // Si ninguna bandera está activa, no hace falta deshabilitar interrupciones.
  if (!touchDetectadoMas && !touchDetectadoMenos) return 0;

  // Debounce: si aún no pasó el tiempo mínimo, no consumir la bandera.
  // Queda levantada y se reintentará en la próxima vuelta del loop().
  if (millis() - ultTouch <= DEBOUNCE_TOUCH) return 0;

  // --- INICIO DE SECCIÓN CRÍTICA ---
  // portDISABLE_INTERRUPTS() / portENABLE_INTERRUPTS() son las macros
  // de FreeRTOS (que corre bajo Arduino en ESP32) para deshabilitar y
  // re-habilitar las interrupciones en el core actual.
  portDISABLE_INTERRUPTS();
  bool huboMas   = touchDetectadoMas;
  bool huboMenos = touchDetectadoMenos;
  // Se limpian ambas banderas de una vez dentro de la sección crítica.
  // Así se evita que una ISR que llegue justo aquí vuelva a poner "true"
  // antes de que terminemos de leer.
  touchDetectadoMas   = false;
  touchDetectadoMenos = false;
  portENABLE_INTERRUPTS();
  // --- FIN DE SECCIÓN CRÍTICA ---

  ultTouch = millis();

  // MAS tiene prioridad si ambas se dispararon casi simultáneamente
  if (huboMas)   return +1;
  if (huboMenos) return -1;
  return 0;
}

// =============================================================================
//  MODO 1 — LED integrado + potenciómetro
// =============================================================================

/*
 * ejecutarModo1()
 * Muestra en display el valor crudo del ADC (potenciómetro) y el porcentaje
 * de brillo correspondiente, junto con los umbrales M y m vigentes.
 * El LED ya fue actualizado en el loop() global antes de llamar a esta función.
 */
void ejecutarModo1() {
  static unsigned long ultDisplay = 0;

  if (millis() - ultDisplay > INTERVAL_DISP) {
    ultDisplay = millis();
    int pct = adcAPct(brilloActual);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("==== MODO  1 ===="));
    display.printf("Pot ADC: %4d\n",    brilloActual);
    display.printf("Brillo:  %3d %%\n", pct);
    display.printf("Max(M):  %3d %%\n", brilloMaxPct);
    display.printf("Min(m):  %3d %%\n", brilloMinPct);
    mostrarEstadoAlarma();
    display.display();

    Serial.printf("[M1] ADC=%d  Brillo=%d%%  M=%d%%  m=%d%%  Alarma=%s\n",
                  brilloActual, pct, brilloMaxPct, brilloMinPct,
                  alarmaActiva ? "ON" : "off");
  }
}

// =============================================================================
//  MODO 2 — Variables ambientales
// =============================================================================

/*
 * ejecutarModo2()
 * Muestra temperatura, humedad (sensor DHT22) y uptime en segundos.
 *
 * El DHT22 tiene un período mínimo de muestreo de 2 s; leerlo más rápido
 * devuelve NaN o el valor anterior. Se usa un cache (tempActual, humActual)
 * que solo se actualiza con lecturas válidas (verificadas con isnan()).
 *
 * [C5] isnan() requiere <cmath>, incluido al tope del archivo.
 */
void ejecutarModo2() {
  static unsigned long ultDHT     = 0;
  static unsigned long ultDisplay = 0;

  // Lectura del sensor cada INTERVAL_DHT ms
  if (millis() - ultDHT > INTERVAL_DHT) {
    ultDHT = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    // Actualizar cache solo si la lectura es válida (no NaN).
    // Un NaN indicaría timeout de comunicación o sensor desconectado.
    if (!isnan(t) && !isnan(h)) {
      tempActual = t;
      humActual  = h;
    } else {
      Serial.println(F("[M2] Advertencia: lectura DHT22 inválida (NaN). Reintentando..."));
    }
  }

  // Refresco del display cada 500 ms (más lento que el Modo 1
  // porque los datos ambientales cambian lentamente)
  if (millis() - ultDisplay > 500) {
    ultDisplay = millis();

    // [C4] millis() devuelve unsigned long (32 bits en ESP32).
    //      %lu puede generar warnings en Xtensa gcc. Se usa cast a
    //      unsigned int con %u. Suficiente para ~49 días de uptime.
    unsigned int segs = (unsigned int)(millis() / 1000);

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("==== MODO  2 ===="));
    display.printf("Temp:   %5.1f C\n",  tempActual);
    display.printf("Hum:    %5.1f %%\n", humActual);
    display.printf("Uptime: %u s\n",     segs);
    mostrarEstadoAlarma();
    display.display();

    Serial.printf("[M2] Temp=%.1fC  Hum=%.1f%%  Uptime=%us  Alarma=%s\n",
                  tempActual, humActual, segs,
                  alarmaActiva ? "ON" : "off");
  }
}

// =============================================================================
//  MODO 3 — Configurar brillo MÁXIMO (M)
// =============================================================================

/*
 * ejecutarModo3()
 * Permite ajustar el umbral máximo M con los sensores touch.
 *
 * Invariante de diseño: M siempre debe ser estrictamente mayor que m,
 * con al menos PASO_PCT de margen. Esto evita que M baje hasta m (o lo cruce),
 * lo que haría imposible que el LED esté dentro del rango válido.
 */
void ejecutarModo3() {
  static unsigned long ultDisplay = 0;

  int toque = leerTouch();
  if (toque == +1) {
    brilloMaxPct = min(brilloMaxPct + PASO_PCT, 100);
    Serial.printf("[M3] M sube -> %d%%\n", brilloMaxPct);
  } else if (toque == -1) {
    // El límite inferior de M es (m + PASO_PCT) para mantener el margen mínimo
    brilloMaxPct = max(brilloMaxPct - PASO_PCT, brilloMinPct + PASO_PCT);
    Serial.printf("[M3] M baja -> %d%%\n", brilloMaxPct);
  }

  if (millis() - ultDisplay > INTERVAL_DISP) {
    ultDisplay = millis();

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("==== MODO  3 ===="));
    display.println(F(" Config Brillo MAX"));
    display.println(F(" ----------------"));
    display.printf("  >>> M = %3d %%\n", brilloMaxPct);
    display.printf("      m = %3d %%\n", brilloMinPct);
    display.println(F(" [+] Sube  [-] Baja"));
    mostrarEstadoAlarma();
    display.display();
  }
}

// =============================================================================
//  MODO 4 — Configurar brillo MÍNIMO (m)
// =============================================================================

/*
 * ejecutarModo4()
 * Permite ajustar el umbral mínimo m con los sensores touch.
 *
 * Invariante de diseño: m siempre debe ser estrictamente menor que M,
 * con al menos PASO_PCT de margen (simétrico al de ejecutarModo3).
 */
void ejecutarModo4() {
  static unsigned long ultDisplay = 0;

  int toque = leerTouch();
  if (toque == +1) {
    // El límite superior de m es (M - PASO_PCT) para mantener el margen mínimo
    brilloMinPct = min(brilloMinPct + PASO_PCT, brilloMaxPct - PASO_PCT);
    Serial.printf("[M4] m sube -> %d%%\n", brilloMinPct);
  } else if (toque == -1) {
    brilloMinPct = max(brilloMinPct - PASO_PCT, 0);
    Serial.printf("[M4] m baja -> %d%%\n", brilloMinPct);
  }

  if (millis() - ultDisplay > INTERVAL_DISP) {
    ultDisplay = millis();

    display.clearDisplay();
    display.setCursor(0, 0);
    display.println(F("==== MODO  4 ===="));
    display.println(F(" Config Brillo MIN"));
    display.println(F(" ----------------"));
    display.printf("      M = %3d %%\n", brilloMaxPct);
    display.printf("  >>> m = %3d %%\n", brilloMinPct);
    display.println(F(" [+] Sube  [-] Baja"));
    mostrarEstadoAlarma();
    display.display();
  }
}

// =============================================================================
//  LOOP PRINCIPAL
// =============================================================================

/*
 * loop()
 * Estructura de ejecución en 5 pasos secuenciales por vuelta:
 *
 *   PASO 1 — Lectura del potenciómetro (ADC)
 *   PASO 2 — Actualización del LED integrado (PWM)
 *   PASO 3 — Verificación de alarma
 *   PASO 4 — Detección de cambio de modo
 *   PASO 5 — Ejecución del modo activo
 *
 * Los pasos 1–3 corren siempre, fuera del switch, para que el LED y la alarma
 * respondan al potenciómetro en cualquier modo de operación. Esto garantiza
 * que la alarma no quede "ciega" mientras se configura M o m en Modos 3 y 4.
 */
void loop() {

  // ---------------------------------------------------------
  // [C3] COPIA ATÓMICA DE modoActual
  // ---------------------------------------------------------
  // modoActual es volatile y puede ser modificado en cualquier momento por
  // la ISR del pulsador. Si usáramos modoActual directamente en el switch,
  // el valor podría cambiar entre la evaluación del case y la ejecución del
  // cuerpo correspondiente.
  // Al copiarlo a modoLocal al inicio de la vuelta, toda la lógica de esta
  // iteración opera sobre un valor consistente y estable.
  int modoLocal = modoActual;

  // ---------------------------------------------------------
  // PASO 1: LECTURA GLOBAL DEL POTENCIÓMETRO
  // ---------------------------------------------------------
  // Se lee fuera del switch para que brilloActual esté actualizado en
  // todos los modos. La alarma (Paso 3) necesita este valor al día.
  brilloActual = analogRead(PIN_ADC);

  // ---------------------------------------------------------
  // PASO 2: ACTUALIZACIÓN DEL LED INTEGRADO
  // ---------------------------------------------------------
  // [C1] Con la API de Core v3+, ledcWrite recibe el pin (no el canal).
  // El LED sigue al potenciómetro en cualquier modo, lo que permite que la
  // alarma tenga siempre un brillo real con el que comparar los umbrales.
  ledcWrite(LED_BUILTIN, brilloActual);

  // ---------------------------------------------------------
  // PASO 3: VERIFICACIÓN DE ALARMA
  // ---------------------------------------------------------
  // Después de actualizar brilloActual y antes de los displays, para que
  // alarmaActiva esté al día cuando cada modo llame a mostrarEstadoAlarma().
  verificarAlarma();

  // ---------------------------------------------------------
  // PASO 4: DETECCIÓN DE CAMBIO DE MODO
  // ---------------------------------------------------------
  // Al transicionar a un modo nuevo se limpian las banderas touch para evitar
  // que un toque que ocurrió en el modo anterior se consuma en el nuevo.
  // Se compara modoLocal con modoAnterior (ambos del contexto del loop).
  if (modoLocal != modoAnterior) {
    modoAnterior = modoLocal;

    // Limpiar banderas touch con sección crítica (misma razón que en leerTouch)
    portDISABLE_INTERRUPTS();
    touchDetectadoMas   = false;
    touchDetectadoMenos = false;
    portENABLE_INTERRUPTS();

    Serial.printf(">>> Cambio a MODO %d\n", modoLocal);
  }

  // ---------------------------------------------------------
  // PASO 5: EJECUCIÓN DEL MODO ACTIVO
  // ---------------------------------------------------------
  switch (modoLocal) {
    case MODO_1: ejecutarModo1(); break;
    case MODO_2: ejecutarModo2(); break;
    case MODO_3: ejecutarModo3(); break;
    case MODO_4: ejecutarModo4(); break;
    default:
      // Estado inválido: resetear al Modo 1.
      // No debería ocurrir si la ISR funciona correctamente,
      // pero es una salvaguarda ante corrupción de modoActual.
      modoActual = MODO_1;
      Serial.println(F("[ERROR] Modo inválido detectado. Reseteando a Modo 1."));
      break;
  }

  // [C6] delay reducido de 50 ms a 10 ms.
  // Un delay fijo al final del loop suma latencia base a todos los intervalos
  // gestionados con millis(). Con 10 ms el procesador descansa igualmente
  // sin distorsionar significativamente los períodos declarados con #define.
  delay(10);
}
