/*==============================================================================
  INVERSOR SPWM PUENTE H — ESP32 — ACUMULADOR DE FASE (preparado para PLL)
  ==============================================================================

  ------------------------------------------------------------------------------
  HISTORIAL DE CAMBIOS
  ------------------------------------------------------------------------------
  2026-06-23 — Sesion de extension del motor y modulos de control:
    * MOTOR DE FASE: migrado de indice entero a ACUMULADOR DE FASE 32 bits + tabla
      de seno (DDS/NCO). Frecuencia exacta 60.000 Hz (validado: periodo de rama
      16.66 ms en analizador). Gancho 'phase_increment' listo para futuro PLL.
    * SUPRESION DE PULSO MINIMO: agregado interruptor MIN_PULSE_ENABLE (1/0) para
      activar/desactivar la supresion (util para depurar el cruce en el analizador).
    * SOFT-START: agregado arranque suave de amplitud, SOFTSTART_ENABLE (1/0) y
      SOFTSTART_SEC (tiempo de rampa configurable; 4s por defecto para debug).
      Escala ss_scale en Q15, rampa en el loop(), sin float en la ISR.
    * MONITOR DE TENSION + PROTECCION (FEEDBACK_ENABLE 1/0): el ADC1 (GPIO34)
      sensa la tension de salida real. NO controla amplitud (eso lo hace el
      soft-start hasta la LEY MAXIMA 0.95); MONITOREA y PROTEGE:
        - fb > 1.35V (135VAC) -> CRITICO: apaga el puente, LED (GPIO2) parpadea,
          alerta serial. Requiere reiniciar el ESP32.
        - fb > 1.31V (131VAC) -> ADVERTENCIA de alto voltaje (sigue operando).
        - 1.00-1.30V (100-130VAC) -> estable. <1.00V -> bajo voltaje (reporta).
      Diagnostico al final de la rampa: si el fb fue ~0 en todo el recorrido ->
      "FEEDBACK NULO" (revisa sensado/trafo/divisor); si subio pero bajo -> "bajo
      voltaje"; si en rango -> "estable". Filtro IIR, muestreo lento fuera de ISR.
    * LEY MAXIMA INVIOLABLE: la amplitud nunca supera 0.95 (AMP_MAX_Q15). Es
      proteccion de vida o muerte de los MOSFETs. Clamp duro en el soft-start.
    * Cada modulo tiene su interruptor 1/0 para depuracion aislada.
  ------------------------------------------------------------------------------

  QUE CAMBIA RESPECTO AL LEGACY VALIDADO
  --------------------------------------
  Reemplaza el motor de fase de INDICE ENTERO por un ACUMULADOR DE FASE
  fraccionario (tecnica DDS / NCO). Todo lo demas se conserva igual: fault
  handler, guarda fina del GPTimer, supresion de pulso, las dos bases de tiempo.

  POR QUE (dos razones medidas en el analizador):
  1. RESOLUCION: el indice entero solo daba frecuencias discretas (sampleNum=333
     -> 60.06Hz, 334 -> 59.88Hz, sin nada en medio). El (int) que truncaba
     20000/60=333.33 a 333 clavaba la salida en ~60.06Hz, y la guarda subia a
     ~60.21Hz. El acumulador de 32 bits da resolucion de 4.66 uHz/paso.
  2. PREPARADO PARA PLL: la frecuencia la define UNA variable, phase_increment.
     Un futuro PLL solo ajusta esa variable en tiempo real para enganchar la red.
     El tiempo de guarda en los cruces lo absorbe el lazo del PLL automaticamente.

  COMO FUNCIONA EL ACUMULADOR DE FASE:
    - phase_acc (32 bits) avanza phase_increment cada muestra de portadora.
    - Los bits ALTOS de phase_acc indexan la tabla de seno (idx = acc >> 22).
    - El acumulador DESBORDA naturalmente (wrap de 32 bits) = reinicio del ciclo,
      sin truncamiento. La fase es fraccionaria y exacta.
    - frecuencia = (phase_increment / 2^32) * FREQ_CARR_HZ
    - phase_increment = (f_deseada / FREQ_CARR_HZ) * 2^32

  GANCHO PARA EL PLL:
    phase_increment es 'volatile'. Hoy se fija para 60Hz. Manana, el PLL lo
    modula: si la red adelanta, sube phase_increment; si atrasa, lo baja. El
    NCO (este acumulador) es el oscilador que el PLL pilotea.

  VALIDAR EN ANALIZADOR:
    - Frecuencia de la fundamental: debe medir ~60.0000 Hz (periodo de rama 16.66ms).
    - PWM D0/D1: portadora 20kHz, dead-time 300ns, complementarios.
    - Cruce: durante la guarda (D7) los 4 canales en bajo.
    - SOFT-START: al arrancar, la amplitud sube gradual en SOFTSTART_SEC segundos.
    - FEEDBACK: girar el potenciometro en GPIO34 cambia la amplitud suavemente.
    - Interruptores de debug: MIN_PULSE_ENABLE, SOFTSTART_ENABLE, FEEDBACK_ENABLE
      (1/0) permiten aislar cada modulo para depuracion.

  HARDWARE: ESP32 clasico, APB 80MHz. Core 3.x / IDF v5.x (gptimer).
  FEEDBACK: potenciometro/referencia a GPIO34 (ADC1), con RC 1k+100nF recomendado.
 =============================================================================*/

#include "soc/gpio_struct.h"
#include "driver/gpio.h"
#include "driver/mcpwm.h"
#include "driver/gptimer.h"
#include "soc/rtc.h"
#include "soc/gpio_sig_map.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>

extern "C" void gpio_matrix_in(uint32_t gpio, uint32_t signal_idx, bool inv);

/*==============================================================================
  CAPA DE BASE DE TIEMPO (single source of truth) — sin cambios respecto al legacy
==============================================================================*/
#define APB_HZ        80000000.0f
#define PRESCALER     5
#define TICK_NS       ((1.0f / APB_HZ) * PRESCALER * 1e9f)   // 62.5 ns

#define NS_TO_TICKS(ns)  ((uint32_t)((float)(ns) / TICK_NS + 0.5f))
#define TICKS_TO_NS(t)   ((float)(t) * TICK_NS)

#define DT_TICK_NS          6.25f      // base del dead-time (160MHz), MEDIDA
#define NS_TO_TICKS_DT(ns)  ((uint32_t)((float)(ns) / DT_TICK_NS + 0.5f))
#define DT_TICKS_TO_NS(t)   ((float)(t) * DT_TICK_NS)

#define FREQ_CARR_HZ  20000.0f
#define FREQ_MOD_HZ   60.0f            // frecuencia objetivo de la fundamental
#define DEADTIME_NS   300.0f
#define AMP_PERCENT   0.90f

/* --- SOFT-START (arranque suave de amplitud) ---
   Arranca con amplitud 0 y la sube gradualmente hasta el 100% en SOFTSTART_SEC
   segundos. Evita el golpe de corriente inicial (inrush) que ocurriria si la
   onda arrancara a amplitud plena de golpe -- importante para cargas con
   transformador o capacitivas, y para no estresar los MOSFETs en el arranque.
     SOFTSTART_ENABLE: 1 = activado ; 0 = desactivado (arranca a amplitud plena)
     SOFTSTART_SEC   : duracion de la rampa en segundos (el usuario lo decide)
   Por defecto 4 s para depuracion (rampa lenta, facil de observar en el
   osciloscopio/termografica). En produccion suele bastar 0.5-2 s.              */
#define SOFTSTART_ENABLE  1       // 1 = soft-start activado ; 0 = desactivado
#define SOFTSTART_SEC     4.0f    // duracion de la rampa (segundos). Debug: 4s.

/* --- FEEDBACK / MONITOR DE TENSION DE SALIDA + PROTECCION ---
   CAMBIO DE ENFOQUE: el feedback ya NO controla la amplitud. La amplitud la manda
   el SOFT-START hasta la LEY MAXIMA (0.95). El feedback MONITOREA la tension de
   salida real (sensada) y PROTEGE: vigila sobre-tension y diagnostica el sistema.

   Cadena de sensado (referencia del usuario):
     puente H -> trafo -> filtro -> 120VAC -> trafo reductor -> 12VAC ->
     rectificador -> divisor 100:1 -> ~1.2VDC en el ADC.
   Calibracion: 120VAC = 1.2VDC en el ADC (relacion 100:1).

   ===================  LEY MAXIMA (INVIOLABLE)  ===================
   La amplitud NUNCA supera 0.95. Es regla de vida o muerte de los MOSFETs del
   puente H. Ninguna condicion puede pasar de AMP_MAX_Q15. Clamp duro.
   ================================================================

   UMBRALES DE PROTECCION (vigilados SIEMPRE durante la operacion):
     fb > FB_CRIT  (1.35V / 135VAC) -> CRITICO: apaga el puente por seguridad,
                    LED de la placa parpadea, alerta serial. Requiere reiniciar.
     fb > FB_WARN  (1.31V / 131VAC) -> ADVERTENCIA de alto voltaje (sigue operando).
     FB_OK_LO..FB_OK_HI (1.00..1.30V / 100..130VAC) -> estable, mantiene.
     fb < FB_OK_LO (<1.00V / <100VAC) -> bajo voltaje: reporta + revisa trafo/divisor.

   DIAGNOSTICO AL FINAL DE LA RAMPA (soft-start completo, amplitud en 0.95):
     - Si el fb fue ~0 en TODA la rampa -> "FEEDBACK NULO": revisa conexion del
       sensado, salida del puente, transformador, divisor (falla de deteccion).
     - Si subio pero quedo bajo -> "bajo voltaje": revisa relacion del trafo/divisor.
     - Si esta en rango -> "voltaje estable".

     FEEDBACK_ENABLE : 1 = monitor+proteccion activos ; 0 = desactivado (debug)
     FB_ADC_PIN      : entrada analogica del sensado (ADC1). GPIO34 = ADC1_CH6.
     FB_IIR_SHIFT    : suavizado del filtro IIR (mayor = mas suave).             */
#define FEEDBACK_ENABLE   1       // 1 = monitor+proteccion ; 0 = desactivado (debug)
#define FB_ADC_PIN        34      // GPIO34 = ADC1_CH6 (sensado de tension de salida)
#define FB_IIR_SHIFT      4       // suavizado del IIR (filt += (raw-filt)>>4)
#define FB_SAMPLE_MS      2       // periodo de muestreo del monitor (ms)

/* Umbrales en cuentas de ADC (12 bits, atenuacion 11dB ~0..3.3V).
   counts = V / 3.3 * 4095. Calibracion 120VAC = 1.2V.                          */
#define FB_OK_LO    1240          // 1.00V = 100VAC (minimo del rango estable)
#define FB_OK_HI    1613          // 1.30V = 130VAC (maximo del rango estable)
#define FB_WARN     1625          // 1.31V = 131VAC (inicio de advertencia)
#define FB_CRIT     1675          // 1.35V = 135VAC (critico -> apaga por seguridad)
#define FB_NULL_TH  60            // umbral de "feedback nulo" (~0.05V, casi 0)
#define FB_MIN_OK   1000          // ~0.80V = 80VAC: minimo valido tras la rampa.
                                  // Por debajo de esto al terminar el soft-start
                                  // = anomalia operativa -> apaga el MCPWM.

/* LEY MAXIMA: amplitud absoluta maxima permitida (Q15). 0.95 * 32768. */
#define AMP_MAX_Q15  31129        // 0.95 en Q15 -- LEY MAXIMA, nunca se supera

/* --- LAZO CERRADO DE REGULACION DE TENSION (control INCREMENTAL simple) ---
   Objetivo: mantener la salida en 120VAC (1.20V en el ADC) ajustando la amplitud.
   Si la tension cae por debajo de la banda, SUBE la amplitud un paso; si sube por
   encima, la BAJA un paso; dentro de la banda, no toca (regulado). Siempre dentro
   de la LEY MAXIMA (0.95).

   Control INCREMENTAL (el mas facil de entender):
     si fb < BANDA_LO -> amplitud += VREG_STEP   (falta tension, sube)
     si fb > BANDA_HI -> amplitud -= VREG_STEP   (sobra tension, baja)
     si BANDA_LO <= fb <= BANDA_HI -> no cambia  (regulado, estable)

   Secuencia de arranque: el soft-start sube la amplitud BUSCANDO el setpoint; en
   cuanto el ADC entra en la banda (alcanza ~1.2V), el arranque se detiene en esa
   amplitud (sea 0.70, 0.85, lo que sea) y el lazo la mantiene. Si nunca alcanza
   1.2V ni siquiera a 0.95, se queda en 0.95 y reporta TOPE (carga excesiva / bus bajo).

     VREG_ENABLE  : 1 = lazo cerrado activo ; 0 = amplitud fija (sube a 0.95)
     FB_SETPOINT  : objetivo en cuentas ADC. 1489 = 1.20V = 120VAC.
     VREG_BAND_LO : banda inferior. 1464 = 1.18V (abajo de esto -> sube amplitud).
     VREG_BAND_HI : banda superior. 1513 = 1.22V (arriba de esto -> baja amplitud).
     VREG_STEP    : paso de correccion (Q15) por iteracion. Pequeno = suave/estable.
     VREG_MS      : periodo del lazo (ms). Lento porque la tension cambia despacio.   */
#define VREG_ENABLE    1          // 1 = lazo cerrado de tension ; 0 = amplitud fija
#define FB_SETPOINT    1489       // 1.20V = 120VAC (objetivo, para reportar)
#define VREG_BAND_LO   1464       // 1.18V: abajo de esto -> sube amplitud
#define VREG_BAND_HI   1513       // 1.22V: arriba de esto -> baja amplitud
#define VREG_STEP      40         // paso de correccion por iteracion (Q15).
                                  // Pequeno = suave y estable; grande = rapido pero
                                  // puede oscilar. 40/20ms -> ~0 a 0.95 en ~0.4s/escalon.
#define VREG_MS        20         // periodo del lazo (ms). Lento = estable.

/* --- MACROS DE CONVERSION (para reportes legibles, NO se usan en tiempo critico) ---
   Convierten cuentas de ADC a voltios del pin y a VAC de salida.
   ADC 12 bits, atenuacion 11dB (~3.3V fondo). Calibracion: 1.2V = 120VAC (100:1).   */
#define ADC_TO_V(c)    ((c) * 3.3f / 4095.0f)        // cuentas -> voltios en el pin
#define ADC_TO_VAC(c)  (ADC_TO_V(c) * 100.0f)        // cuentas -> VAC de salida (100:1)
#define Q15_TO_PCT(q)  ((int)((int64_t)(q) * 100 / AMP_MAX_Q15))  // Q15 -> % de ley max

/* LED de alerta (integrado en el DevKit, GPIO2). Parpadea en apagado critico. */
#define ALERT_LED_PIN  2          // LED integrado del ESP32 DevKit

/* --- SUPRESION DE PULSO MINIMO: habilitacion ---
   Interruptor para activar (1) o desactivar (0) la supresion de pulso minimo.
   Util para depurar: con el analizador puedes comparar el cruce CON supresion
   (1, pulsos diminutos cerca del cruce se omiten -> salida limpia) vs SIN
   supresion (0, todos los pulsos salen, incluso los deformes mas estrechos que
   el dead-time). Ajusta segun tu carga y lo que midas.                         */
#define MIN_PULSE_ENABLE  1     // 1 = suprimir pulsos minimos ; 0 = no suprimir

#define MIN_PULSE_NS    (2.0f * DEADTIME_NS * 1.2f)
#define MIN_PULSE_TICKS ((int)(MIN_PULSE_NS / TICK_NS + 0.5f))

#define PERIOD_TICKS    ((int)( (1.0f/FREQ_CARR_HZ)/2.0f/(TICK_NS*1e-9f) - 1.0f + 0.5f ))
#define DEADTIME_TICKS  NS_TO_TICKS_DT(DEADTIME_NS)
#define AMPLITUDE_TICKS ((int)(AMP_PERCENT * PERIOD_TICKS))
#define REAL_FREQ_CARR  ( 1.0f / ((PERIOD_TICKS + 1) * TICK_NS * 1e-9f * 2.0f) )

/*==============================================================================
  ===== ACUMULADOR DE FASE (NCO) — EL CAMBIO CENTRAL =====
==============================================================================*/
#define ACC_BITS     32                       // acumulador de 32 bits
#define TABLE_BITS   10                        // tabla de 2^10 = 1024 entradas
#define TABLE_SIZE   (1 << TABLE_BITS)
#define ACC_SHIFT    (ACC_BITS - TABLE_BITS)   // = 22; bits altos -> indice tabla

/* phase_increment para una frecuencia: (f / f_carr) * 2^32.
   El +0.5 redondea. Usa la portadora REAL (medida), no la nominal.             */
#define PHASE_INC(f)  ((uint32_t)((double)(f) / (double)REAL_FREQ_CARR * 4294967296.0 + 0.5))

/* Frecuencia que el NCO genera con un incremento dado (para reportar/verificar). */
#define FREQ_OF_INC(inc)  ((double)(inc) / 4294967296.0 * (double)REAL_FREQ_CARR)

/* Frecuencia de prueba: cambia este valor y mide; verifica que la salida la
   sigue con precision fina (esto prueba el gancho del futuro PLL).             */
#define TEST_FREQ_HZ   60.0f

/* Tabla de seno CON signo, escalada a la amplitud (como el codigo original).
   idx alto del acumulador -> entrada de la tabla.                              */
int16_t sine_table[TABLE_SIZE];

/* Estado del NCO (volatile: la ISR lo avanza, el PLL/loop lo ajustaria). */
volatile uint32_t phase_acc       = 0;
volatile uint32_t phase_increment = 0;   // se fija en setup; el PLL lo modularia

/* --- SOFT-START: factor de escala dinamico (punto fijo Q15) ---
   ss_scale va de 0 a 32768 (=1.0 en Q15). La ISR multiplica el seno por este
   factor y desplaza 15 bits -> escala la amplitud sin usar float en la ISR.
   El loop() sube ss_scale gradualmente durante SOFTSTART_SEC.                  */
#define SS_ONE  32768                     // 1.0 en punto fijo Q15
/* ss_scale: amplitud (Q15). Con soft-start activo: arranca en 0 y la rampa la sube
   buscando el setpoint (1.2V) o hasta la ley maxima. Sin soft-start: arranca en
   AMP_MAX_Q15 y el lazo (si activo) la baja para regular a 1.2V.                  */
volatile int32_t ss_scale = SOFTSTART_ENABLE ? 0 : AMP_MAX_Q15;

/* --- MONITOR DE TENSION: estado (lo maneja el loop, no la ISR) ---
   fb_filt: estado del IIR (cuentas crudas del ADC).
   fb_max_seen: maximo de fb visto durante la rampa (para el diagnostico final).
   critical_shutdown: bandera de apagado critico (la ISR la respeta -> amplitud 0). */
static   int32_t fb_filt           = 0;     // estado del IIR (crudo ADC)
static   int32_t fb_max_seen       = 0;     // maximo visto en la rampa (diagnostico)
volatile int32_t critical_shutdown = 0;     // 1 = apagado critico activo (alto voltaje)

/*------------------------------------------------------------------------------
  PINES (sin cambios)
------------------------------------------------------------------------------*/
const int HO1 = 23, LO1 = 22, HO2 = 21, LO2 = 19;
const int DIAG_CRUCE = 18;
#define DIAG_BIT (1 << 18)
const int FAULT_DRIVE = 5;
#define FAULT_BIT (1 << 5)
#define HO2_BIT (1 << 21)
#define LO2_BIT (1 << 19)
#define HO1_BIT (1 << 23)
#define LO1_BIT (1 << 22)

#define MCPWM_CMPR0_REG    0x3FF5E040
#define MCPWM_INT_CLR_REG  0x3FF5E11C
#define MCPWM_CLK_CFG      0x3FF5E000
#define MCPWM_TIMER0_CFG0  0x3FF5E004
#define MCPWM_GEN0_STMP    0x3FF5E03C
#define MCPWM_INT_ENA      0x3FF5E110

const int   tmrRegVal = PERIOD_TICKS;
float real_freqCarr   = REAL_FREQ_CARR;
const int   amplitude = AMPLITUDE_TICKS;

/*------------------------------------------------------------------------------
  GUARDA DEL CRUCE (sin cambios)
------------------------------------------------------------------------------*/
#define GUARD_TICKS   10
#define GUARD_CORE    1

volatile int      prevSign    = 0;
volatile int      pendingSign = 0;
volatile uint32_t guard_ticks = GUARD_TICKS;
volatile int      guard_ready = 0;

gptimer_handle_t gt = NULL;
void initGuardTimer(void* arg);

/*==============================================================================
  CALLBACK DEL GPTIMER (fin de guarda) — sin cambios
==============================================================================*/
static bool IRAM_ATTR onGuardElapsed(gptimer_handle_t timer,
                                     const gptimer_alarm_event_data_t *edata,
                                     void *user_ctx) {
  GPIO.out_w1tc = FAULT_BIT;
  if (pendingSign > 0) GPIO.out_w1ts = HO2_BIT;
  else                 GPIO.out_w1ts = LO2_BIT;
  GPIO.out_w1tc = DIAG_BIT;
  return false;
}

/*==============================================================================
  ISR DEL MCPWM (~20 kHz) — AHORA CON ACUMULADOR DE FASE
  El cambio central: en vez de i++ y sin(radVal*i), se avanza el acumulador y se
  lee la tabla. La deteccion de cruce, el fault y la supresion: IGUAL que el legacy.
==============================================================================*/
void IRAM_ATTR MCPWM_ISR(void*) {
  WRITE_PERI_REG(MCPWM_INT_CLR_REG, BIT(3));

  /* --- AVANCE DEL ACUMULADOR DE FASE (NCO) ---
     phase_acc desborda solo (wrap de 32 bits) = fin de ciclo, sin truncamiento.
     idx = bits altos del acumulador -> entrada de la tabla de seno.            */
  phase_acc += phase_increment;
  uint32_t idx = phase_acc >> ACC_SHIFT;          // 0 .. TABLE_SIZE-1
  int sineVal = sine_table[idx];                  // seno con signo, escalado

  /* ESCALA DE AMPLITUD:
     - APAGADO CRITICO: si critical_shutdown esta activo (alto voltaje detectado),
       la salida es 0 incondicionalmente. Maxima prioridad de seguridad.
     - SOFT-START: ss_scale (Q15) rampa la amplitud en el arranque. El loop la sube
       hasta AMP_MAX_Q15 (LEY MAXIMA 0.95), nunca mas. La ISR solo LEE ss_scale.
     El feedback NO escala aqui: solo monitorea/protege desde el loop.            */
  if (critical_shutdown) {
    sineVal = 0;                                       // apagado por seguridad
  } else {
    sineVal = (int)(((int32_t)sineVal * ss_scale) >> 15);   // soft-start (a AMP_MAX)
  }
  int sign    = (sineVal > 0) ? 1 : -1;

  /* --- SUPRESION DE PULSO MINIMO (igual que el legacy) --- */
  /* --- SUPRESION DE PULSO MINIMO (respeta la bandera MIN_PULSE_ENABLE) ---
     Si MIN_PULSE_ENABLE es 0, suppress queda siempre en false y todos los pulsos
     salen (util para ver el comportamiento sin supresion en el analizador).     */
#if MIN_PULSE_ENABLE
  bool suppress = (sineVal > -MIN_PULSE_TICKS && sineVal < MIN_PULSE_TICKS);
#else
  bool suppress = false;
#endif

  /* --- DETECCION DE CRUCE POR CERO (igual que el legacy) --- */
  if (sign != prevSign) {
    GPIO.out_w1ts = FAULT_BIT;
    GPIO.out_w1tc = HO2_BIT | LO2_BIT;
    GPIO.out_w1ts = DIAG_BIT;
    WRITE_PERI_REG(MCPWM_CMPR0_REG, 0);
    pendingSign   = sign;
    uint64_t now = 0;
    gptimer_get_raw_count(gt, &now);
    gptimer_alarm_config_t al = { .alarm_count = now + guard_ticks,
                                  .reload_count = 0,
                                  .flags = { .auto_reload_on_alarm = false } };
    gptimer_set_alarm_action(gt, &al);
    prevSign = sign;
  }

  /* --- ESCRITURA DEL DUTY (igual que el legacy) --- */
  if (suppress) {
    if (sign > 0) WRITE_PERI_REG(MCPWM_CMPR0_REG, 0);
    else          WRITE_PERI_REG(MCPWM_CMPR0_REG, tmrRegVal);
  } else if (sineVal > 0) {
    WRITE_PERI_REG(MCPWM_CMPR0_REG, sineVal);
  } else {
    WRITE_PERI_REG(MCPWM_CMPR0_REG, tmrRegVal + sineVal);
  }
  /* NOTA: ya NO hay 'i++' ni 'if (i>=sampleNum) i=0'. El acumulador se encarga. */
}

/*==============================================================================
  INIT DEL GPTIMER (sin cambios)
==============================================================================*/
void initGuardTimer(void* arg) {
  gptimer_config_t tcfg = {
    .clk_src = GPTIMER_CLK_SRC_APB, .direction = GPTIMER_COUNT_UP,
    .resolution_hz = 1000000, .flags = { .intr_shared = false },
  };
  esp_err_t err = gptimer_new_timer(&tcfg, &gt);
  if (err != ESP_OK) Serial.printf(">>> FALLO gptimer: %s\n", esp_err_to_name(err));
  gptimer_enable(gt);
  gptimer_set_raw_count(gt, 0);
  int64_t t0 = esp_timer_get_time();
  gptimer_start(gt);
  while (esp_timer_get_time() - t0 < 2000) { }
  uint64_t tk = 0; gptimer_get_raw_count(gt, &tk);
  int64_t t1 = esp_timer_get_time();
  gptimer_stop(gt);
  float res = (float)tk / ((float)(t1 - t0) * 1e-6f);
  Serial.printf("GPTimer res: %.0f Hz (%.4f us/tick) GUARD_TICKS=%u\n",
                res, 1e6f / res, guard_ticks);
  gptimer_disable(gt);
  gptimer_event_callbacks_t cbs = { .on_alarm = onGuardElapsed };
  gptimer_register_event_callbacks(gt, &cbs, NULL);
  gptimer_enable(gt);
  gptimer_set_raw_count(gt, 0);
  gptimer_start(gt);
  guard_ready = 1;
  vTaskDelete(NULL);
}

/*==============================================================================
  REPORTE — ahora incluye el NCO y la resolucion de frecuencia
==============================================================================*/
void reportar() {
  Serial.println();
  Serial.println("===== BASE DE TIEMPO + ACUMULADOR DE FASE (NCO) =====");
  Serial.printf("TIMER    : TICK = %.3f ns (APB %.0fMHz / presc %d)\n",
                TICK_NS, APB_HZ/1e6, PRESCALER);
  Serial.printf("DEAD-TIME: %.3f ns/tick (160MHz, medida)\n", DT_TICK_NS);
  Serial.printf("portadora: %.0f Hz -> period_ticks=%d -> real %.2f Hz\n",
                FREQ_CARR_HZ, PERIOD_TICKS, REAL_FREQ_CARR);
  Serial.printf("dead-time: %.0f ns -> %d ticks -> real %.1f ns\n",
                DEADTIME_NS, DEADTIME_TICKS, DT_TICKS_TO_NS(DEADTIME_TICKS));
  Serial.println("----- NCO (acumulador de fase) -----");
  Serial.printf("acumulador: %d bits, tabla %d entradas, shift %d\n",
                ACC_BITS, TABLE_SIZE, ACC_SHIFT);
  Serial.printf("phase_increment = %u\n", phase_increment);
  Serial.printf("frecuencia generada = %.6f Hz (objetivo %.4f)\n",
                FREQ_OF_INC(phase_increment), TEST_FREQ_HZ);
  Serial.printf("resolucion = %.4f uHz por paso de phase_increment\n",
                (1.0/4294967296.0)*REAL_FREQ_CARR*1e6);
  Serial.printf("supresion pulso minimo: %s (umbral %d ticks / %.0f ns)\n",
                MIN_PULSE_ENABLE ? "ACTIVADA" : "desactivada",
                MIN_PULSE_TICKS, MIN_PULSE_NS);
  Serial.printf("soft-start: %s (rampa %.1f s, hasta LEY MAXIMA 0.95)\n",
                SOFTSTART_ENABLE ? "ACTIVADO" : "desactivado", SOFTSTART_SEC);
  Serial.printf("monitor tension: %s",
                FEEDBACK_ENABLE ? "ACTIVADO" : "desactivado");
#if FEEDBACK_ENABLE
  Serial.printf(" (ADC1 GPIO%d) estable=%d..%d, warn>%d, CRITICO>%d",
                FB_ADC_PIN, FB_OK_LO, FB_OK_HI, FB_WARN, FB_CRIT);
#endif
  Serial.println();
  Serial.println("LEY MAXIMA: amplitud nunca supera 0.95 (proteccion MOSFETs)");
#if (FEEDBACK_ENABLE && VREG_ENABLE)
  Serial.printf("LAZO CERRADO: ACTIVO -> regula a %d cuentas (1.20V/120VAC), arranque ~0.70\n",
                FB_SETPOINT);
#else
  Serial.println("LAZO CERRADO: desactivado (amplitud fija tras soft-start)");
#endif
  Serial.println(">>> Para el PLL: ajustar phase_increment mueve la frecuencia <<<");
  Serial.println("=====================================================");
}

void setup() {
  Serial.begin(115200);
  delay(2000);                         // espera a que el USB-serial re-enumere tras
                                       // el reset, para no perder el reporte inicial.
                                       // (500ms era muy corto: el reporte salia antes
                                       //  de que el monitor se conectara.)
  Serial.println();
  Serial.println("==== INVERSOR SPWM — ACUMULADOR DE FASE (preparado para PLL) ====");

  /* Construir la tabla de seno: sin() con signo, escalado a amplitude. */
  for (int k = 0; k < TABLE_SIZE; k++) {
    float ang = 2.0f * PI * k / TABLE_SIZE;
    sine_table[k] = (int16_t)(amplitude * sinf(ang));
  }

  /* Fijar el incremento para la frecuencia objetivo. El PLL lo modularia. */
  phase_increment = PHASE_INC(TEST_FREQ_HZ);

  reportar();

  pinMode(LO2, OUTPUT); pinMode(HO2, OUTPUT);
  pinMode(DIAG_CRUCE, OUTPUT); pinMode(FAULT_DRIVE, OUTPUT);
  GPIO.out_w1tc = FAULT_BIT | HO2_BIT | LO2_BIT | DIAG_BIT;

  /* --- LED de alerta (integrado del DevKit, GPIO2) --- */
  pinMode(ALERT_LED_PIN, OUTPUT);
  digitalWrite(ALERT_LED_PIN, LOW);

  /* --- ADC1 para el MONITOR de tension de salida ---
     Atenuacion 11dB -> rango ~0..3.3V. Resolucion 12 bits (0..4095). Se lee
     lento en el loop(), no aqui. El monitor vigila sobre-tension y diagnostica.   */
#if FEEDBACK_ENABLE
  analogReadResolution(12);                  // 12 bits: 0..4095
  analogSetPinAttenuation(FB_ADC_PIN, ADC_11db);  // rango ~0..3.3V
  fb_filt = analogRead(FB_ADC_PIN);          // semilla del filtro IIR
#endif

  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, HO1);
  mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, LO1);

  mcpwm_config_t pwm_config;
  pwm_config.frequency    = real_freqCarr * 2;
  pwm_config.cmpr_a       = 0;
  pwm_config.cmpr_b       = 0;
  pwm_config.counter_mode = MCPWM_UP_DOWN_COUNTER;
  pwm_config.duty_mode    = MCPWM_DUTY_MODE_0;
  mcpwm_init(MCPWM_UNIT_0, MCPWM_TIMER_0, &pwm_config);

  WRITE_PERI_REG(MCPWM_CLK_CFG, 0);
  uint32_t reg_val = ((PRESCALER - 1) & 0xFF) | ((tmrRegVal & 0xFFFF) << 8);
  WRITE_PERI_REG(MCPWM_TIMER0_CFG0, reg_val);
  WRITE_PERI_REG(MCPWM_GEN0_STMP, 2);

  esp_intr_alloc(ETS_PWM0_INTR_SOURCE, ESP_INTR_FLAG_IRAM, MCPWM_ISR, NULL, NULL);

  mcpwm_deadtime_enable(MCPWM_UNIT_0, MCPWM_TIMER_0,
                        MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE,
                        DEADTIME_TICKS, DEADTIME_TICKS);

  gpio_matrix_in(FAULT_DRIVE, PWM0_F0_IN_IDX, false);
  mcpwm_fault_init(MCPWM_UNIT_0, MCPWM_HIGH_LEVEL_TGR, MCPWM_SELECT_F0);
  mcpwm_fault_set_cyc_mode(MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM_SELECT_F0,
                           MCPWM_FORCE_MCPWMXA_LOW, MCPWM_FORCE_MCPWMXB_LOW);

  TaskHandle_t h = NULL;
  xTaskCreatePinnedToCore(initGuardTimer, "guardInit", 4096, NULL, 5, &h, GUARD_CORE);
  while (guard_ready == 0) { delay(1); }

  WRITE_PERI_REG(MCPWM_INT_ENA, BIT(3));

  Serial.println("Listo. NCO corriendo. Mide la fundamental: debe dar ~60.0000 Hz.");
}

/*==============================================================================
  APAGADO POR SEGURIDAD (mcpwm_stop + fault + bandera)
  Detiene el inversor de forma dura y permanente. Se usa para:
   - Alto voltaje critico (sobre-tension).
   - Anomalia operativa tras la rampa (sin voltaje valido cuando deberia haberlo).
  Detiene el timer del MCPWM, fuerza el fault (D0/D1 a LOW), apaga los brazos
  lentos, y activa critical_shutdown (la ISR pone amplitud 0). Requiere reinicio.
  El LED parpadeante lo maneja el loop mientras critical_shutdown este activo.    */
void apagadoSeguridad(const char* motivo, int fb_val) {
  critical_shutdown = 1;                         // la ISR pone amplitud 0
  mcpwm_stop(MCPWM_UNIT_0, MCPWM_TIMER_0);       // DETIENE el timer del MCPWM
  GPIO.out_w1ts = FAULT_BIT;                     // fuerza D0/D1 a LOW (fault)
  GPIO.out_w1tc = HO2_BIT | LO2_BIT;             // apaga brazos lentos D2/D3
  Serial.println();
  Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
  Serial.printf ("!!! APAGADO POR SEGURIDAD: %s (fb=%d)\n", motivo, fb_val);
  Serial.println("!!! MCPWM detenido. LED parpadeando. Reinicia el ESP32.");
  Serial.println("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!");
}

void loop() {
  /* ============================================================================
     MONITOR DE TENSION + PROTECCION  (corre SIEMPRE, vigila la seguridad)
     ============================================================================
     Lee el sensado de tension de salida por ADC1, filtra con IIR, y aplica la
     logica de proteccion por umbrales. La amplitud la manda el soft-start (hasta
     la LEY MAXIMA 0.95); el feedback NO la controla, solo monitorea y protege.    */
#if FEEDBACK_ENABLE
  int raw = analogRead(FB_ADC_PIN);              // sensado crudo 0..4095
  fb_filt += (raw - fb_filt) >> FB_IIR_SHIFT;    // IIR orden 1 (punto fijo)
  if (fb_filt > fb_max_seen) fb_max_seen = fb_filt;   // registrar maximo (diagnostico)

  /* --- PROTECCION DE ALTO VOLTAJE (maxima prioridad) --- */
  if (!critical_shutdown && fb_filt > FB_CRIT) {
    apagadoSeguridad("ALTO VOLTAJE (>135VAC)", fb_filt);   // mcpwm_stop + fault + LED
  }
#endif

  /* Si esta en apagado por seguridad: parpadea el LED y no hace nada mas.
     Va fuera del bloque de feedback para que el parpadeo funcione siempre.
     Requiere reinicio del ESP32. */
  if (critical_shutdown) {
    digitalWrite(ALERT_LED_PIN, (millis() / 200) & 1);  // blink ~2.5Hz
    delay(20);
    return;
  }

#if FEEDBACK_ENABLE

  /* --- ADVERTENCIA de alto voltaje (sigue operando) --- */
  static uint32_t last_warn = 0;
  if (fb_filt > FB_WARN && (millis() - last_warn > 1000)) {
    Serial.printf(">>> ADVERTENCIA: alto voltaje (fb=%d, >%d / >131VAC)\n", fb_filt, FB_WARN);
    last_warn = millis();
  }
#endif

  /* ============================================================================
     SOFT-START / ARRANQUE: la rampa SUBE la amplitud BUSCANDO el setpoint (1.2V).
     - Con VREG_ENABLE: sube mientras el ADC este por debajo de la banda; se detiene
       cuando alcanza 1.2V (entra en banda) o cuando toca la LEY MAXIMA (0.95). La
       amplitud final de arranque es la que logre 1.2V (puede ser 0.70, 0.85, etc.).
       Tras el arranque, el lazo de regulacion (mas abajo) mantiene esos 1.2V.
     - Sin VREG_ENABLE: sube hasta AMP_MAX_Q15 (0.95) fijo, como antes.
     ============================================================================ */
#if SOFTSTART_ENABLE
  static bool ss_done = false;
  if (!ss_done) {
    const int     STEP_MS = 10;
    const int     n_steps = (int)(SOFTSTART_SEC * 1000.0f / STEP_MS);
    const int32_t inc     = AMP_MAX_Q15 / n_steps;       // velocidad de la rampa

    /* --- REPORTE DE PROGRESO DE LA RAMPA: uno por SEGUNDO ---
       Imprime una linea cada segundo de la rampa, asi el numero de impresiones =
       la duracion en segundos (SOFTSTART_SEC). Con 4s -> 4 reportes; con 5s -> 5.
       Muestra el segundo actual, el % de avance, la amplitud y el ADC capturado.   */
    static uint32_t ramp_t0 = 0;
    static int      last_sec = -1;
    if (ramp_t0 == 0) ramp_t0 = millis();            // marca el inicio de la rampa
    int sec = (int)((millis() - ramp_t0) / 1000);    // segundo actual de la rampa
    if (sec != last_sec && sec < (int)SOFTSTART_SEC) {
      last_sec = sec;
      int pct = (int)((int64_t)ss_scale * 100 / AMP_MAX_Q15);
#if FEEDBACK_ENABLE
      Serial.printf(">>> rampa seg %d/%d (%3d%%) | amplitud=%5d/%d | ADC fb=%4d (buscando 1.2V)\n",
                    sec + 1, (int)SOFTSTART_SEC, pct, (int)ss_scale, AMP_MAX_Q15, (int)fb_filt);
#else
      Serial.printf(">>> rampa seg %d/%d (%3d%%) | amplitud=%5d/%d (feedback OFF)\n",
                    sec + 1, (int)SOFTSTART_SEC, pct, (int)ss_scale, AMP_MAX_Q15);
#endif
    }

    /* Condicion de fin de arranque:
       - con VREG: el ADC alcanzo la banda (>= VREG_BAND_LO = 1.18V), objetivo logrado.
       - siempre: ss_scale llego a la LEY MAXIMA (0.95), no puede subir mas.          */
    bool reached_target = false;
#if (FEEDBACK_ENABLE && VREG_ENABLE)
    if (fb_filt >= VREG_BAND_LO) reached_target = true;   // alcanzo ~1.2V
#endif

    if (ss_scale < AMP_MAX_Q15 && !reached_target) {
      ss_scale += inc;                                    // sigue subiendo (buscando)
      if (ss_scale >= AMP_MAX_Q15) ss_scale = AMP_MAX_Q15;
    } else {
      ss_done = true;                                     // arranque terminado
      ss_scale = (ss_scale > AMP_MAX_Q15) ? AMP_MAX_Q15 : ss_scale;  // respeta ley max

      /* ====================================================================
         REPORTE CUANTITATIVO DE FIN DE ARRANQUE (datos para diagnostico)
         ==================================================================== */
      int    amp_pct  = Q15_TO_PCT(ss_scale);
      bool   en_tope  = (ss_scale >= AMP_MAX_Q15);
      Serial.println();
      Serial.println("=================== FIN DE ARRANQUE ===================");
      Serial.printf ("  amplitud final : %d / %d  (%d%% de ley maxima)\n",
                     (int)ss_scale, AMP_MAX_Q15, amp_pct);
#if FEEDBACK_ENABLE
      Serial.printf ("  ADC feedback   : %d cuentas  = %.3f V pin  = %.1f VAC salida\n",
                     (int)fb_filt, ADC_TO_V(fb_filt), ADC_TO_VAC(fb_filt));
      Serial.printf ("  objetivo       : %d cuentas  = %.3f V pin  = %.1f VAC (120V ideal)\n",
                     FB_SETPOINT, ADC_TO_V(FB_SETPOINT), ADC_TO_VAC(FB_SETPOINT));
      Serial.printf ("  banda regulada : %d..%d cuentas (%.1f..%.1f VAC)\n",
                     VREG_BAND_LO, VREG_BAND_HI, ADC_TO_VAC(VREG_BAND_LO), ADC_TO_VAC(VREG_BAND_HI));
      Serial.printf ("  error actual   : %d cuentas (%.1f VAC respecto al objetivo)\n",
                     FB_SETPOINT - (int)fb_filt, ADC_TO_VAC(FB_SETPOINT) - ADC_TO_VAC(fb_filt));
      Serial.printf ("  max fb en rampa: %d cuentas (%.1f VAC)\n",
                     (int)fb_max_seen, ADC_TO_VAC(fb_max_seen));
#endif

#if VREG_ENABLE
      /* Veredicto del arranque: ¿alcanzo el objetivo, o se quedo en el tope? */
      if (en_tope && fb_filt < VREG_BAND_LO) {
        Serial.println("  VEREDICTO      : *** TOPE *** llego a 95% (LEY MAXIMA) y NO");
        Serial.printf ("                   alcanza 1.2V. Faltan %.1f VAC. Causa probable:\n",
                       ADC_TO_VAC(FB_SETPOINT) - ADC_TO_VAC(fb_filt));
        Serial.println("                   carga excesiva, bus DC bajo, o relacion de");
        Serial.println("                   transformador insuficiente. Entrega lo maximo posible.");
      } else if (fb_filt >= VREG_BAND_LO && fb_filt <= VREG_BAND_HI) {
        Serial.printf ("  VEREDICTO      : OBJETIVO ALCANZADO a %d%% de amplitud. En banda.\n", amp_pct);
        Serial.printf ("                   Margen a ley maxima: %d%% disponible para regular.\n",
                       100 - amp_pct);
      } else if (fb_filt < FB_NULL_TH) {
        Serial.println("  VEREDICTO      : SIN SENSADO (fb~0). No se puede regular.");
      } else {
        Serial.printf ("  VEREDICTO      : en transicion (%d%% amp). El lazo afinara a 1.2V.\n", amp_pct);
      }
      Serial.println("======================================================");
      Serial.println(">>> LAZO CERRADO toma el control para mantener 120VAC <<<");
#else
      Serial.println("  modo           : amplitud FIJA en ley maxima (sin lazo)");
      Serial.println("======================================================");
#endif

      /* --- DIAGNOSTICO / VERIFICACION OPERATIVA POST-ARRANQUE --- */
#if FEEDBACK_ENABLE
      if (fb_max_seen < FB_NULL_TH) {
        Serial.println(">>> FEEDBACK NULO: el sensado fue ~0 en toda la rampa.");
        Serial.println("    Revisa: conexion del sensado, salida del puente,");
        Serial.println("    transformador, divisor. (No se detecto tension.)");
      }
#if VREG_ENABLE
      if (fb_max_seen < FB_NULL_TH) {
        apagadoSeguridad("FEEDBACK NULO (sin sensado) - lazo no puede regular", fb_filt);
      }
#else
      if (fb_filt < FB_MIN_OK) {
        apagadoSeguridad("SIN VOLTAJE VALIDO tras la rampa", fb_filt);
      }
#endif
#endif
    }
    delay(10);
    return;                                              // durante el arranque, 10ms/paso
  }
#endif

  /* ============================================================================
     LAZO CERRADO DE REGULACION DE TENSION (control INCREMENTAL, tras el arranque)
     ============================================================================
     Ajusta ss_scale (la amplitud) para mantener fb_filt en la banda de 120VAC.
     - fb < banda (1.18V) -> sube amplitud un paso (VREG_STEP).
     - fb > banda (1.22V) -> baja amplitud un paso.
     - dentro de la banda (1.18-1.22V) -> no ajusta (regulado, no persigue el ruido).
     - LEY MAXIMA: ss_scale siempre limitado a [0, AMP_MAX_Q15]. Si toca el techo
       y aun falta tension, no puede mas (carga excesiva/bus bajo) -> reporta TOPE.
     - lazo LENTO (cada VREG_MS) para estabilidad sobre el ADC ruidoso.            */
#if (FEEDBACK_ENABLE && VREG_ENABLE)
  static uint32_t last_vreg = 0;
  if (!critical_shutdown && (millis() - last_vreg >= VREG_MS)) {
    last_vreg = millis();
    /* CONTROL INCREMENTAL: sube/baja un paso fijo segun la banda de tolerancia.
       Dentro de la banda (1.18-1.22V) no toca -> regulado, sin oscilar.          */
    if (fb_filt < VREG_BAND_LO) {
      ss_scale += VREG_STEP;                              // falta tension -> sube
      if (ss_scale > AMP_MAX_Q15) ss_scale = AMP_MAX_Q15; // LEY MAXIMA (techo)
    } else if (fb_filt > VREG_BAND_HI) {
      ss_scale -= VREG_STEP;                              // sobra tension -> baja
      if (ss_scale < 0) ss_scale = 0;                     // piso
    }
    /* dentro de la banda: no se modifica ss_scale (regulado). */

    /* Reporte periodico del lazo (cada ~1s) con datos cuantitativos para diagnostico. */
    static uint32_t last_rep = 0;
    if (millis() - last_rep > 1000) {
      last_rep = millis();
      int amp_pct = Q15_TO_PCT(ss_scale);
      const char* estado = (fb_filt < VREG_BAND_LO) ? "SUBIENDO" :
                           (fb_filt > VREG_BAND_HI) ? "BAJANDO"  : "REGULADO";
      Serial.printf("[lazo] %s | salida=%.1f VAC (obj 120.0) | err=%+.1f VAC | amp=%d%% (%d)%s\n",
                    estado, ADC_TO_VAC(fb_filt),
                    ADC_TO_VAC(fb_filt) - ADC_TO_VAC(FB_SETPOINT),
                    amp_pct, (int)ss_scale,
                    (ss_scale >= AMP_MAX_Q15) ? " [TOPE: carga excesiva/bus bajo]" : "");
    }
  }
#endif

  /* Aqui ira el PLL en el futuro: leer fase de la red, comparar, ajustar
     phase_increment. (El NCO ya esta listo; falta el lazo y el sensado de red.) */
  // static float f = 60.0f;
  // f += 0.01f; if (f > 60.5f) f = 59.5f;
  // phase_increment = PHASE_INC(f);

#if FEEDBACK_ENABLE
  delay(FB_SAMPLE_MS);
#else
  delay(1000);
#endif
}
