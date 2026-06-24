# Bitácora — Sesión 2026-06-23 — Regulación de tensión y diagnóstico avanzado

> **Resumen del trabajo de la sesión, para publicar en GitHub.** Esta jornada llevó el
> inversor SPWM de un generador en lazo abierto a un **inversor regulado de lazo
> cerrado** con monitoreo, protección y reporte de diagnóstico cuantitativo. Parte de
> la guía abierta para la transición energética.

**Plataforma:** ESP32 clásico, MCPWM legacy, arquitectura de un solo reloj.
**Archivo principal:** `inversor_acumulador_fase.ino`
**Método:** *medir antes de creer* — cada cambio validado en analizador lógico y serial.

---

## Qué se logró hoy (en una frase)

El inversor pasó de "generar una onda a ciegas" a **regular activamente su salida a
120 VAC**, vigilarse, protegerse, y reportar su estado con datos cuantitativos —
acercándose a un sistema con criterio de operación real.

---

## Cronología de la sesión

### 1. Motor de fase → Acumulador de fase (DDS/NCO)
Se migró el motor de fase de índice entero a un **acumulador de fase de 32 bits + tabla
de seno** (patrón DDS/NCO). Resolvió la imprecisión de frecuencia (truncamiento que
daba ~60.06 Hz) y dejó la frecuencia en **60.000001 Hz**, validada midiendo el período
de rama (16.66 ms). La variable `phase_increment` queda como **gancho para un futuro
PLL** (resolución 4.66 µHz/paso). Documentado en `MEJORA_ACUMULADOR_FASE.md`.

### 2. Interruptores de depuración por módulo
Se agregaron banderas 1/0 para aislar cada función en pruebas:
- `MIN_PULSE_ENABLE` — supresión de pulso mínimo.
- `SOFTSTART_ENABLE` — arranque suave de amplitud.
- `FEEDBACK_ENABLE` — monitor/protección de tensión.
- `VREG_ENABLE` — lazo cerrado de regulación.

### 3. Soft-start con rampa configurable
Arranque suave de amplitud con tiempo configurable (`SOFTSTART_SEC`), escala en punto
fijo Q15 (sin float en la ISR), rampa en el `loop()`. Evita el golpe de corriente
inicial (inrush).

### 4. Monitor de tensión + protección (feedback)
Cambio de enfoque clave: el feedback **NO controla la amplitud**, la **monitorea y
protege**. Lee el sensado de salida por ADC1 (GPIO34), filtro IIR de orden 1 en punto
fijo, muestreo lento fuera de la ISR. Umbrales de protección con apagado crítico por
sobre-tensión. Documentado en `BITACORA_MODULO_FEEDBACK_PROTECCION.md`.

### 5. LEY MÁXIMA y apagado por seguridad
- **LEY MÁXIMA inviolable:** la amplitud nunca supera 0.95 (`AMP_MAX_Q15`), regla de
  vida o muerte de los MOSFETs. Clamp duro.
- **Apagado por seguridad** (`apagadoSeguridad()`): `mcpwm_stop` + fault + apaga brazos
  lentos + `critical_shutdown` + **LED de la placa (GPIO2) parpadeante**. Requiere
  reinicio. Se dispara por sobre-tensión (>135 VAC) o por falla operativa.
- **Ventana de gracia:** durante la rampa, feedback bajo es normal; solo al terminar,
  si no hay voltaje válido, apaga. Resuelve el problema "huevo y gallina" del feedback.

### 6. Diagnóstico inteligente del feedback
Al terminar la rampa, el sistema distingue causas:
- **FEEDBACK NULO** (fb ~0 en toda la rampa) → falla de sensado/transformador/divisor.
- **Bajo voltaje** → el lazo intentará compensar.
- **En rango** → operación normal.

### 7. Lazo cerrado de regulación de tensión (control incremental)
El cambio mayor de la sesión. El inversor ahora **regula su salida a 120 VAC (1.2 V en
el ADC)**:
- **Arranque:** la rampa sube la amplitud **buscando** 1.2 V; se detiene al alcanzarla
  (sea 70%, 78%, 80%...), no sube a 0.95 por defecto.
- **Operación:** control incremental con banda de tolerancia (118–122 VAC). Si la
  tensión cae (carga), sube la amplitud un paso; si sube, baja; dentro de la banda, no
  toca. Siempre dentro de la LEY MÁXIMA.
- **Saturación:** si necesitara más de 0.95 para 1.2 V, se queda en 0.95 y reporta
  **TOPE** (carga excesiva / bus bajo), sin violar la ley máxima.

### 8. Reporte serial cuantitativo (para diagnóstico)
Se enriqueció el serial con datos en unidades reales:
- **Reporte de rampa:** uno por segundo (el nº de reportes = duración en segundos),
  con amplitud y ADC capturado en cada punto.
- **Reporte de fin de arranque:** amplitud final, ADC en cuentas / voltios / VAC,
  objetivo, error, margen disponible, y un **VEREDICTO** interpretado (objetivo
  alcanzado / TOPE / sin sensado / en transición) con causa probable.
- **Reporte del lazo (continuo):** estado (SUBIENDO/BAJANDO/REGULADO), salida en VAC,
  error en VAC, amplitud en %.

---

## Problemas resueltos en la sesión (medir antes de creer)

| Síntoma | Causa real | Solución |
|---|---|---|
| Serial no imprimía nada (pero PWM corría) | `delay(500)` muy corto: el reporte salía antes de que el USB-serial re-enumerara | Subir a `delay(2000)`. Aislado con un test serial mínimo. |
| PWM seguía operando sin feedback | Diseño previo: feedback controlaba amplitud (se quedaba en 0) | Rediseño: soft-start manda, feedback monitorea/protege |
| El reporte siempre mostraba 4 hitos | Hitos fijos de 25% (no dependían del tiempo) | Reporte por segundo (nº de reportes = segundos de rampa) |
| Error de compilación "expected '}' before else" | `} else {` duplicado al reescribir el bloque | Eliminar el else duplicado |

**Lección transversal:** dos "fallos" resultaron ser artefactos de observación, no bugs
— el serial "mudo" (era timing del arranque) y el "PWM que no paraba" (era el diseño
correcto previo). Medir bien importa tanto como el código.

---

## Estado validado al cierre

- Inversor monofásico SPWM, 60.000 Hz, lazo cerrado de regulación a 120 VAC.
- Arquitectura de un solo reloj (sin deslizamiento de fase).
- Protección de sobre-tensión y apagado por seguridad con LED, validados con evidencia
  triple (serial + analizador + LED).
- Reporte de diagnóstico cuantitativo en unidades reales.
- Interruptores de depuración por módulo.
- Probado sin sensor (FEEDBACK NULO → apagado correcto). Pendiente: validar con la
  cadena de sensado real conectada.

---

## Archivos de la sesión

**Código:**
- `inversor_acumulador_fase.ino` — inversor principal (versión de hoy, lazo cerrado).
- `inversor_DIAG_serial.ino` — versión con diagnóstico serial reforzado (herramienta).
- `test_serial_minimo.ino` — test de aislamiento del serial.

**Documentación generada hoy:**
- `MEJORA_ACUMULADOR_FASE.md` / `PHASE_ACCUMULATOR_UPGRADE.md` — el acumulador de fase.
- `BITACORA_MODULO_FEEDBACK_PROTECCION.md` — el módulo de monitor y protección.
- `REFERENCIA_FUNCIONES_INVERSOR.md` — referencia de todas las funciones del script.
- `ARQUITECTURA_GUIA_10_ANOS.md` — arquitectura de la guía como producto a 10 años.

---

## Configuración de la versión (las dos modalidades)

**Operación real (con regulación):**
```c
#define FEEDBACK_ENABLE  1   // monitor + protección
#define VREG_ENABLE      1   // lazo cerrado de regulación a 120 VAC
```

**Banco de pruebas de señal pura (sin sensado):**
```c
#define FEEDBACK_ENABLE  0   // sin monitor (no se apaga por falta de sensado)
```

---

## Próximos pasos

- Conectar la cadena de sensado real (120 VAC → 1.2 VDC) y validar la regulación.
- Calibrar el factor VAC del reporte contra un multímetro real.
- Sintonizar `VREG_STEP` y `VREG_MS` con hardware real (evitar oscilación).
- Avanzar a la etapa de potencia (gate driver UCC21520, MOSFETs) y validación a baja
  tensión.
- A futuro: lazo de tensión bajo carga, three-phase (acumuladores a 120°), PLL grid-tie.

---

*Bitácora de sesión. Guía abierta para la transición energética. La capacidad técnica,
documentada y reproducible con recursos modestos, es resiliente — como la mala hierba
que sale debajo del concreto.*
