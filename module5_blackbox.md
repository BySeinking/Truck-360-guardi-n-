# TG360 — Módulo 5: Caja Negra y Telemetría RLE

**Versión: 1.0**

Mantiene un buffer de anillo de telemetría (5.0s pre-evento / 100
muestras a 20 Hz), completa la ventana post-evento (2.0s / 40 muestras) al
recibir un disparo, codifica el registro mediante RLE por variable
temporal, y lo despacha hacia almacenamiento no volátil y hacia el enlace
de telemetría (MQTT QoS1 / LTE).

## Codec RLE con tolerancia de ruido (D-RLE)

Los 5 campos flotantes sujetos a jitter de sensor (posición/velocidad del
objetivo) usan un umbral de ruido configurable
(`BlackBoxConfig::rle_noise_threshold`): una muestra continúa la racha
actual si su diferencia con el valor "ancla" es menor o igual al umbral.

**Nota de honestidad forense** (documentada también en el `.hpp`): esto es
deliberadamente *con pérdida* dentro del umbral configurado — no es
lossless. Para que sea defendible en un peritaje legal, el umbral
efectivamente usado en cada bloque se registra en
`BlackBoxHeader::rle_quantization_threshold_m`, auditable por cualquier
revisor.

## Integridad y persistencia

- **CRC-32** (IEEE 802.3, implementado desde cero) sobre el contenido real
  del bloque, calculado después de conocer si hubo truncamiento.
- **Truncamiento con early-exit**: si el bloque no cabe en el buffer, se
  detiene la codificación de inmediato, se marca `payload_truncated`, y se
  conserva el bloque parcial (en vez de descartar todo el registro, como
  hacía la versión anterior).
- **Firma HSM** (`HardwareSecurityModuleInterface`): fail-open deliberado
  — si el HSM falla, el registro se guarda igual, marcado
  `signed_successfully=false`, en vez de perderse por completo.
- **Dying gasp en dos fases**: Fase 1 escribe el buffer pre-evento de
  inmediato al recibir el disparo (antes de esperar los 2.0s
  post-evento); Fase 2 escribe el registro completo, vinculado por
  `event_id`.
- **Cola de reintento de uplink** (capacidad 3, FIFO) y **fragmentación**
  opcional para enlaces de MTU estricto (satelital, flotas).

## BIST (Built-In Self-Test)

Compilado solo bajo `TG360_ENABLE_BLACKBOX_BIST`. **Límite honesto**: mide
cuánto tarda en *retornar* cada llamada a las interfaces de
almacenamiento/uplink — no puede detectar un cuelgue permanente desde un
único hilo síncrono sin bloquearse él mismo (eso requeriría un watchdog
asíncrono real).

## Hallazgo abierto (no resuelto en esta versión)

`GpsTelemetry` (`std::atomic<GpsFixSample>`, 16 bytes) **no** es
`is_always_lock_free` en x86-64 — requiere `-latomic`. Es la misma clase
de problema que se corrigió para `EnvironmentalTelemetry` en el Módulo 3,
pero no se tocó aquí por no haber sido solicitado explícitamente.

## Archivos

- [`tg360_module5_blackbox.hpp`](../src/module5_blackbox/tg360_module5_blackbox.hpp) / `.cpp`
