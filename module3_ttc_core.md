# TG360 — Módulo 3: Núcleo de Cálculo TTC Multicapa

**Versión: 1.0**

Consume objetivos validados del Módulo 2, calcula el Tiempo de Impacto
(TTC) corregido en 3 capas deterministas, clasifica el resultado en una
zona de riesgo, y publica el evento de decisión ordenado por urgencia
hacia el Módulo 4.

## Modelo matemático (resumen; fórmulas completas en Doxygen/LaTeX dentro del `.hpp`)

```
TTC_raw = X / (V_camion − V_objeto)                    (Capa 1 base)
TTC_L1  = TTC_raw × {0.7, 1.3, 1.0}  según a_rel        (tendencia de aceleración)
α_total = clamp(α_clima · β_luz · γ_clasificación, min, max)   (Capa 3, saturada)
TTC_L3  = TTC_L1 × α_total
TTC_final < 0.5s  →  Impacto Inevitable (seguridad pasiva, sin histéresis)
```

La Capa 2 (zonificación) escala los umbrales rojo/amarillo por velocidad
del tractor y, además, por pendiente de la carretera en bajada
pronunciada (expande solo el umbral rojo, para forzar una clasificación
de riesgo más temprana donde el tiempo de frenado neumático es mayor).

## Histéresis de zona (anti-parpadeo)

Para **subir** de zona basta tocar el umbral una vez (la seguridad nunca
se retrasa). Para **bajar**, se exige o bien superar el umbral por un
margen de seguridad (`zone_downgrade_margin_seconds`), o bien mantenerse
estable durante varios ciclos consecutivos
(`zone_downgrade_stable_frames_required`) — lo que ocurra primero.

## Decisiones de ingeniería documentadas explícitamente en el código

- **`system_clock`, no `steady_clock`**, para la validación de latencia
  (mejora #4): `steady_clock` no tiene época real, no es comparable contra
  un timestamp PTP. Ver `enable_latency_validation` para desactivarlo en
  bancos de prueba.
- **Bitmask lock-free real** para `EnvironmentalTelemetry` (mejora #3):
  verificado con `static_assert(std::atomic<std::uint8_t>::is_always_lock_free)`,
  en vez de asumir que un `std::atomic` de un struct de 2 bools es
  lock-free en toda arquitectura.
- **Ordenamiento por TTC ascendente antes de publicar** (mejora #6): si el
  bus de salida se satura, los descartes son siempre los de MENOR
  urgencia, nunca las amenazas de Zona Roja.

## Archivos

- [`tg360_module3_ttc_core.hpp`](../src/module3_ttc_core/tg360_module3_ttc_core.hpp) / `.cpp`

## Dependencias de telemetría continua

`HostSpeedTelemetry`, `EnvironmentalTelemetry`, `RoadGradeTelemetry` (ver
`src/common/tg360_bus_types.hpp`) y una `TargetClassificationSource`
inyectada (fusión con cámara, fuera de alcance de este módulo — se provee
`DefaultConservativeClassificationSource` como respaldo fail-safe que
asume la clase más vulnerable ante ausencia de dato).
