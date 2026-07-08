# TG360 — Módulo 6: Telemetría Ambiental (Clima y Luminosidad)

**Versión: 1.0**

Módulo de refuerzo, no derivado de los Documentos Técnicos 1-3. Cierra una
dependencia que el Módulo 3 dejaba declarada pero sin fuente concreta: la
Capa 3 de atenuación del núcleo TTC exige coeficientes de clima (α) y luz
(β), leídos desde `EnvironmentalTelemetry`, pero ningún documento original
especificaba qué los produce. Este módulo consume lecturas crudas de
sensores de lluvia/niebla y luz ambiental, aplica histéresis independiente
por canal, y escribe el resultado en el mismo `EnvironmentalTelemetry` que
ya consumen los Módulos 2 y 3.

## Histéresis independiente por canal

- **Lluvia/niebla**: se activa por precipitación O visibilidad reducida
  (cualquiera de los dos criterios); se desactiva solo cuando AMBOS
  vuelven a la normalidad. Sesga el sistema hacia mantener el factor de
  protección más tiempo del estrictamente necesario.
- **Luminosidad nocturna**: histéresis simple sobre un único umbral de
  lux, con banda de activación/desactivación separada.

## Mejoras aplicadas por criterio propio

No hubo una lista de mejoras específica para este módulo — se dejó a
criterio propio. Antes de tocar nada, se verificó empíricamente que la
histéresis original ya funcionaba correctamente (sin ese paso, no
hubiera hecho falta ningún cambio). Los dos hallazgos reales:

1. **Fail-safe ante NaN/Inf**: se confirmó (con una prueba real, no una
   suposición) que un sensor fallado devolviendo NaN dejaba el estado
   congelado en silencio, sesgado hacia "todo normal" — la dirección
   incorrecta para un sistema de seguridad. Ahora cada canal se valida de
   forma independiente y, ante un fallo, fuerza la condición más
   cautelosa, contabilizada en salud.
2. **Saneamiento de configuración invertida**: si alguien configurara los
   umbrales de histéresis al revés, el constructor lo detecta y corrige
   automáticamente hacia el lado seguro (colapsando el margen a cero en
   vez de asumir un margen arbitrario), y lo registra en
   `config_corrections_applied`.

## Archivos

- [`tg360_module6_environmental_telemetry.hpp`](../src/module6_environmental/tg360_module6_environmental_telemetry.hpp) / `.cpp`
