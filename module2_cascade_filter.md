# TG360 — Módulo 2: Filtrado en Cascada Híbrido Temporal-Geométrico

**Versión: 1.0**

Consume tramas `RadarFrame` del Módulo 1 (Ingestión UDP) y entrega únicamente
objetos confirmados como amenaza real al Módulo 3 (TTC / Actuación), mediante
una cascada de dos pasos deterministas descrita en el Documento Técnico 2.

## Flujo de datos

```mermaid
flowchart TD
    A[RadarFrame desde Módulo 1] --> B[Precálculo vectorizable de distancias radiales]
    B --> C{Paso 1: Filtro Cinemático Vertical}
    C -->|"|a_vertical| > límite"| D[Descartado: infraestructura elevada]
    D --> D1["Log forense: ¿fue una 'frenada fantasma' evitada?"]
    C -->|Pasa| E["Filtro Alfa-Beta (suaviza velocidad/aceleración)"]
    E --> F{Paso 2: Persistencia Temporal}
    F --> G["Gating elíptico dinámico (crece con el rango)"]
    G -->|Dentro de la elipse| H["P += incremento (saturado)"]
    G -->|Fuera de la elipse| I["P -= penalización (relajada si hay lluvia)"]
    H --> J{"P <= purge_threshold?"}
    I --> J
    J -->|Sí| K[Track purgado]
    J -->|No| L{"Histéresis: activo?"}
    L -->|"P > activation_threshold"| M[Confirmado ACTIVO]
    L -->|"activo y P >= deactivation_threshold"| M
    M --> N[ValidatedTarget emitido al Módulo 3]
    L -->|No| O[Aún no confirmado, sin emitir]
```

## Ciclo por trama (ASCII, vista de "caja negra")

```
 Bus_RadarFrame_Queue (Módulo 1)
            |
            v
 +----------------------------+
 |  process_single_frame()    |
 |                            |
 |  1. compute_radial_        |   <- kernel vectorizable (SIMD),
 |     distances_batch()      |      sin ramas, __restrict
 |                            |
 |  2. Por cada objetivo:     |
 |     find_or_create_track --+--> pool lleno? --> evict low-priority
 |     apply_vertical_filter  |                     (mejora #6)
 |     apply_persistence      |
 |     emit_validated_target  |
 |                            |
 |  3. penalize_and_purge_    |   <- corre SIEMPRE al final del ciclo,
 |     stale_tracks()         |      incluso si la trama viene vacía
 +----------------------------+
            |
            v
 Bus_ValidatedTargets_Queue (Módulo 3)
```

## Mejoras incorporadas sobre la versión base del Documento 2

1. **Compensación de cabeceo (pitch)** — corrección lineal opcional
   (`pitch_compensation_gain`) sobre la estimación de velocidad vertical,
   proporcional a la aceleración longitudinal del chasis y al rango del
   objeto. Modelo de calibración empírica, no una simulación multi-cuerpo.
2. **Gating elíptico dinámico** — el semieje longitudinal de aceptación
   espacial crece con la distancia radial (`neighbor_longitudinal_growth_per_meter`);
   el semieje lateral permanece fijo y más estricto.
3. **Kernel vectorizable de distancias radiales** — aislado en un bucle sin
   ramas con punteros `__restrict`; verificado en ensamblador que el
   compilador emite instrucciones SSE (`mulps`/`addps`/`sqrtps`) e incluso
   AVX2 (`vmulps`/`vsqrtps`) según flags de compilación. El resto del
   tracker permanece secuencial por diseño (ver nota en el código fuente).
4. **Saturación explícita (`std::clamp`)** del acumulador de persistencia,
   con límites configurables (`persistence_score_min/max`).
5. **Filtro Alfa-Beta por slot** — suaviza velocidad y aceleración relativas
   antes de emitirlas al Módulo 3.
6. **Purga inteligente por prioridad** — si el pool estático (128 slots) se
   satura, se desaloja el track activo de menor `persistence_score` para
   cederle el slot a la detección entrante.
7. **Monitoreo forense de "frenadas fantasma"** — contador
   `phantom_braking_events_prevented`, incrementado cuando el filtro
   vertical rechaza un eco de alta confianza a velocidad de carretera.
8. **Histéresis de confirmación** — evita parpadeo en el bus de salida
   cuando el puntaje oscila cerca del umbral de activación.
9. **Alivio de penalización por clima adverso** — bajo lluvia/niebla
   (`EnvironmentalNoiseTelemetry`), la penalización por pérdida de frame se
   multiplica por `rain_penalty_relief_factor` (< 1.0).
10. Este documento.

## Correcciones de bugs preexistentes encontradas durante esta iteración

Durante la implementación de las mejoras anteriores se encontraron y
corrigieron dos problemas en la lógica original que impedían que la cascada
funcionara según lo especificado en el Documento 2:

- **Purga inmediata de todo track nuevo:** la comprobación de purga
  (`P <= purge_threshold`) se aplicaba también a tracks que apenas iniciaban
  su acumulador (P=1,2,3…), purgándolos antes de que pudieran acumular
  persistencia alguna. Se corrigió para que la purga por degradación sólo
  aplique tras al menos una observación previa real.
- **Semilla artificial en el filtro vertical:** la velocidad vertical previa
  se sembraba en `0.0f` en la primera observación en lugar del valor real
  estimado, generando un salto ficticio (y un rechazo espurio) en la segunda
  trama de cada track nuevo.

## Nota de honestidad de ingeniería sobre "vectorización SIMD"

El bucle de *tracking* en sí (búsqueda/creación de slots, decisiones de
activación/purga) es secuencial y depende de datos: **no** se vectorizó, ni
podría hacerlo sin rediseñar la estructura de datos por completo. Lo que sí
se vectoriza, y se verificó directamente en el ensamblador generado (no sólo
se afirma), es el cálculo aritmético de distancias radiales, aislado en su
propio kernel sin ramas.
