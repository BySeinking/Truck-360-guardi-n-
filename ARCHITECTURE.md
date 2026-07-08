# Arquitectura de TG360 (Truck 360 Guardian)

Sistema de mitigación de colisiones (CMS) de alta fidelidad para logística
pesada, diseñado para Jetson Orin / TDA4VM sobre Linux PREEMPT_RT.
C++17 restringido, cero asignación dinámica en rutas de tiempo real, sin
dependencias de terceros.

## Vista general del pipeline

```mermaid
flowchart LR
    subgraph HW["Hardware / Sensores"]
        RADAR[Radar UDP/Ethernet]
        SPEED[Velocidad del chasis]
        ACCEL[Acel. longitudinal]
        GRADE[Pendiente de carretera]
        RAIN[Sensor lluvia/niebla]
        LIGHT[Sensor de luz ambiental]
        BTN[Botón de anulación manual]
        GPSHW[GPS]
    end

    RADAR -->|UDP| M1[Módulo 1<br/>Ingestión]
    M1 -->|RadarFrameBus| M2[Módulo 2<br/>Filtrado en Cascada]
    M2 -->|ValidatedTargetBus| M3[Módulo 3<br/>Núcleo TTC Multicapa]
    M3 -->|DecisionZoneBus| M4[Módulo 4<br/>Máquina de Actuación]
    M4 -->|BlackBoxTriggerBus| M5[Módulo 5<br/>Caja Negra]

    M6[Módulo 6<br/>Telemetría Ambiental] -->|EnvironmentalTelemetry| M2
    M6 -->|EnvironmentalTelemetry| M3
    RAIN --> M6
    LIGHT --> M6

    SPEED -.->|HostSpeedTelemetry| M2
    SPEED -.-> M3
    SPEED -.-> M4
    SPEED -.-> M5
    ACCEL -.->|HostLongitudinalAccelTelemetry| M2
    GRADE -.->|RoadGradeTelemetry| M3
    BTN -.->|OverrideButtonTelemetry| M4
    GPSHW -.->|GpsTelemetry| M5

    M4 --> ACT[Actuadores físicos<br/>HMI / Frenos / ESP]
    M5 --> FLASH[(Flash no volátil)]
    M5 --> UPLINK[Enlace MQTT/LTE]
    M5 --> HSM[HSM / firma criptográfica]
```

Líneas sólidas = colas de eventos SPSC (`LockFreeSPSCQueue`, orden
garantizado, se descartan si el consumidor no drena a tiempo). Líneas
punteadas = telemetría de estado continuo (`AtomicLatestSample`, sin cola,
solo interesa el valor más reciente).

## Los 6 módulos

| # | Módulo | Responsabilidad | Entrada | Salida |
|---|--------|------------------|---------|--------|
| 1 | [Ingestión UDP](../src/module1_ingestion/) | Recibe tramas de radar por Ethernet, valida estructura, detecta pérdida de paquetes por secuencia | Socket UDP | `RadarFrameBus` |
| 2 | [Filtrado en Cascada](../src/module2_cascade_filter/) | Descarta falsos positivos de infraestructura elevada (Paso 1) y exige persistencia temporal (Paso 2) | `RadarFrameBus` | `ValidatedTargetBus` |
| 3 | [Núcleo TTC Multicapa](../src/module3_ttc_core/) | Calcula Tiempo de Impacto corregido en 3 capas y clasifica zona de riesgo | `ValidatedTargetBus` | `DecisionZoneBus` |
| 4 | [Máquina de Actuación](../src/module4_actuation/) | Gobierna HMI, precarga hidráulica, frenado autónomo y anulación manual | `DecisionZoneBus` | Actuadores + `BlackBoxTriggerBus` |
| 5 | [Caja Negra](../src/module5_blackbox/) | Codifica RLE, firma y despacha el registro forense de cada evento | `BlackBoxTriggerBus` | Flash + Uplink |
| 6 | [Telemetría Ambiental](../src/module6_environmental/) | Produce `EnvironmentalTelemetry` (clima/luz) con histéresis, para las Capas 2-3 del núcleo TTC | Sensores de lluvia/luz | `EnvironmentalTelemetry` |

Los tipos compartidos entre todos los módulos (colas, telemetría continua,
enums de zona/activación) viven en
[`src/common/tg360_bus_types.hpp`](../src/common/tg360_bus_types.hpp). Es
el único archivo que todos los módulos incluyen; cualquier cambio ahí
afecta potencialmente a los 6 módulos.

## Máquina de estados del Módulo 4 (referencia rápida)

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> YellowAlert: zona Amarilla
    Idle --> RedEmergency: zona Roja
    Idle --> ManualOverrideDisengaged: botón sostenido >= 3.0s
    Idle --> FaultDegraded: watchdog / telemetría inválida

    YellowAlert --> RedEmergency: zona Roja
    YellowAlert --> Idle: TTC > 5.0s (rampa 2.0s)
    YellowAlert --> ManualOverrideDisengaged: botón sostenido >= 3.0s
    YellowAlert --> PassiveSafetyActivated: TTC < 0.5s

    RedEmergency --> YellowAlert: dwell mínimo + TTC > 3.0s (o escape TTC alto)
    RedEmergency --> ParkBrakeLocked: V_host converge a 0
    RedEmergency --> PassiveSafetyActivated: TTC < 0.5s

    ManualOverrideDisengaged --> RedEmergency: Anti-Panic Abort
    ManualOverrideDisengaged --> YellowAlert: Anti-Panic Abort

    ParkBrakeLocked --> Idle: reset_to_idle() externo [enclavado]
    PassiveSafetyActivated --> Idle: reset_to_idle() externo [enclavado]
    FaultDegraded --> Idle: reset_to_idle() externo [enclavado]
```

Diagrama completo con notas en
[`tg360_module4_actuation_state_machine.hpp`](../src/module4_actuation/tg360_module4_actuation_state_machine.hpp).

## Decisiones de diseño transversales

- **Cero asignación dinámica**: todos los pools (tracks, amenazas,
  histéresis de zona, cola de reintento de uplink) son `std::array` de
  tamaño fijo, preasignados. Cuando un pool se satura, cada módulo aplica
  una política explícita de desalojo por prioridad (menor severidad
  cinemática primero) en vez de descartar silenciosamente la amenaza
  nueva.
- **Lock-free real, no solo nominal**: `AtomicLatestSample<T>` exige
  `std::is_trivially_copyable_v<T>`, pero eso NO garantiza que
  `std::atomic<T>` sea lock-free en toda arquitectura para T > 1 byte. El
  caso concreto (`EnvironmentalTelemetry`) se resolvió empaquetando el
  estado en un `std::atomic<std::uint8_t>` con bitmask, verificado con
  `static_assert(std::atomic<std::uint8_t>::is_always_lock_free)`. Ver
  nota equivalente pendiente para `GpsTelemetry`
  (`std::atomic<GpsFixSample>`, 16 bytes) documentada como hallazgo
  abierto en el Módulo 5 — en x86-64 requiere `-latomic` y no es
  `is_always_lock_free`.
- **Histéresis en cascada**: los Módulos 2, 3 y 4 aplican histéresis en
  capas sucesivas del mismo pipeline (persistencia temporal → zona TTC →
  estado de actuación). Es intencional: cada capa protege contra un tipo
  distinto de oscilación (ruido de tracking, frontera de zona TTC,
  chattering de válvulas de freno).
- **Fail-safe conservador ante telemetría inválida**: NaN/Inf en cualquier
  sensor de estado continuo (velocidad, clima, luz) fuerza la
  interpretación MÁS cautelosa disponible en ese módulo, nunca la más
  permisiva, y siempre se cuenta en un contador de salud dedicado.

## Limitaciones conocidas y honestas

Documentadas explícitamente en el código (buscar `NOTA DE HONESTIDAD` o
`NOTA DE INGENIERIA`) en vez de ocultarse:

- El BIST del Módulo 5 puede medir latencia de retorno de una llamada,
  pero no puede detectar un cuelgue permanente desde un único hilo
  síncrono (requeriría un modelo asíncrono con watchdog de hardware).
- El watchdog de tiempo real del Módulo 4 usa `std::chrono::steady_clock`
  interno; si el propio proceso completo se suspende (no solo el hilo de
  este módulo), ningún watchdog puramente interno puede detectarlo — hace
  falta un watchdog de hardware externo para ese caso.
- La validación de latencia del Módulo 3 asume que `timestamp_ns` es
  comparable con la época de `std::chrono::system_clock` (Unix epoch). Si
  el Módulo 1 opera en `simulation_mode` (que sella el timestamp con
  `steady_clock`, de época no comparable), la validación de latencia debe
  desactivarse explícitamente (`enable_latency_validation = false`).

## Cómo se probó

Cada módulo se verificó con pruebas funcionales reales (no solo
compilación) durante su desarrollo — ver el histórico de commits y los
comentarios `// Mejora #N` que documentan qué caso concreto se corrigió.
La integración de los 6 módulos entre sí se verifica en
[`tests/test_full_integration.cpp`](../tests/test_full_integration.cpp),
que conecta los 6 módulos con sus buses reales, inyecta una trama de
radar sintética, y confirma que el evento fluye correctamente de extremo
a extremo hasta activar el frenado autónomo y disparar el registro
forense.
