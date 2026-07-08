// =============================================================================
// Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
// Tipos Compartidos del Bus Inter-Módulos
// Versión: 1.0 (unificada — consolida los tipos usados por los Módulos 1-6)
// Archivo: tg360_bus_types.hpp
//
// Contenido original, sin dependencias de terceros. Basado únicamente en las
// especificaciones matemáticas y estructurales del Documento Técnico 1.
// Autor / Propiedad: José Eduardo Beltrán Palacios — Todos los derechos reservados.
// =============================================================================
#pragma once

#include <cstdint>
#include <array>
#include <atomic>
#include <type_traits>

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Objeto detectado individual, tal como es proyectado directamente desde el
// payload binario recibido por Ethernet (cero copia, cero parseo algorítmico).
// -----------------------------------------------------------------------------
struct alignas(16) RadarTarget {
    std::uint32_t id;                 // Identificador único del objeto trackeado
    float distance_x;                 // Distancia longitudinal (m), adelante positivo
    float distance_y;                 // Distancia lateral (m), centro 0.0, izquierda +
    float relative_velocity;          // Velocidad relativa (m/s), aproximación negativa
    float relative_accel;             // Aceleración relativa (m/s^2)
    float confidence;                 // Confianza del tracking [0.0, 1.0]
};

// Límite máximo de objetos por trama, según especificación del paquete binario.
inline constexpr std::uint16_t kMaxRadarTargets = 64;

// -----------------------------------------------------------------------------
// Trama completa de radar correspondiente a un instante de muestreo,
// sincronizada mediante PTP (IEEE 1588v2) a nivel de hardware.
// -----------------------------------------------------------------------------
struct alignas(16) RadarFrame {
    std::uint64_t timestamp_ns;                          // Tiempo PTP de adquisición
    std::uint32_t sequence_id;                            // Contador correlativo de red
    std::uint16_t num_targets;                             // Objetos válidos en esta trama
    std::uint16_t sensor_id;                               // 0: Frontal, 1: Izq, 2: Der
    std::array<RadarTarget, kMaxRadarTargets> targets;     // Matriz estática, sin heap
};

// -----------------------------------------------------------------------------
// Cola de un solo productor / un solo consumidor, sin bloqueos, sin asignación
// dinámica. Es el único mecanismo permitido de intercambio entre módulos.
// -----------------------------------------------------------------------------
template <typename T, std::size_t Capacity>
class LockFreeSPSCQueue {
public:
    LockFreeSPSCQueue() = default;
    ~LockFreeSPSCQueue() = default;

    LockFreeSPSCQueue(const LockFreeSPSCQueue&) = delete;
    LockFreeSPSCQueue& operator=(const LockFreeSPSCQueue&) = delete;

    // Invocado exclusivamente por el hilo productor (Ingestión de Red).
    bool push(const T& item) {
        const auto current_tail = m_tail.load(std::memory_order_relaxed);
        const auto next_tail = (current_tail + 1) % Capacity;
        const auto current_head = m_head.load(std::memory_order_acquire);

        if (next_tail == current_head) {
            return false; // Buffer lleno: se descarta la trama para proteger el tiempo real
        }

        m_buffer[current_tail] = item;
        m_tail.store(next_tail, std::memory_order_release);
        return true;
    }

    // Invocado exclusivamente por el hilo consumidor (Módulo 2: Filtrado).
    bool pop(T& item) {
        const auto current_head = m_head.load(std::memory_order_relaxed);
        const auto current_tail = m_tail.load(std::memory_order_acquire);

        if (current_head == current_tail) {
            return false; // Buffer vacío
        }

        item = m_buffer[current_head];
        m_head.store((current_head + 1) % Capacity, std::memory_order_release);
        return true;
    }

    // Diagnóstico no invasivo (uso permitido desde cualquier hilo, solo lectura).
    std::size_t approximate_size() const {
        const auto h = m_head.load(std::memory_order_acquire);
        const auto t = m_tail.load(std::memory_order_acquire);
        return (t >= h) ? (t - h) : (Capacity - h + t);
    }

private:
    std::array<T, Capacity> m_buffer{};
    alignas(64) std::atomic<std::size_t> m_head{0};
    alignas(64) std::atomic<std::size_t> m_tail{0};
};

// Profundidad del bus entre Módulo 1 y Módulo 2. Se fija en fase de
// inicialización; suficiente para absorber ráfagas sin recurrir a heap.
inline constexpr std::size_t kRadarFrameBusCapacity = 32;

using RadarFrameBus = LockFreeSPSCQueue<RadarFrame, kRadarFrameBusCapacity>;

// -----------------------------------------------------------------------------
// Contenedor de "ultimo valor" sin bloqueos para telemetria continua del
// vehiculo (por ejemplo, velocidad del tractor). A diferencia de las colas
// SPSC anteriores -que transportan eventos discretos que deben conservarse
// en orden-, este primitivo modela una magnitud de estado que se sobrescribe
// permanentemente y de la cual solo interesa la lectura mas reciente. Sigue
// la misma filosofia de cero asignacion dinamica y cero bloqueos mediante
// std::atomic, pero es un patron distinto: un unico escritor, multiples
// lectores, sin cola ni perdida de eventos relevante.
// -----------------------------------------------------------------------------
template <typename T>
class AtomicLatestSample {
public:
    static_assert(std::is_trivially_copyable_v<T>,
                  "AtomicLatestSample requiere tipos trivialmente copiables");

    AtomicLatestSample() = default;
    explicit AtomicLatestSample(const T& initial_value) : m_value(initial_value) {}

    void write(const T& value) { m_value.store(value, std::memory_order_release); }
    T read() const { return m_value.load(std::memory_order_acquire); }

private:
    std::atomic<T> m_value{};
};

// Ultima velocidad absoluta conocida del vehiculo tractor, en m/s.
// Alimentada por el subsistema de telemetria del chasis (fuera del alcance
// de los Documentos 1-3); consumida por el Modulo 2 (filtro vertical) y
// por el Modulo 3 (zonificacion TTC dependiente de V_host).
using HostSpeedTelemetry = AtomicLatestSample<float>;

// Ultima aceleracion longitudinal conocida del chasis (eje X del vehiculo),
// en m/s^2, con signo (positivo = aceleracion, negativo = frenada). Se usa
// como entrada de compensacion aproximada de cabeceo (pitch) en el filtro
// vertical del Modulo 2. 0.0f si no hay sensor disponible (desactiva la
// compensacion sin alterar el resto del comportamiento).
using HostLongitudinalAccelTelemetry = AtomicLatestSample<float>;

// -----------------------------------------------------------------------------
// Objeto que ha superado ambas etapas de la cascada de filtrado (Modulo 2):
// el filtro geometrico vertical y el filtro estocastico de persistencia
// temporal. Es la unidad de trabajo que recibe el nucleo de calculo TTC
// (Modulo 3) en cada ciclo de 20 Hz.
// -----------------------------------------------------------------------------
struct alignas(16) ValidatedTarget {
    std::uint32_t id;                 // Identificador persistente del objeto
    float distance_x;                 // Distancia longitudinal (m)
    float distance_y;                 // Distancia lateral (m)
    float relative_velocity;          // Velocidad relativa (m/s)
    float relative_accel;             // Aceleracion relativa (m/s^2)
    float confidence;                 // Confianza del tracking [0.0, 1.0]
    std::int32_t persistence_score;   // Acumulador de coherencia P vigente
    std::uint64_t timestamp_ns;       // Marca temporal PTP de esta observacion
};

// Profundidad del bus entre Modulo 2 y Modulo 3.
inline constexpr std::size_t kValidatedTargetBusCapacity = 32;

using ValidatedTargetBus = LockFreeSPSCQueue<ValidatedTarget, kValidatedTargetBusCapacity>;

// -----------------------------------------------------------------------------
// Codigo de clasificacion morfologica del objeto, con la misma codificacion
// utilizada por el registro forense del Documento Tecnico 3 (target_class):
// 0=Vehiculo, 1=Peaton, 2=Bicicleta, 3=Estructura fija. Esta clasificacion
// no se produce en los Documentos 1-2; se modela aqui como una fuente
// externa (fusion con camara, fuera del alcance de estos documentos) que
// el Modulo 3 consulta por ID de objetivo.
// -----------------------------------------------------------------------------
enum class TargetClassCode : std::uint8_t {
    Vehicle = 0,
    Pedestrian = 1,
    Bicycle = 2,
    FixedStructure = 3,
    Unknown = 255,
};

// -----------------------------------------------------------------------------
// Telemetria ambiental continua (clima / luminosidad), requerida por la
// Capa 3 de atenuacion del nucleo TTC (Modulo 3) y por el Modulo 6
// (Telemetria Ambiental). Se modela como estado de "ultimo valor" (no como
// evento en cola), igual que HostSpeedTelemetry.
// -----------------------------------------------------------------------------
struct EnvironmentalTelemetrySample {
    bool rain_or_fog_active = false;
    bool night_condition = false;
};

// Mascara de bits para empaquetar ambos booleanos en un unico entero nativo.
inline constexpr std::uint8_t kRainOrFogActiveBit = 0x01;
inline constexpr std::uint8_t kNightConditionBit = 0x02;

inline constexpr std::uint8_t encode_environmental_flags(
    const EnvironmentalTelemetrySample& sample) {
    std::uint8_t bits = 0;
    if (sample.rain_or_fog_active) bits |= kRainOrFogActiveBit;
    if (sample.night_condition) bits |= kNightConditionBit;
    return bits;
}

inline constexpr EnvironmentalTelemetrySample decode_environmental_flags(std::uint8_t bits) {
    EnvironmentalTelemetrySample sample{};
    sample.rain_or_fog_active = (bits & kRainOrFogActiveBit) != 0;
    sample.night_condition = (bits & kNightConditionBit) != 0;
    return sample;
}

// Un std::atomic<EnvironmentalTelemetrySample> empaqueta dos booleanos
// independientes en una unica especializacion atomica. El estandar de C++
// NO garantiza que un std::atomic de un struct (aunque sea trivialmente
// copiable) sea lock-free en toda arquitectura; en procesadores embebidos
// ARM antiguos sin instrucciones de intercambio atomico para el tamaño
// exacto de la estructura, la biblioteca podria caer a un mutex interno,
// rompiendo la regla de diseño "cero bloqueos" de todo el sistema TG360.
// Un std::atomic<std::uint8_t>, en cambio, opera sobre un entero nativo de
// 1 byte: todas las arquitecturas relevantes (x86, ARM, RISC-V) garantizan
// operaciones atomicas lock-free de hardware para ese tamaño. Se empaqueta
// el estado en un bitmask de 1 byte y se verifica la garantia en tiempo de
// compilacion mediante static_assert. La API externa (write/read con
// EnvironmentalTelemetrySample) es identica a una simple
// AtomicLatestSample<EnvironmentalTelemetrySample>: cualquier modulo que
// consuma esta clase no necesita saber que por dentro es un bitmask.
class EnvironmentalTelemetry {
public:
    EnvironmentalTelemetry() = default;
    explicit EnvironmentalTelemetry(const EnvironmentalTelemetrySample& initial_value)
        : m_bits(encode_environmental_flags(initial_value)) {}

    void write(const EnvironmentalTelemetrySample& sample) {
        m_bits.write(encode_environmental_flags(sample));
    }

    EnvironmentalTelemetrySample read() const {
        return decode_environmental_flags(m_bits.read());
    }

private:
    static_assert(std::atomic<std::uint8_t>::is_always_lock_free,
                  "Se requiere que std::atomic<uint8_t> sea lock-free en esta plataforma "
                  "para cumplir la regla de diseno 'cero bloqueos' de TG360.");

    AtomicLatestSample<std::uint8_t> m_bits;
};

// Ultimo valor conocido de la pendiente longitudinal de la carretera, en
// porcentaje con signo (positivo = subida, negativo = bajada), tipicamente
// derivado de un sensor de inclinacion del chasis o de un mapa de elevacion
// del Modulo 0. Consumida por el Modulo 3 (expansion de umbrales en
// pendiente descendente). 0.0f (plano) si no hay sensor disponible.
using RoadGradeTelemetry = AtomicLatestSample<float>;

// -----------------------------------------------------------------------------
// Zona de riesgo resultante del nucleo TTC multicapa (Documento Tecnico 2,
// S2, y umbrales de actuacion del Documento Tecnico 3, S1-S2).
// -----------------------------------------------------------------------------
enum class CollisionZone : std::uint8_t {
    Green = 0,
    Yellow = 1,
    Red = 2,
};

// -----------------------------------------------------------------------------
// Evento de salida del Modulo 3, consumido por el Modulo 4 (maquina de
// estados de actuacion y HMI).
// -----------------------------------------------------------------------------
struct alignas(16) DecisionZoneEvent {
    std::uint32_t target_id;
    float ttc_final_seconds;
    float distance_x;                     // Se conserva para contexto de HMI/logging
    CollisionZone zone;
    bool trigger_passive_safety;

    // true si la latencia entre la captura PTP de la muestra y su
    // procesamiento supero el umbral de "degradado" (pero no el critico de
    // descarte). El Modulo 4 puede usar este flag para, por ejemplo,
    // mostrar una advertencia de baja confianza en el HMI sin dejar de
    // actuar sobre el evento.
    bool degraded_sample;

    std::uint64_t timestamp_ns;
};

// Profundidad del bus entre Modulo 3 y Modulo 4.
inline constexpr std::size_t kDecisionZoneBusCapacity = 32;

using DecisionZoneBus = LockFreeSPSCQueue<DecisionZoneEvent, kDecisionZoneBusCapacity>;

// -----------------------------------------------------------------------------
// Tipo de activacion del registro forense (Documento Tecnico 3, S3.1,
// campo activation_type de BlackBoxHeader): 1=Frenado Rojo, 2=Impacto
// Critico, 3=Override Forzado.
// -----------------------------------------------------------------------------
enum class BlackBoxActivationType : std::uint8_t {
    RedBraking = 1,
    CriticalImpact = 2,
    ForcedOverride = 3,

    // Mejora #2 (Modulo 4): la supresion por anulacion manual se abortó de
    // forma automatica porque aparecio una amenaza nueva y critica mientras
    // el sistema estaba en modo manual (Anti-Panic Override Abort).
    AntiPanicOverrideAbort = 4,

    // Mejoras #3 y #6 (Modulo 4): el modulo de actuacion entro en el estado
    // de falla degradada (watchdog de tiempo real o telemetria de
    // velocidad invalida/NaN/Inf).
    SystemFaultDegraded = 5,
};

// -----------------------------------------------------------------------------
// Evento de disparo hacia el Modulo 5 (Caja Negra y Telemetria RLE). Este
// modulo NO construye el payload binario completo; solo notifica la
// condicion de disparo y el contexto minimo necesario para que el Modulo 5
// congele y vuelque su propio buffer de anillo.
// -----------------------------------------------------------------------------
struct alignas(16) BlackBoxTriggerEvent {
    BlackBoxActivationType activation_type;
    std::uint32_t causing_target_id;   // 0 si no aplica (p. ej. override manual)
    float ttc_at_trigger_seconds;
    std::uint64_t timestamp_ns;
};

// Profundidad del bus entre Modulo 4 y Modulo 5.
inline constexpr std::size_t kBlackBoxTriggerBusCapacity = 8;

using BlackBoxTriggerBus =
    LockFreeSPSCQueue<BlackBoxTriggerEvent, kBlackBoxTriggerBusCapacity>;

// -----------------------------------------------------------------------------
// Estado continuo del interruptor fisico de anulacion manual (Documento
// Tecnico 3, S2.2). Se modela como lectura de "ultimo valor", igual que
// la telemetria de velocidad y ambiental.
// -----------------------------------------------------------------------------
using OverrideButtonTelemetry = AtomicLatestSample<bool>;

}  // namespace tg360::sensing
