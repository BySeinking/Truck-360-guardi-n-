// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 5: Caja Negra y Telemetria RLE
// Version: 1.0
// Archivo: tg360_module5_blackbox.hpp
//
// Responsabilidad exclusiva de este modulo: mantener un buffer de anillo
// de telemetria (5.0 s pre-evento / 100 muestras a 20 Hz), congelar y
// completar la ventana post-evento (2.0 s / 40 muestras) al recibir un
// disparo del Bus_BlackBoxTrigger_Queue (Modulo 4), codificar el registro
// resultante mediante RLE por variable temporal (Documento Tecnico 3,
// S3.1), y despacharlo hacia almacenamiento no volatil y hacia el enlace
// de telemetria (MQTT QoS1 / LTE). Este modulo NO implementa el driver de
// flash, el cliente MQTT ni el HSM: los tres se modelan como interfaces
// inyectadas, ya que dependen del hardware/modem/chip criptografico
// concreto, fuera del alcance de los Documentos 1-3.
//
// -----------------------------------------------------------------------------
// NOTA DE HONESTIDAD FORENSE (mejora #1, D-RLE)
// -----------------------------------------------------------------------------
// La codificacion por delta/umbral de ruido para los 5 campos flotantes
// (target_pos_x/y/z, target_vel_x/y) es DELIBERADAMENTE CON PERDIDA dentro
// del umbral configurado: muestras cuya diferencia con el ancla de la racha
// actual sea menor o igual a rle_noise_threshold se codifican usando el
// valor ANCLA, no su valor exacto individual. Esto es exactamente lo que
// describe la mejora solicitada ("se considera identica"). Para que esto
// sea defendible en un peritaje legal, el umbral efectivamente usado se
// registra explicitamente en BlackBoxHeader::rle_quantization_threshold_m,
// de modo que cualquier revisor pueda verificar la tolerancia declarada
// contra los datos reconstruidos. Los 7 campos restantes (ya discretizados
// en enteros de escala fija o codigos de clasificacion) conservan
// comparacion EXACTA, sin perdida alguna.
//
// -----------------------------------------------------------------------------
// NOTA DE HONESTIDAD DE INGENIERIA (mejora #8, BIST)
// -----------------------------------------------------------------------------
// execute_blackbox_self_test() mide cuanto tarda en RETORNAR cada llamada a
// las interfaces de almacenamiento/uplink, y compara ese tiempo contra un
// presupuesto configurable. Esto detecta una interfaz que responde lento
// pero SI retorna. Un verdadero cuelgue permanente (la llamada nunca
// retorna) NO puede detectarse ni interrumpirse desde este autotest de un
// solo hilo sin bloquear al propio autotest: eso requeriria un modelo
// asincrono con timeout real (hilo separado + watchdog de hardware), fuera
// del alcance de un metodo sincrono. Se documenta esta limitacion en vez de
// insinuar una garantia que el codigo no puede ofrecer.
//
// Contenido original, sin dependencias de terceros (el CRC-32 se implementa
// desde cero). Autor / Propiedad: Jose Eduardo Beltran Palacios - Todos los
// derechos reservados.
// =============================================================================
#pragma once

#include <array>
#include <cstdint>
#include <cstring>

#include "tg360_bus_types.hpp"

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Posicion GPS continua del vehiculo. Fuera del alcance de los Documentos
// 1-3 (no existe modulo de posicionamiento definido); se modela como
// lectura de "ultimo valor", igual que el resto de telemetria continua.
// -----------------------------------------------------------------------------
struct GpsFixSample {
    double latitude = 0.0;
    double longitude = 0.0;
};

using GpsTelemetry = AtomicLatestSample<GpsFixSample>;

// -----------------------------------------------------------------------------
// Cabecera del evento forense (Documento Tecnico 3, S3.1). Los primeros 7
// campos preservan EXACTAMENTE el orden y tipo original del documento. Los
// campos posteriores son una extension de esta version (1.0) para las
// mejoras de integridad/robustez; se anexan al final para no alterar el
// prefijo binario ya especificado.
// -----------------------------------------------------------------------------
struct alignas(8) BlackBoxHeader {
    std::uint64_t unix_timestamp_us;   // UTC, resolucion de microsegundos
    std::uint32_t event_id;            // Hash deterministico unico del evento
    double gps_latitude;
    double gps_longitude;
    float activation_velocity;         // Velocidad del camion al disparo (km/h)
    float activation_ttc;              // TTC registrado al disparo
    std::uint8_t activation_type;      // BlackBoxActivationType

    // Mejora #2: true (1) si este bloque tuvo que truncarse por falta de
    // espacio en el buffer de codificacion (early-exit); false (0) si el
    // registro esta completo.
    std::uint8_t payload_truncated = 0;

    // Mejora #5: fase de captura que produjo este bloque. 1 = parcial
    // (solo ventana pre-evento, escrito de inmediato como salvaguarda ante
    // perdida de energia); 2 = completo (pre + post evento).
    std::uint8_t capture_phase = 2;

    // Mejora #1: umbral de ruido (metros o m/s, mismo valor para ambos)
    // efectivamente usado por el codec D-RLE al generar este bloque. 0.0f
    // significa que se uso comparacion exacta (sin cuantizacion).
    float rle_quantization_threshold_m = 0.0f;

    // Mejora #3: CRC-32 (IEEE 802.3) calculado sobre todos los bytes del
    // bloque codificado que siguen a este encabezado (airbag flags +
    // streams RLE). Se calcula y se parchea al final de la codificacion,
    // una vez conocido el contenido definitivo (incluyendo truncamiento si
    // aplica).
    std::uint32_t block_crc = 0;
};

// -----------------------------------------------------------------------------
// Muestra historica individual (Documento Tecnico 3, S3.1). Un frame
// completo contiene 140 muestras (100 pre-evento + 40 post-evento) a
// 20 Hz por cada variable.
// -----------------------------------------------------------------------------
struct alignas(4) HistoricalSample {
    std::uint16_t truck_velocity_raw;   // km/h * 100
    std::int16_t accel_longitudinal;    // m/s^2 * 100
    std::int16_t steering_angle;        // grados, con signo
    std::uint8_t brake_pressure_pct;    // [0, 100]
    std::uint8_t hydraulic_preload;     // bares
    float target_pos_x;
    float target_pos_y;
    float target_pos_z;
    float target_vel_x;
    float target_vel_y;
    std::uint8_t target_class;          // 0=Vehiculo,1=Peaton,2=Bicicleta,3=Estructura fija
    std::uint8_t target_confidence;     // [0, 255]
};

inline constexpr std::size_t kPreEventSampleCount = 100;   // 5.0 s a 20 Hz
inline constexpr std::size_t kPostEventSampleCount = 40;   // 2.0 s a 20 Hz
inline constexpr std::size_t kTotalSamplesPerVariable =
    kPreEventSampleCount + kPostEventSampleCount;          // 140 muestras

struct BlackBoxPayload {
    BlackBoxHeader header;
    std::array<HistoricalSample, kPreEventSampleCount> pre_event_samples;
    std::array<HistoricalSample, kPostEventSampleCount> post_event_samples;
    std::uint8_t airbag_deployment_flags = 0;
};

// -----------------------------------------------------------------------------
// Registro final codificado (RLE), listo para almacenamiento/transmision.
// Buffer estatico de tamano fijo: cero asignacion dinamica.
// -----------------------------------------------------------------------------
inline constexpr std::size_t kMaxEncodedPayloadBytes = 12288; // 12 KB
inline constexpr std::size_t kMaxSignatureBytes = 64; // ECDSA P-256 (~64-72B) o HMAC-SHA256 (32B)

struct EncodedBlackBoxRecord {
    std::array<std::uint8_t, kMaxEncodedPayloadBytes> data{};
    std::size_t length = 0;
    std::uint32_t event_id = 0;
    BlackBoxActivationType activation_type = BlackBoxActivationType::RedBraking;

    // Mejora #2: conveniencia de acceso rapido sin re-parsear el header
    // desde `data` (el valor autoritativo sigue viviendo dentro del
    // BlackBoxHeader serializado al inicio de `data`).
    bool payload_truncated = false;

    // Mejora #5: true si este registro es la escritura de emergencia de
    // Fase 1 (solo pre-evento); false si es el bloque completo de Fase 2.
    bool is_partial_pre_event_only = false;

    // Mejora #4: firma criptografica (HMAC/ECDSA) calculada por el HSM
    // sobre exactamente los primeros `length` bytes de `data`.
    std::array<std::uint8_t, kMaxSignatureBytes> signature{};
    std::size_t signature_length = 0;
    bool signed_successfully = false;
};

// -----------------------------------------------------------------------------
// Parametros de configuracion del Modulo 5.
// -----------------------------------------------------------------------------
struct BlackBoxConfig {
    // Mejora #1 (D-RLE): umbral de ruido para los 5 campos flotantes.
    // 0.0f = comparacion exacta (sin cuantizacion), identico al
    // comportamiento original.
    float rle_noise_threshold = 0.02f;

    // Mejora #5: habilita la escritura inmediata de un bloque parcial
    // (solo pre-evento) apenas se recibe el disparo, antes de esperar la
    // ventana post-evento completa (estrategia "dying gasp").
    bool enable_two_phase_dying_gasp = true;

    // Mejora #7: fragmentacion del payload para enlaces de MTU estricto.
    bool enable_uplink_fragmentation = false;
    std::size_t fragment_payload_max_bytes = 512;

    // Mejora #8: presupuesto de latencia aceptable para el autotest BIST.
    float bist_max_acceptable_latency_ms = 50.0f;
};

// -----------------------------------------------------------------------------
// Codifica un BlackBoxPayload completo mediante RLE (Run-Length Encoding)
// aplicado de forma independiente a cada variable temporal a lo largo de
// las 140 muestras (Documento Tecnico 3, S3.1).
//
// Mejora #2: a diferencia de la version original, esta funcion YA NO
// retorna false y descarta el registro completo si el payload no cabe.
// En su lugar, detiene la codificacion en cuanto se agota el espacio
// (early exit), marca BlackBoxHeader::payload_truncated=1, calcula el
// CRC-32 (mejora #3) sobre el contenido realmente escrito, y retorna true
// con un registro PARCIAL pero binariamente valido y auditable. Solo
// retorna false en el caso degenerado de que ni siquiera el encabezado
// quepa (no deberia ocurrir jamas dado el dimensionamiento del buffer).
// -----------------------------------------------------------------------------
bool encode_blackbox_payload_rle(const BlackBoxPayload& payload, const BlackBoxConfig& config,
                                  EncodedBlackBoxRecord& out_record);

// -----------------------------------------------------------------------------
// Interfaz de almacenamiento no volatil (flash local). La disciplina de
// retencion FIFO de los ultimos 100 eventos (Documento Tecnico 3, S3.2) es
// responsabilidad de la implementacion concreta del driver de flash.
// -----------------------------------------------------------------------------
class NonVolatileEventStorageInterface {
public:
    virtual ~NonVolatileEventStorageInterface() = default;
    virtual bool store_event(const EncodedBlackBoxRecord& record) = 0;
};

// -----------------------------------------------------------------------------
// Sub-encabezado de fragmento (mejora #7), para enlaces con MTU estricto
// (redes satelitales, ruteadores industriales de flota).
// -----------------------------------------------------------------------------
struct alignas(4) UplinkFragmentHeader {
    std::uint32_t event_id;
    std::uint16_t fragment_index;   // 0-based
    std::uint16_t total_fragments;
};

struct UplinkFragment {
    UplinkFragmentHeader header;
    std::array<std::uint8_t, 512> payload{}; // Debe ser >= fragment_payload_max_bytes configurado
    std::size_t payload_length = 0;
};

// -----------------------------------------------------------------------------
// Interfaz de enlace de telemetria (MQTT QoS1 sobre LTE/5G, Documento
// Tecnico 3, S3.2). No bloqueante: la confirmacion PUBACK del broker se
// gestiona de forma asincrona por la implementacion concreta del cliente
// MQTT/modem, para no violar las restricciones de tiempo real de este
// modulo.
// -----------------------------------------------------------------------------
class TelemetryUplinkInterface {
public:
    virtual ~TelemetryUplinkInterface() = default;

    // Encola el registro COMPLETO para transmision; retorna false si la
    // cola de subida esta saturada o sin cobertura (el registro permanece
    // almacenado localmente de todos modos via
    // NonVolatileEventStorageInterface, y adicionalmente se reintenta via
    // la cola de reintento del Modulo 5, mejora #6).
    virtual bool enqueue_event_for_uplink(const EncodedBlackBoxRecord& record) = 0;

    // Mejora #7: variante fragmentada, invocada en lugar del metodo
    // anterior unicamente cuando BlackBoxConfig::enable_uplink_fragmentation
    // es true y el registro excede fragment_payload_max_bytes. El servidor
    // de telemetria debe reensamblar los fragmentos usando
    // (event_id, fragment_index, total_fragments).
    virtual bool enqueue_fragment_for_uplink(const UplinkFragment& fragment) = 0;
};

// -----------------------------------------------------------------------------
// Interfaz hacia el modulo de seguridad de hardware (HSM) o chip
// criptografico embebido del vehiculo (mejora #4). La generacion real de
// la firma (HMAC-SHA256, ECDSA, etc.) y la custodia de la clave privada
// del camion son responsabilidad exclusiva de la implementacion concreta;
// este modulo unicamente solicita la firma y registra el resultado.
// -----------------------------------------------------------------------------
class HardwareSecurityModuleInterface {
public:
    virtual ~HardwareSecurityModuleInterface() = default;

    // Firma `length` bytes de `data` (el bloque forense codificado
    // completo: header + payload RLE, INCLUYENDO el CRC-32 ya calculado)
    // con la clave privada embebida del vehiculo. Escribe la firma
    // resultante en `out_signature` (hasta kMaxSignatureBytes) y su
    // longitud real en `out_signature_length`. Retorna false si el HSM no
    // esta disponible, esta ocupado, o la operacion fallo.
    virtual bool sign_block(const std::uint8_t* data, std::size_t length,
                             std::array<std::uint8_t, kMaxSignatureBytes>& out_signature,
                             std::size_t& out_signature_length) = 0;
};

// -----------------------------------------------------------------------------
// Contadores de salud expuestos al monitor general del sistema.
// -----------------------------------------------------------------------------
struct BlackBoxHealthCounters {
    std::atomic<std::uint64_t> triggers_received{0};
    std::atomic<std::uint64_t> triggers_ignored_capture_in_progress{0};
    std::atomic<std::uint64_t> captures_completed{0};
    std::atomic<std::uint64_t> storage_writes_ok{0};
    std::atomic<std::uint64_t> storage_writes_failed{0};
    std::atomic<std::uint64_t> uplink_enqueued_ok{0};
    std::atomic<std::uint64_t> uplink_enqueue_failed{0};

    // Mejora #2.
    std::atomic<std::uint64_t> payloads_truncated{0};

    // Mejora #4.
    std::atomic<std::uint64_t> signatures_ok{0};
    std::atomic<std::uint64_t> signatures_failed{0};

    // Mejora #5.
    std::atomic<std::uint64_t> phase1_dying_gasp_writes_ok{0};
    std::atomic<std::uint64_t> phase1_dying_gasp_writes_failed{0};

    // Mejora #6.
    std::atomic<std::uint64_t> uplink_retry_queue_evictions{0};
    std::atomic<std::uint64_t> uplink_retries_ok{0};

    // Mejora #7.
    std::atomic<std::uint64_t> fragments_sent_ok{0};
    std::atomic<std::uint64_t> fragments_send_failed{0};
};

// -----------------------------------------------------------------------------
// Estado de captura del modulo.
// -----------------------------------------------------------------------------
enum class BlackBoxCaptureState : std::uint8_t {
    Idle = 0,           // Solo alimentando el buffer de anillo pre-evento
    CapturingPost = 1,  // Disparo activo, completando ventana post-evento
};

// Mejora #8: resultado del autotest BIST. Ver nota de honestidad de
// ingenieria en la cabecera del archivo sobre los limites de deteccion de
// cuelgues desde un metodo sincrono de un solo hilo.
struct BlackBoxSelfTestResult {
    bool passed = false;
    bool storage_call_returned_ok = false;
    bool uplink_call_returned_ok = false;
    double storage_latency_ms = 0.0;
    double uplink_latency_ms = 0.0;
    bool storage_within_latency_budget = false;
    bool uplink_within_latency_budget = false;
};

// -----------------------------------------------------------------------------
// Modulo 5: registrador forense. Entrada: BlackBoxTriggerBus (Modulo 4) y
// muestras de ciclo entregadas por el orquestador del sistema (agregando
// telemetria de chasis + estado del objetivo causal, fuera del alcance de
// un unico modulo anterior). Salidas: NonVolatileEventStorageInterface,
// TelemetryUplinkInterface y HardwareSecurityModuleInterface.
// -----------------------------------------------------------------------------
class BlackBoxRecorderModule {
public:
    // Mejora #6: "los ultimos 3 event_id pendientes" segun la mejora
    // solicitada.
    static constexpr std::size_t kUplinkRetryQueueCapacity = 3;

    BlackBoxRecorderModule(const BlackBoxConfig& config, BlackBoxTriggerBus& trigger_bus,
                            const HostSpeedTelemetry& host_speed_source,
                            const GpsTelemetry& gps_source,
                            NonVolatileEventStorageInterface& storage,
                            TelemetryUplinkInterface& uplink,
                            HardwareSecurityModuleInterface& hsm);

    // Debe invocarse exactamente una vez por ciclo de 50 ms (20 Hz) con la
    // muestra agregada del ciclo actual. current_timestamp_ns debe
    // corresponder a nanosegundos PTP desde la epoca Unix (coherente con
    // RadarFrame::timestamp_ns en el resto del sistema).
    void tick(const HistoricalSample& current_cycle_sample, std::uint64_t current_timestamp_ns);

    // Permite notificar el estado de los pretensores/airbag en el momento
    // en que el Modulo 4 los activa, para incluirlo en el registro forense
    // si una captura esta en curso al finalizar.
    void notify_airbag_deployment_flags(std::uint8_t flags);

    BlackBoxCaptureState capture_state() const { return m_state; }
    const BlackBoxHealthCounters& health() const { return m_health; }

#if defined(TG360_ENABLE_BLACKBOX_BIST)
    // Mejora #8 (BIST): simula un disparo artificial completo (payload
    // minimo) y ejercita las interfaces de almacenamiento/uplink,
    // midiendo su latencia de retorno. Solo compilado si
    // TG360_ENABLE_BLACKBOX_BIST esta definido (banderas de
    // precompilacion), para no incluir este codigo de diagnostico en el
    // binario de produccion final. Ver nota de honestidad de ingenieria en
    // la cabecera del archivo.
    BlackBoxSelfTestResult execute_blackbox_self_test();
#endif

private:
    void insert_into_ring_buffer(const HistoricalSample& sample);
    void start_capture(const BlackBoxTriggerEvent& trigger, std::uint64_t current_timestamp_ns);
    void finalize_and_dispatch();

    // Mejora #4: solicita al HSM la firma del bloque ya codificado
    // (incluyendo su CRC-32) y registra el resultado en `record` y salud.
    void sign_record(EncodedBlackBoxRecord& record);

    // Mejora #6/#7: intenta despachar `record` al enlace de telemetria
    // (fragmentado o no, segun configuracion). Si falla, lo inserta en la
    // cola de reintento.
    void dispatch_to_uplink(const EncodedBlackBoxRecord& record);
    void retry_pending_uplinks();
    void add_to_uplink_retry_queue(const EncodedBlackBoxRecord& record);

    std::uint32_t compute_event_id(const BlackBoxTriggerEvent& trigger,
                                    std::uint64_t current_timestamp_ns) const;

    BlackBoxConfig m_config;
    BlackBoxTriggerBus& m_trigger_bus;
    const HostSpeedTelemetry& m_host_speed_source;
    const GpsTelemetry& m_gps_source;
    NonVolatileEventStorageInterface& m_storage;
    TelemetryUplinkInterface& m_uplink;
    HardwareSecurityModuleInterface& m_hsm;

    // Buffer de anillo pre-evento (memoria estatica preasignada).
    std::array<HistoricalSample, kPreEventSampleCount> m_ring_buffer{};
    std::size_t m_ring_head = 0;
    std::size_t m_ring_count = 0;

    BlackBoxCaptureState m_state = BlackBoxCaptureState::Idle;
    BlackBoxPayload m_active_payload{};
    std::size_t m_post_event_index = 0;

    // Mejora #6: cola de reintento estatica de subida (sin heap).
    struct UplinkRetrySlot {
        bool in_use = false;
        EncodedBlackBoxRecord record{};
    };
    std::array<UplinkRetrySlot, kUplinkRetryQueueCapacity> m_uplink_retry_queue{};

    BlackBoxHealthCounters m_health;
};

}  // namespace tg360::sensing
