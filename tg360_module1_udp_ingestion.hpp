// =============================================================================
// Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
// Módulo 1: Ingestión de Red Ethernet UDP
// Versión: 1.0
// Archivo: tg360_module1_udp_ingestion.hpp
//
// Responsabilidad exclusiva de este módulo: recibir tramas binarias del radar
// por UDP, validarlas estructuralmente, detectar pérdida de paquetes por
// secuencia, y depositarlas en el Bus_RadarFrame_Queue para el Módulo 2.
// Este módulo NO conoce ni depende de la lógica de filtrado o de TTC.
//
// Contenido original, sin dependencias de terceros ni de librerías comerciales.
// Autor / Propiedad: José Eduardo Beltrán Palacios — Todos los derechos reservados.
// =============================================================================
#pragma once

#include <cstdint>
#include <atomic>
#include <thread>
#include <string>
#include <memory>
#include <chrono>

#include "tg360_bus_types.hpp"
#include "tg360_socket_wrapper.hpp"

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Contadores de salud de la ingestión, expuestos para el subsistema de
// supervisión general (health monitor del Módulo 0 / núcleo del sistema).
// Todos los campos son atómicos de lectura no bloqueante.
// -----------------------------------------------------------------------------
/// @brief Contadores atómicos de salud, seguros para lectura concurrente
/// desde el hilo de supervisión mientras el hilo de ingestión escribe.
struct IngestionHealthCounters {
    std::atomic<std::uint64_t> frames_received{0};
    std::atomic<std::uint64_t> frames_accepted{0};
    std::atomic<std::uint64_t> frames_rejected_malformed{0};
    std::atomic<std::uint64_t> frames_dropped_bus_full{0};
    std::atomic<std::uint64_t> sequence_gaps_detected{0};
    std::atomic<std::uint64_t> last_timestamp_ns{0};

    /// Total de bytes crudos recibidos por el socket (mejora #6: telemetría).
    std::atomic<std::uint64_t> bytes_received{0};

    /// Errores de socket clasificados como severos por errno
    /// (ENETDOWN, ENETUNREACH, ECONNREFUSED, etc. — mejora #9).
    std::atomic<std::uint64_t> socket_errors_critical{0};
};

// -----------------------------------------------------------------------------
// Métricas derivadas, calculadas bajo demanda a partir de los contadores
// atómicos acumulados y el tiempo transcurrido desde el arranque del hilo.
// -----------------------------------------------------------------------------
/// @brief Panel de diagnóstico de red (mejora #6). Se recalcula bajo demanda,
/// no se almacena de forma continua, por lo que no añade coste al bucle
/// crítico de recepción.
struct IngestionDiagnostics {
    double packets_per_second = 0.0;     ///< Tramas aceptadas por segundo.
    double megabits_per_second = 0.0;    ///< Ancho de banda consumido (Mbps).
    double drop_rate_percent = 0.0;      ///< % de tramas descartadas sobre el total recibido.
};

// -----------------------------------------------------------------------------
// Parámetros de configuración fijados en la fase de inicialización estática.
// -----------------------------------------------------------------------------
/// @brief Parámetros de configuración estática del Módulo 1.
struct UdpIngestionConfig {
    std::uint16_t listen_port = 0;          ///< Puerto UDP local de escucha.
    std::string bind_address = "0.0.0.0";   ///< Interfaz de escucha.

    /// Tiempo máximo (ms) que `wait_readable` permanece bloqueado en poll()
    /// antes de reevaluar la bandera de parada del hilo.
    int socket_receive_timeout_ms = 100;

    /// Tamaño deseado (bytes) para SO_RCVBUF (mejora #7). 0 = no modificar
    /// el valor por defecto del kernel.
    int socket_receive_buffer_bytes = 0;

    /// Núcleo de CPU al que se ancla el hilo de recepción mediante
    /// pthread_setaffinity_np (mejora #2). -1 = sin afinidad forzada.
    int cpu_affinity_core = -1;

    /// Modo de simulación (mejora #3): si es true, cada trama aceptada
    /// recibe un timestamp_ns virtual generado con std::chrono::steady_clock
    /// en lugar de depender de sincronización PTP por hardware. Pensado
    /// para pruebas en escritorio o en pipelines de CI sin NIC con PTP.
    bool simulation_mode = false;
};

// -----------------------------------------------------------------------------
// Módulo 1: hilo dedicado de ingestión de red. Aislado de cualquier otro
// módulo; su único canal de salida es la referencia al RadarFrameBus
// (cola lock-free SPSC) que se le entrega en la construcción.
// -----------------------------------------------------------------------------
/// @brief Módulo de ingestión UDP del radar (hilo dedicado, tiempo real).
///
/// @note El socket real (`PosixUdpSocketWrapper`) se instancia internamente
/// por defecto. Para pruebas unitarias en CI/CD, se puede inyectar un
/// `ISocketWrapper` de prueba (mock) mediante el segundo constructor,
/// simulando paquetes corruptos, ráfagas o desconexiones sin necesitar
/// una interfaz de red real (mejora #1).
class UdpRadarIngestionModule {
public:
    UdpRadarIngestionModule(const UdpIngestionConfig& config, RadarFrameBus& output_bus);

    /// @brief Constructor de pruebas: permite inyectar un ISocketWrapper
    /// simulado (mock) en lugar del socket POSIX real.
    /// @param injected_socket Referencia externa cuya vida útil administra
    ///        el llamante (el módulo no la posee ni la destruye).
    UdpRadarIngestionModule(const UdpIngestionConfig& config, RadarFrameBus& output_bus,
                             ISocketWrapper& injected_socket);

    ~UdpRadarIngestionModule();

    UdpRadarIngestionModule(const UdpRadarIngestionModule&) = delete;
    UdpRadarIngestionModule& operator=(const UdpRadarIngestionModule&) = delete;

    /// @brief Abre el socket y arranca el hilo de recepción.
    /// @return false si el socket no pudo inicializarse (puerto ocupado,
    ///         permisos, etc.).
    bool start();

    /// @brief Señaliza parada y espera (join) al hilo de recepción.
    void stop();

    bool is_running() const { return m_running.load(std::memory_order_acquire); }

    const IngestionHealthCounters& health() const { return m_health; }

    /// @brief Calcula métricas derivadas (PPS, Mbps, % de descarte) a partir
    /// de los contadores acumulados desde el último arranque (mejora #6).
    IngestionDiagnostics compute_diagnostics() const;

private:
    void receive_loop();
    void close_socket();

    /// @brief Aplica pthread_setaffinity_np para anclar el hilo de
    /// recepción a un núcleo aislado del procesador (mejora #2). Sin efecto
    /// si `cpu_affinity_core` es negativo o si la llamada del sistema falla
    /// (se ignora silenciosamente: la afinidad es una optimización, no una
    /// condición de arranque).
    void apply_cpu_affinity() const;

    /// @brief Valida coherencia estructural y física de la trama antes de
    /// aceptarla: rango de num_targets/sensor_id (Documento 1) y ausencia de
    /// valores no numéricos (NaN/Inf) en los campos flotantes de cada
    /// objetivo, como blindaje ante tramas maliciosas o corruptas
    /// (mejora #8).
    bool validate_frame_structure(const RadarFrame& frame) const;

    // Actualiza la detección de huecos de secuencia (paquetes UDP perdidos).
    void update_sequence_tracking(std::uint32_t sequence_id);

    /// @brief Clasifica un error de recepción por errno y, si es severo,
    /// lo refleja en los contadores de salud (mejora #9).
    void handle_socket_error(int error_code);

    UdpIngestionConfig m_config;
    RadarFrameBus& m_output_bus;

    // El socket puede ser propio (uso normal en producción) o inyectado
    // externamente (pruebas unitarias). m_socket siempre apunta al que
    // corresponda usar; nunca es nulo mientras el módulo existe.
    std::unique_ptr<ISocketWrapper> m_owned_socket;
    ISocketWrapper* m_socket = nullptr;

    std::thread m_receiver_thread;
    std::atomic<bool> m_running{false};
    std::atomic<bool> m_stop_requested{false};

    std::uint32_t m_last_sequence_id = 0;
    bool m_sequence_initialized = false;

    // Marca de tiempo de arranque, usada para calcular tasas en
    // compute_diagnostics() (mejora #6).
    std::chrono::steady_clock::time_point m_start_time{};

    IngestionHealthCounters m_health;
};

}  // namespace tg360::sensing
