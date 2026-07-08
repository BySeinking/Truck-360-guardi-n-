// =============================================================================
// Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
// Módulo 1: Ingestión de Red Ethernet UDP
// Versión: 1.0
// Archivo: tg360_module1_udp_ingestion.cpp
//
// Implementación exclusiva sobre sockets POSIX estándar de Linux
// (Linux PREEMPT_RT). Sin dependencias de terceros. Cero asignación
// dinámica en el bucle de recepción: el buffer de trama es un arreglo
// estático de tamaño fijo, reinterpretado directamente como RadarFrame
// (proyección de punteros, cero copia, cero parseo algorítmico).
//
// Autor / Propiedad: José Eduardo Beltrán Palacios — Todos los derechos reservados.
// =============================================================================
#include "tg360_module1_udp_ingestion.hpp"

#include <cerrno>
#include <cmath>
#include <cstring>
#include <pthread.h>

namespace tg360::sensing {

namespace {

// Tamaño máximo de trama cruda esperado por el cable: cabecera fija (16 bytes)
// más el arreglo estático completo de objetivos, tal como define el
// Documento Técnico 1 (offset 16 hasta el final del paquete).
inline constexpr std::size_t kRawFrameBufferBytes = sizeof(RadarFrame);

// Trama mínima coherente con la cabecera fija (timestamp_ns, sequence_id,
// num_targets, sensor_id), antes de cualquier objetivo.
inline constexpr std::size_t kMinimumHeaderBytes = 16;

// errno que indican una falla real de la interfaz de red (no una simple
// ausencia momentánea de datos) y que ameritan una alerta de salud severa
// en lugar de ser ignorados silenciosamente (mejora #9).
bool is_critical_network_errno(int error_code) {
    switch (error_code) {
        case ENETDOWN:
        case ENETUNREACH:
        case ECONNREFUSED:
        case ENETRESET:
        case ENXIO:
            return true;
        default:
            return false;
    }
}

}  // namespace

UdpRadarIngestionModule::UdpRadarIngestionModule(const UdpIngestionConfig& config,
                                                  RadarFrameBus& output_bus)
    : m_config(config),
      m_output_bus(output_bus),
      m_owned_socket(std::make_unique<PosixUdpSocketWrapper>()) {
    m_socket = m_owned_socket.get();
}

UdpRadarIngestionModule::UdpRadarIngestionModule(const UdpIngestionConfig& config,
                                                  RadarFrameBus& output_bus,
                                                  ISocketWrapper& injected_socket)
    : m_config(config), m_output_bus(output_bus) {
    // Sin m_owned_socket: la vida útil del socket inyectado la administra
    // quien la construyó (típicamente un mock en pruebas unitarias).
    m_socket = &injected_socket;
}

UdpRadarIngestionModule::~UdpRadarIngestionModule() {
    stop();
}

void UdpRadarIngestionModule::close_socket() {
    m_socket->close();
}

void UdpRadarIngestionModule::apply_cpu_affinity() const {
    if (m_config.cpu_affinity_core < 0) {
        return;  // Sin anclaje solicitado.
    }

#if defined(__linux__)
    cpu_set_t cpu_set;
    CPU_ZERO(&cpu_set);
    CPU_SET(static_cast<int>(m_config.cpu_affinity_core), &cpu_set);

    // Falla silenciosa deliberada: anclar el hilo a un núcleo es una
    // optimización de determinismo en PREEMPT_RT, no una condición de
    // arranque. Un entorno de escritorio sin ese núcleo disponible no debe
    // impedir que el módulo funcione.
    ::pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpu_set);
#endif
}

bool UdpRadarIngestionModule::start() {
    if (m_running.load(std::memory_order_acquire)) {
        return true; // Ya en ejecución
    }

    if (!m_socket->open_and_bind(m_config.bind_address, m_config.listen_port,
                                  m_config.socket_receive_buffer_bytes)) {
        return false;
    }

    m_stop_requested.store(false, std::memory_order_release);
    m_running.store(true, std::memory_order_release);
    m_start_time = std::chrono::steady_clock::now();
    m_receiver_thread = std::thread(&UdpRadarIngestionModule::receive_loop, this);
    return true;
}

void UdpRadarIngestionModule::stop() {
    m_stop_requested.store(true, std::memory_order_release);
    if (m_receiver_thread.joinable()) {
        m_receiver_thread.join();
    }
    close_socket();
    m_running.store(false, std::memory_order_release);
}

bool UdpRadarIngestionModule::validate_frame_structure(const RadarFrame& frame) const {
    if (frame.num_targets > kMaxRadarTargets) {
        return false; // Violación estructural: excede el máximo especificado
    }
    if (frame.sensor_id > 2) {
        return false; // Fuera de rango: 0 Frontal, 1 Izq, 2 Der
    }

    // Validación forense extendida (mejora #8): ningún campo físico puede
    // ser NaN o infinito. Una trama con esos valores es indicativa de
    // corrupción de red o de una inyección maliciosa de datos.
    for (std::uint16_t i = 0; i < frame.num_targets; ++i) {
        const RadarTarget& target = frame.targets[i];
        const bool all_finite =
            std::isfinite(target.distance_x) &&
            std::isfinite(target.distance_y) &&
            std::isfinite(target.relative_velocity) &&
            std::isfinite(target.relative_accel) &&
            std::isfinite(target.confidence);

        if (!all_finite) {
            return false;
        }

        // La confianza de tracking está definida en el Documento 1 dentro
        // de [0.0, 1.0]; un valor fuera de rango es igualmente sospechoso.
        if (target.confidence < 0.0f || target.confidence > 1.0f) {
            return false;
        }
    }

    return true;
}

void UdpRadarIngestionModule::update_sequence_tracking(std::uint32_t sequence_id) {
    if (!m_sequence_initialized) {
        m_last_sequence_id = sequence_id;
        m_sequence_initialized = true;
        return;
    }

    const std::uint32_t expected_next = m_last_sequence_id + 1;
    if (sequence_id != expected_next) {
        m_health.sequence_gaps_detected.fetch_add(1, std::memory_order_relaxed);
    }
    m_last_sequence_id = sequence_id;
}

void UdpRadarIngestionModule::handle_socket_error(int error_code) {
    if (is_critical_network_errno(error_code)) {
        m_health.socket_errors_critical.fetch_add(1, std::memory_order_relaxed);
    }
    // Errores no críticos (ej. EINTR) se ignoran deliberadamente: el bucle
    // simplemente reintentará en la siguiente iteración.
}

IngestionDiagnostics UdpRadarIngestionModule::compute_diagnostics() const {
    IngestionDiagnostics diagnostics;

    const auto elapsed = std::chrono::steady_clock::now() - m_start_time;
    const double elapsed_seconds =
        std::chrono::duration_cast<std::chrono::duration<double>>(elapsed).count();

    if (elapsed_seconds <= 0.0) {
        return diagnostics; // Evita división por cero justo al arrancar.
    }

    const double accepted = static_cast<double>(
        m_health.frames_accepted.load(std::memory_order_relaxed));
    const double received = static_cast<double>(
        m_health.frames_received.load(std::memory_order_relaxed));
    const double rejected = static_cast<double>(
        m_health.frames_rejected_malformed.load(std::memory_order_relaxed));
    const double dropped = static_cast<double>(
        m_health.frames_dropped_bus_full.load(std::memory_order_relaxed));
    const double total_bytes = static_cast<double>(
        m_health.bytes_received.load(std::memory_order_relaxed));

    diagnostics.packets_per_second = accepted / elapsed_seconds;
    diagnostics.megabits_per_second = (total_bytes * 8.0) / elapsed_seconds / 1'000'000.0;

    if (received > 0.0) {
        diagnostics.drop_rate_percent = ((rejected + dropped) / received) * 100.0;
    }

    return diagnostics;
}

void UdpRadarIngestionModule::receive_loop() {
    apply_cpu_affinity();

    // Buffer estático preasignado: ninguna llamada a malloc/new durante
    // el ciclo de recepción. Se reutiliza en cada iteración. Se fuerza el
    // mismo alineamiento de RadarFrame (16 bytes) para evitar penalizaciones
    // por acceso desalineado tras el reinterpret_cast en arquitecturas
    // ARM64 estrictas (mejora #5).
    alignas(16) static thread_local std::uint8_t raw_buffer[kRawFrameBufferBytes];

    while (!m_stop_requested.load(std::memory_order_acquire)) {
        // Espera eficiente basada en poll(): el hilo no consume ciclos de
        // CPU mientras no hay datos, y la bandera de parada se reevalúa
        // apenas expira el timeout configurado (mejora #4).
        if (!m_socket->wait_readable(m_config.socket_receive_timeout_ms)) {
            continue;
        }

        const SocketRecvResult recv_result = m_socket->receive(raw_buffer, kRawFrameBufferBytes);

        if (recv_result.bytes <= 0) {
            if (recv_result.bytes < 0 && !recv_result.would_block) {
                handle_socket_error(recv_result.error_code);
            }
            continue; // Sin datos disponibles o error benigno: se reevalúa la parada.
        }

        const std::size_t bytes_received = static_cast<std::size_t>(recv_result.bytes);
        m_health.bytes_received.fetch_add(bytes_received, std::memory_order_relaxed);

        if (bytes_received < kMinimumHeaderBytes) {
            m_health.frames_rejected_malformed.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        m_health.frames_received.fetch_add(1, std::memory_order_relaxed);

        // Proyección directa de punteros: cero copia, cero parseo algorítmico,
        // tal como especifica el diseño de empaquetado plano del Documento 1.
        const RadarFrame* incoming_frame = reinterpret_cast<const RadarFrame*>(raw_buffer);

        if (!validate_frame_structure(*incoming_frame)) {
            m_health.frames_rejected_malformed.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        update_sequence_tracking(incoming_frame->sequence_id);

        std::uint64_t effective_timestamp_ns = incoming_frame->timestamp_ns;

        if (m_config.simulation_mode) {
            // Modo de simulación (mejora #3): se inyecta un timestamp virtual
            // preciso cuando no hay hardware PTP disponible (por ejemplo, al
            // ejecutar en una computadora de escritorio convencional).
            effective_timestamp_ns = static_cast<std::uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now().time_since_epoch())
                    .count());
        }

        m_health.last_timestamp_ns.store(effective_timestamp_ns, std::memory_order_relaxed);

        if (m_config.simulation_mode) {
            // Sólo en modo simulación se paga el costo de una copia local,
            // necesaria para sobrescribir el timestamp antes de publicarlo
            // en el bus (el push real hacia la cola siempre copia el objeto
            // de todas formas).
            RadarFrame simulated_frame = *incoming_frame;
            simulated_frame.timestamp_ns = effective_timestamp_ns;

            if (m_output_bus.push(simulated_frame)) {
                m_health.frames_accepted.fetch_add(1, std::memory_order_relaxed);
            } else {
                m_health.frames_dropped_bus_full.fetch_add(1, std::memory_order_relaxed);
            }
        } else {
            if (m_output_bus.push(*incoming_frame)) {
                m_health.frames_accepted.fetch_add(1, std::memory_order_relaxed);
            } else {
                // Bus lleno: se descarta la trama para proteger el determinismo
                // del hilo de tiempo real consumidor (Módulo 2).
                m_health.frames_dropped_bus_full.fetch_add(1, std::memory_order_relaxed);
            }
        }
    }
}

}  // namespace tg360::sensing
