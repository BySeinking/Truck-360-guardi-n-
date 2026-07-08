// =============================================================================
// Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
// Versión: 1.0
// Archivo: tg360_socket_wrapper.hpp
//
// Abstracción pura del socket UDP utilizado por el Módulo 1. Permite que el
// hilo de ingestión se pruebe en pipelines de CI/CD (GitHub Actions) sin
// necesitar una interfaz de red real: basta con implementar ISocketWrapper
// en un doble de prueba (mock) que simule paquetes corruptos, desbordamientos
// del buffer o errores de socket.
//
// Contenido original, sin dependencias de terceros.
// Autor / Propiedad: José Eduardo Beltrán Palacios — Todos los derechos reservados.
// =============================================================================
#pragma once

#include <cstdint>
#include <cstddef>
#include <string>

namespace tg360::sensing {

/// @brief Resultado detallado de una operación de recepción sobre el socket.
///
/// Se expone `error_code` (valor crudo de `errno`) para que la capa superior
/// pueda discriminar entre condiciones benignas (ausencia de datos) y fallos
/// severos de hardware de red (por ejemplo, ENETDOWN o ECONNREFUSED).
struct SocketRecvResult {
    long bytes = 0;            ///< >0: bytes recibidos. 0 o negativo: sin datos / error.
    int error_code = 0;        ///< errno capturado cuando bytes < 0.
    bool would_block = false;  ///< true si el motivo fue EAGAIN/EWOULDBLOCK (no es un error real).
};

/// @brief Interfaz pura (sin estado) del socket UDP de ingestión.
///
/// @note Toda implementación real debe operar en modo no bloqueante
/// (O_NONBLOCK) y delegar la espera de datos a `wait_readable`, que en la
/// implementación POSIX se apoya en `poll()` para evitar el consumo
/// innecesario de ciclos de CPU mientras el bus está inactivo.
class ISocketWrapper {
public:
    virtual ~ISocketWrapper() = default;

    /// @brief Abre el socket, aplica opciones del kernel y realiza el bind.
    /// @param bind_address Dirección de interfaz local (ej. "0.0.0.0").
    /// @param port Puerto UDP de escucha.
    /// @param receive_buffer_bytes Tamaño deseado para SO_RCVBUF (0 = valor
    ///        por defecto del kernel, sin modificar).
    /// @return true si el socket quedó abierto y ligado correctamente.
    virtual bool open_and_bind(const std::string& bind_address, std::uint16_t port,
                                int receive_buffer_bytes) = 0;

    /// @brief Cierra el socket si estuviera abierto. Idempotente.
    virtual void close() = 0;

    /// @brief Bloquea el hilo llamante como máximo `timeout_ms` esperando que
    /// existan datos disponibles para lectura (basado en `poll()`).
    /// @return true si hay datos listos; false si expiró el tiempo de espera
    ///         o el descriptor no es válido.
    virtual bool wait_readable(int timeout_ms) = 0;

    /// @brief Realiza una única recepción no bloqueante sobre el socket.
    virtual SocketRecvResult receive(std::uint8_t* buffer, std::size_t buffer_size) = 0;

    /// @brief Indica si el socket subyacente se encuentra actualmente abierto.
    virtual bool is_open() const = 0;
};

/// @brief Implementación real sobre sockets POSIX estándar de Linux.
///
/// Configura el socket en modo no bloqueante y expone `SO_RCVBUF` /
/// `SO_TIMESTAMPING` (mejora #6) como opciones de bajo nivel del kernel,
/// pensadas para absorber las ráfagas de tráfico características de los
/// camiones pesados sin descartes a nivel de sistema operativo.
class PosixUdpSocketWrapper final : public ISocketWrapper {
public:
    PosixUdpSocketWrapper() = default;
    ~PosixUdpSocketWrapper() override;

    PosixUdpSocketWrapper(const PosixUdpSocketWrapper&) = delete;
    PosixUdpSocketWrapper& operator=(const PosixUdpSocketWrapper&) = delete;

    bool open_and_bind(const std::string& bind_address, std::uint16_t port,
                        int receive_buffer_bytes) override;
    void close() override;
    bool wait_readable(int timeout_ms) override;
    SocketRecvResult receive(std::uint8_t* buffer, std::size_t buffer_size) override;
    bool is_open() const override { return m_fd >= 0; }

private:
    int m_fd = -1;
};

}  // namespace tg360::sensing
