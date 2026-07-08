// =============================================================================
// Truck 360 Guardian (TG360) — Sistema de Mitigación de Colisiones
// Versión: 1.0
// Archivo: tg360_socket_wrapper.cpp
//
// Implementación real del socket sobre sockets POSIX de Linux, en modo no
// bloqueante con espera eficiente vía poll(). Autor / Propiedad:
// José Eduardo Beltrán Palacios — Todos los derechos reservados.
// =============================================================================
#include "tg360_socket_wrapper.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>

// SO_TIMESTAMPING es específico de Linux; se aísla tras un guard de
// compilación para no romper portabilidad si el encabezado no existe.
#if defined(__linux__)
#include <linux/net_tstamp.h>
#define TG360_HAS_SO_TIMESTAMPING 1
#endif

namespace tg360::sensing {

PosixUdpSocketWrapper::~PosixUdpSocketWrapper() {
    close();
}

bool PosixUdpSocketWrapper::open_and_bind(const std::string& bind_address, std::uint16_t port,
                                           int receive_buffer_bytes) {
    m_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (m_fd < 0) {
        return false;
    }

    // Modo no bloqueante: la espera de datos se delega por completo a
    // wait_readable()/poll(), evitando ciclos de CPU desperdiciados y
    // permitiendo apagar el módulo sin esperar a que expire un timeout de
    // socket (mejora #4).
    const int existing_flags = ::fcntl(m_fd, F_GETFL, 0);
    ::fcntl(m_fd, F_SETFL, existing_flags | O_NONBLOCK);

    // Expansión del búfer de recepción del kernel para absorber ráfagas de
    // tráfico (mejora #7). Si el valor es 0 se conserva el default del SO.
    if (receive_buffer_bytes > 0) {
        ::setsockopt(m_fd, SOL_SOCKET, SO_RCVBUF, &receive_buffer_bytes,
                     sizeof(receive_buffer_bytes));
    }

#if defined(TG360_HAS_SO_TIMESTAMPING)
    // Captura del timestamp por software de la NIC/kernel al momento de
    // recepción (mejora #7). Es un complemento informativo: el timestamp
    // determinista de control sigue siendo el PTP embebido en la trama.
    const int timestamping_flags = SOF_TIMESTAMPING_RX_SOFTWARE | SOF_TIMESTAMPING_SOFTWARE;
    ::setsockopt(m_fd, SOL_SOCKET, SO_TIMESTAMPING, &timestamping_flags,
                 sizeof(timestamping_flags));
#endif

    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_port = htons(port);

    if (::inet_pton(AF_INET, bind_address.c_str(), &bind_addr.sin_addr) <= 0) {
        close();
        return false;
    }

    if (::bind(m_fd, reinterpret_cast<struct sockaddr*>(&bind_addr), sizeof(bind_addr)) < 0) {
        close();
        return false;
    }

    return true;
}

void PosixUdpSocketWrapper::close() {
    if (m_fd >= 0) {
        ::close(m_fd);
        m_fd = -1;
    }
}

bool PosixUdpSocketWrapper::wait_readable(int timeout_ms) {
    if (m_fd < 0) {
        return false;
    }

    struct pollfd poll_target{};
    poll_target.fd = m_fd;
    poll_target.events = POLLIN;

    const int poll_result = ::poll(&poll_target, 1, timeout_ms);
    return poll_result > 0 && (poll_target.revents & POLLIN) != 0;
}

SocketRecvResult PosixUdpSocketWrapper::receive(std::uint8_t* buffer, std::size_t buffer_size) {
    SocketRecvResult result;

    struct sockaddr_in sender_addr{};
    socklen_t sender_len = sizeof(sender_addr);

    const ssize_t bytes = ::recvfrom(m_fd, buffer, buffer_size, 0,
                                      reinterpret_cast<struct sockaddr*>(&sender_addr),
                                      &sender_len);
    result.bytes = static_cast<long>(bytes);

    if (bytes < 0) {
        result.error_code = errno;
        result.would_block = (errno == EAGAIN || errno == EWOULDBLOCK);
    }

    return result;
}

}  // namespace tg360::sensing
