// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 5: Caja Negra y Telemetria RLE
// Version: 1.0
// Archivo: tg360_module5_blackbox.cpp
//
// Implementacion determinista, sin asignacion dinamica. El codec RLE
// opera exclusivamente sobre buffers estaticos preasignados. Contenido
// original. Autor / Propiedad: Jose Eduardo Beltran Palacios.
// =============================================================================
#include "tg360_module5_blackbox.hpp"

#include <cmath>

#if defined(TG360_ENABLE_BLACKBOX_BIST)
#include <chrono>
#endif

namespace tg360::sensing {

namespace {

// Identificadores de variable temporal dentro del stream RLE, unicos por
// campo de HistoricalSample (orden arbitrario, definido por este proyecto).
enum class RleFieldId : std::uint8_t {
    TruckVelocity = 0,
    AccelLongitudinal = 1,
    SteeringAngle = 2,
    BrakePressurePct = 3,
    HydraulicPreload = 4,
    TargetPosX = 5,
    TargetPosY = 6,
    TargetPosZ = 7,
    TargetVelX = 8,
    TargetVelY = 9,
    TargetClass = 10,
    TargetConfidence = 11,
};

// Mejora #2: escribe 'len' bytes desde 'source' en 'buffer' en la posicion
// 'offset' UNICAMENTE si hay espacio suficiente. A diferencia de la
// version original, NO avanza 'offset' en caso de falta de espacio (para
// que el estado de 'offset' en cualquier punto de fallo siga
// representando exactamente los bytes REALMENTE escritos, permitiendo un
// early-exit seguro sin dejar el buffer en un estado inconsistente).
inline bool append_raw_checked(std::uint8_t* buffer, std::size_t capacity, std::size_t& offset,
                                const void* source, std::size_t len) {
    if (offset + len > capacity) {
        return false;
    }
    std::memcpy(buffer + offset, source, len);
    offset += len;
    return true;
}

// Codifica por Run-Length Encoding EXACTO (sin cuantizacion) un vector
// temporal de 140 muestras de tipo T. Formato de salida:
// [field_id: u8][encoded_length: u16] seguido de pares
// (valor: T, longitud_de_racha: u16) repetidos. Usado para los 7 campos ya
// discretizados (enteros de escala fija, codigos de clase/confianza), que
// no requieren tolerancia de ruido.
//
// Mejora #2: retorna false en cuanto CUALQUIER escritura falla por falta
// de espacio (early exit), dejando 'offset' en el ultimo punto valido.
template <typename T>
bool rle_encode_field_checked(const T* values, std::size_t count, RleFieldId field_id,
                               std::uint8_t* buffer, std::size_t capacity, std::size_t& offset) {
    const std::uint8_t id_byte = static_cast<std::uint8_t>(field_id);
    if (!append_raw_checked(buffer, capacity, offset, &id_byte, sizeof(id_byte))) {
        return false;
    }

    const std::size_t length_field_offset = offset;
    std::uint16_t placeholder_length = 0;
    if (!append_raw_checked(buffer, capacity, offset, &placeholder_length, sizeof(placeholder_length))) {
        return false;
    }

    const std::size_t data_start_offset = offset;
    std::size_t i = 0;
    while (i < count) {
        const T current_value = values[i];
        std::uint16_t run_length = 1;
        while (i + run_length < count && values[i + run_length] == current_value &&
               run_length < 0xFFFFu) {
            ++run_length;
        }

        if (!append_raw_checked(buffer, capacity, offset, &current_value, sizeof(T))) {
            return false;
        }
        if (!append_raw_checked(buffer, capacity, offset, &run_length, sizeof(run_length))) {
            return false;
        }
        i += run_length;
    }

    const std::uint16_t encoded_length = static_cast<std::uint16_t>(offset - data_start_offset);
    // Este memcpy siempre es seguro: length_field_offset+2 <= data_start_offset
    // <= offset <= capacity, ya garantizado por los append_raw_checked previos.
    std::memcpy(buffer + length_field_offset, &encoded_length, sizeof(encoded_length));
    return true;
}

// Mejora #1 (D-RLE): variante con tolerancia de ruido para campos
// flotantes sujetos a jitter de sensor (posiciones/velocidades del
// objetivo). Una muestra continua la racha actual si su diferencia
// absoluta con el valor ANCLA (la primera muestra de la racha) es menor o
// igual a noise_threshold. El valor almacenado por racha es el ANCLA, no
// un promedio: es una cuantizacion deliberada y acotada (ver nota de
// honestidad forense en el header). Con noise_threshold=0.0f el
// comportamiento es identico al RLE exacto.
template <typename T>
bool rle_encode_field_with_threshold_checked(const T* values, std::size_t count,
                                              RleFieldId field_id, T noise_threshold,
                                              std::uint8_t* buffer, std::size_t capacity,
                                              std::size_t& offset) {
    const std::uint8_t id_byte = static_cast<std::uint8_t>(field_id);
    if (!append_raw_checked(buffer, capacity, offset, &id_byte, sizeof(id_byte))) {
        return false;
    }

    const std::size_t length_field_offset = offset;
    std::uint16_t placeholder_length = 0;
    if (!append_raw_checked(buffer, capacity, offset, &placeholder_length, sizeof(placeholder_length))) {
        return false;
    }

    const std::size_t data_start_offset = offset;
    std::size_t i = 0;
    while (i < count) {
        const T anchor_value = values[i];
        std::uint16_t run_length = 1;
        while (i + run_length < count &&
               std::fabs(static_cast<double>(values[i + run_length]) -
                         static_cast<double>(anchor_value)) <= static_cast<double>(noise_threshold) &&
               run_length < 0xFFFFu) {
            ++run_length;
        }

        if (!append_raw_checked(buffer, capacity, offset, &anchor_value, sizeof(T))) {
            return false;
        }
        if (!append_raw_checked(buffer, capacity, offset, &run_length, sizeof(run_length))) {
            return false;
        }
        i += run_length;
    }

    const std::uint16_t encoded_length = static_cast<std::uint16_t>(offset - data_start_offset);
    std::memcpy(buffer + length_field_offset, &encoded_length, sizeof(encoded_length));
    return true;
}

// Reune las 140 muestras (100 pre + 40 post) de un campo escalar en un
// buffer contiguo temporal, para permitir la codificacion columnar (por
// variable) exigida por el Documento Tecnico 3, S3.1, aun cuando el
// almacenamiento interno es por muestra (array-of-structs).
template <typename T, typename FieldExtractor>
void gather_field(const BlackBoxPayload& payload, FieldExtractor extractor,
                   std::array<T, kTotalSamplesPerVariable>& out) {
    std::size_t idx = 0;
    for (const auto& sample : payload.pre_event_samples) {
        out[idx++] = extractor(sample);
    }
    for (const auto& sample : payload.post_event_samples) {
        out[idx++] = extractor(sample);
    }
}

// Mejora #3: CRC-32 (IEEE 802.3, polinomio reflejado 0xEDB88320), sin
// dependencias de terceros. Tabla de 256 entradas generada una unica vez
// (magic static de C++11, seguro entre hilos).
std::uint32_t crc32_compute(const std::uint8_t* data, std::size_t length) {
    static const std::array<std::uint32_t, 256> table = [] {
        std::array<std::uint32_t, 256> t{};
        for (std::uint32_t i = 0; i < 256; ++i) {
            std::uint32_t c = i;
            for (int k = 0; k < 8; ++k) {
                c = (c & 1u) ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
            }
            t[i] = c;
        }
        return t;
    }();

    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < length; ++i) {
        crc = table[(crc ^ data[i]) & 0xFFu] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}

}  // namespace

bool encode_blackbox_payload_rle(const BlackBoxPayload& payload, const BlackBoxConfig& config,
                                  EncodedBlackBoxRecord& out_record) {
    std::uint8_t* buffer = out_record.data.data();
    const std::size_t capacity = out_record.data.size();
    std::size_t offset = 0;
    bool truncated = false;

    // Copia local mutable del header: se patchean payload_truncated,
    // block_crc y rle_quantization_threshold_m una vez conocido el
    // contenido definitivo, sin modificar el `payload` de entrada (const).
    BlackBoxHeader header_copy = payload.header;
    header_copy.rle_quantization_threshold_m = config.rle_noise_threshold;
    header_copy.payload_truncated = 0;
    header_copy.block_crc = 0;

    const std::size_t header_offset = offset;
    if (!append_raw_checked(buffer, capacity, offset, &header_copy, sizeof(header_copy))) {
        // Caso degenerado: ni el encabezado cupo. No hay registro utilizable.
        out_record.length = 0;
        return false;
    }

    if (!append_raw_checked(buffer, capacity, offset, &payload.airbag_deployment_flags,
                             sizeof(payload.airbag_deployment_flags))) {
        truncated = true;
    }

    static std::array<std::uint16_t, kTotalSamplesPerVariable> truck_velocity_buf;
    static std::array<std::int16_t, kTotalSamplesPerVariable> accel_longitudinal_buf;
    static std::array<std::int16_t, kTotalSamplesPerVariable> steering_angle_buf;
    static std::array<std::uint8_t, kTotalSamplesPerVariable> brake_pressure_buf;
    static std::array<std::uint8_t, kTotalSamplesPerVariable> hydraulic_preload_buf;
    static std::array<float, kTotalSamplesPerVariable> target_pos_x_buf;
    static std::array<float, kTotalSamplesPerVariable> target_pos_y_buf;
    static std::array<float, kTotalSamplesPerVariable> target_pos_z_buf;
    static std::array<float, kTotalSamplesPerVariable> target_vel_x_buf;
    static std::array<float, kTotalSamplesPerVariable> target_vel_y_buf;
    static std::array<std::uint8_t, kTotalSamplesPerVariable> target_class_buf;
    static std::array<std::uint8_t, kTotalSamplesPerVariable> target_confidence_buf;

    gather_field<std::uint16_t>(payload, [](const HistoricalSample& s) { return s.truck_velocity_raw; },
                                 truck_velocity_buf);
    gather_field<std::int16_t>(payload, [](const HistoricalSample& s) { return s.accel_longitudinal; },
                                accel_longitudinal_buf);
    gather_field<std::int16_t>(payload, [](const HistoricalSample& s) { return s.steering_angle; },
                                steering_angle_buf);
    gather_field<std::uint8_t>(payload, [](const HistoricalSample& s) { return s.brake_pressure_pct; },
                                brake_pressure_buf);
    gather_field<std::uint8_t>(payload, [](const HistoricalSample& s) { return s.hydraulic_preload; },
                                hydraulic_preload_buf);
    gather_field<float>(payload, [](const HistoricalSample& s) { return s.target_pos_x; },
                         target_pos_x_buf);
    gather_field<float>(payload, [](const HistoricalSample& s) { return s.target_pos_y; },
                         target_pos_y_buf);
    gather_field<float>(payload, [](const HistoricalSample& s) { return s.target_pos_z; },
                         target_pos_z_buf);
    gather_field<float>(payload, [](const HistoricalSample& s) { return s.target_vel_x; },
                         target_vel_x_buf);
    gather_field<float>(payload, [](const HistoricalSample& s) { return s.target_vel_y; },
                         target_vel_y_buf);
    gather_field<std::uint8_t>(payload, [](const HistoricalSample& s) { return s.target_class; },
                                target_class_buf);
    gather_field<std::uint8_t>(payload, [](const HistoricalSample& s) { return s.target_confidence; },
                                target_confidence_buf);

    // Mejora #2: cada campo se intenta solo si aun no se ha truncado; en
    // cuanto uno falla por falta de espacio, el resto simplemente se omite
    // (early exit), y el bloque parcial ya escrito permanece valido.
    auto try_exact_field = [&](const auto* values, std::size_t count, RleFieldId id) {
        if (truncated) return;
        if (!rle_encode_field_checked(values, count, id, buffer, capacity, offset)) {
            truncated = true;
        }
    };
    auto try_threshold_field = [&](const float* values, std::size_t count, RleFieldId id) {
        if (truncated) return;
        if (!rle_encode_field_with_threshold_checked(values, count, id, config.rle_noise_threshold,
                                                       buffer, capacity, offset)) {
            truncated = true;
        }
    };

    try_exact_field(truck_velocity_buf.data(), truck_velocity_buf.size(), RleFieldId::TruckVelocity);
    try_exact_field(accel_longitudinal_buf.data(), accel_longitudinal_buf.size(),
                     RleFieldId::AccelLongitudinal);
    try_exact_field(steering_angle_buf.data(), steering_angle_buf.size(), RleFieldId::SteeringAngle);
    try_exact_field(brake_pressure_buf.data(), brake_pressure_buf.size(), RleFieldId::BrakePressurePct);
    try_exact_field(hydraulic_preload_buf.data(), hydraulic_preload_buf.size(),
                     RleFieldId::HydraulicPreload);
    try_threshold_field(target_pos_x_buf.data(), target_pos_x_buf.size(), RleFieldId::TargetPosX);
    try_threshold_field(target_pos_y_buf.data(), target_pos_y_buf.size(), RleFieldId::TargetPosY);
    try_threshold_field(target_pos_z_buf.data(), target_pos_z_buf.size(), RleFieldId::TargetPosZ);
    try_threshold_field(target_vel_x_buf.data(), target_vel_x_buf.size(), RleFieldId::TargetVelX);
    try_threshold_field(target_vel_y_buf.data(), target_vel_y_buf.size(), RleFieldId::TargetVelY);
    try_exact_field(target_class_buf.data(), target_class_buf.size(), RleFieldId::TargetClass);
    try_exact_field(target_confidence_buf.data(), target_confidence_buf.size(),
                     RleFieldId::TargetConfidence);

    header_copy.payload_truncated = truncated ? 1 : 0;

    // Mejora #3: CRC-32 sobre todo lo escrito DESPUES del header (airbag +
    // streams RLE), sobre el contenido REALMENTE presente (offset final,
    // que ya refleja el truncamiento si lo hubo).
    const std::size_t crc_region_start = header_offset + sizeof(header_copy);
    if (offset >= crc_region_start) {
        header_copy.block_crc = crc32_compute(buffer + crc_region_start, offset - crc_region_start);
    }

    // Se re-escribe el header ya definitivo (con truncated/crc/threshold)
    // en su posicion original. Siempre cabe: ya se escribio exitosamente
    // antes con el mismo tamano.
    std::memcpy(buffer + header_offset, &header_copy, sizeof(header_copy));

    out_record.length = offset;
    out_record.event_id = header_copy.event_id;
    out_record.activation_type = static_cast<BlackBoxActivationType>(header_copy.activation_type);
    out_record.payload_truncated = truncated;

    return true;
}

BlackBoxRecorderModule::BlackBoxRecorderModule(const BlackBoxConfig& config,
                                                BlackBoxTriggerBus& trigger_bus,
                                                const HostSpeedTelemetry& host_speed_source,
                                                const GpsTelemetry& gps_source,
                                                NonVolatileEventStorageInterface& storage,
                                                TelemetryUplinkInterface& uplink,
                                                HardwareSecurityModuleInterface& hsm)
    : m_config(config),
      m_trigger_bus(trigger_bus),
      m_host_speed_source(host_speed_source),
      m_gps_source(gps_source),
      m_storage(storage),
      m_uplink(uplink),
      m_hsm(hsm) {}

void BlackBoxRecorderModule::insert_into_ring_buffer(const HistoricalSample& sample) {
    m_ring_buffer[m_ring_head] = sample;
    m_ring_head = (m_ring_head + 1) % kPreEventSampleCount;
    if (m_ring_count < kPreEventSampleCount) {
        ++m_ring_count;
    }
}

std::uint32_t BlackBoxRecorderModule::compute_event_id(const BlackBoxTriggerEvent& trigger,
                                                        std::uint64_t current_timestamp_ns) const {
    // Hash deterministico simple (FNV-1a de 32 bits) sobre los campos que
    // identifican univocamente el evento. No requiere dependencias
    // externas de criptografia; su unico proposito es un identificador
    // reproducible, no seguridad criptografica (para eso esta el HSM,
    // mejora #4).
    std::uint32_t hash = 2166136261u;
    auto mix = [&hash](std::uint32_t value) {
        hash ^= value;
        hash *= 16777619u;
    };
    mix(static_cast<std::uint32_t>(current_timestamp_ns & 0xFFFFFFFFu));
    mix(static_cast<std::uint32_t>((current_timestamp_ns >> 32) & 0xFFFFFFFFu));
    mix(static_cast<std::uint32_t>(trigger.causing_target_id));
    mix(static_cast<std::uint32_t>(trigger.activation_type));
    return hash;
}

void BlackBoxRecorderModule::sign_record(EncodedBlackBoxRecord& record) {
    record.signed_successfully = m_hsm.sign_block(record.data.data(), record.length, record.signature,
                                                   record.signature_length);
    if (record.signed_successfully) {
        m_health.signatures_ok.fetch_add(1, std::memory_order_relaxed);
    } else {
        m_health.signatures_failed.fetch_add(1, std::memory_order_relaxed);
        // Fail-open deliberado: un fallo de firma NO debe impedir que el
        // registro forense se almacene/transmita. Un bloque forense sin
        // firma sigue siendo mejor que ningun bloque; `signed_successfully`
        // queda en false para que cualquier consumidor aguas abajo sepa
        // que la autenticidad de ESTE bloque en particular no pudo
        // verificarse criptograficamente.
    }
}

void BlackBoxRecorderModule::add_to_uplink_retry_queue(const EncodedBlackBoxRecord& record) {
    for (auto& slot : m_uplink_retry_queue) {
        if (!slot.in_use) {
            slot.in_use = true;
            slot.record = record;
            return;
        }
    }

    // Mejora #6: cola llena (ya hay kUplinkRetryQueueCapacity=3 eventos
    // pendientes). Se desaloja el MAS ANTIGUO (indice 0, por construccion
    // de este arreglo pequeno con desplazamiento FIFO) para conservar
    // siempre "los ultimos 3" pendientes, tal como especifica la mejora.
    m_health.uplink_retry_queue_evictions.fetch_add(1, std::memory_order_relaxed);
    for (std::size_t i = 0; i + 1 < m_uplink_retry_queue.size(); ++i) {
        m_uplink_retry_queue[i] = m_uplink_retry_queue[i + 1];
    }
    m_uplink_retry_queue.back().in_use = true;
    m_uplink_retry_queue.back().record = record;
}

void BlackBoxRecorderModule::retry_pending_uplinks() {
    for (auto& slot : m_uplink_retry_queue) {
        if (!slot.in_use) {
            continue;
        }
        if (m_uplink.enqueue_event_for_uplink(slot.record)) {
            slot.in_use = false;
            m_health.uplink_retries_ok.fetch_add(1, std::memory_order_relaxed);
        }
        // Si sigue fallando (sin cobertura), permanece en la cola para el
        // proximo ciclo.
    }
}

void BlackBoxRecorderModule::dispatch_to_uplink(const EncodedBlackBoxRecord& record) {
    bool ok = false;

    if (m_config.enable_uplink_fragmentation && record.length > m_config.fragment_payload_max_bytes) {
        // Mejora #7: fragmentacion binaria para enlaces de MTU estricto.
        // Semantica todo-o-nada para efectos de reintento: si CUALQUIER
        // fragmento falla, el envio completo se considera fallido y el
        // registro COMPLETO (sin fragmentar) se reintenta como unidad en
        // el proximo ciclo disponible via la cola de reintento (mejora
        // #6), en lugar de llevar contabilidad de exito parcial por
        // fragmento individual.
        const std::size_t fragment_size = m_config.fragment_payload_max_bytes;
        const std::size_t total_fragments =
            (record.length + fragment_size - 1) / fragment_size;

        bool all_ok = true;
        for (std::size_t frag_idx = 0; frag_idx < total_fragments; ++frag_idx) {
            UplinkFragment fragment{};
            fragment.header.event_id = record.event_id;
            fragment.header.fragment_index = static_cast<std::uint16_t>(frag_idx);
            fragment.header.total_fragments = static_cast<std::uint16_t>(total_fragments);

            const std::size_t start = frag_idx * fragment_size;
            const std::size_t remaining = record.length - start;
            fragment.payload_length = std::min(remaining, fragment.payload.size());
            std::memcpy(fragment.payload.data(), record.data.data() + start, fragment.payload_length);

            if (m_uplink.enqueue_fragment_for_uplink(fragment)) {
                m_health.fragments_sent_ok.fetch_add(1, std::memory_order_relaxed);
            } else {
                m_health.fragments_send_failed.fetch_add(1, std::memory_order_relaxed);
                all_ok = false;
                break; // Early exit: no tiene sentido seguir enviando el resto.
            }
        }
        ok = all_ok;
    } else {
        ok = m_uplink.enqueue_event_for_uplink(record);
    }

    if (ok) {
        m_health.uplink_enqueued_ok.fetch_add(1, std::memory_order_relaxed);
    } else {
        m_health.uplink_enqueue_failed.fetch_add(1, std::memory_order_relaxed);
        add_to_uplink_retry_queue(record);
    }
}

void BlackBoxRecorderModule::start_capture(const BlackBoxTriggerEvent& trigger,
                                            std::uint64_t current_timestamp_ns) {
    m_active_payload = BlackBoxPayload{};

    m_active_payload.header.unix_timestamp_us = current_timestamp_ns / 1000ull;
    m_active_payload.header.event_id = compute_event_id(trigger, current_timestamp_ns);

    const GpsFixSample gps = m_gps_source.read();
    m_active_payload.header.gps_latitude = gps.latitude;
    m_active_payload.header.gps_longitude = gps.longitude;

    m_active_payload.header.activation_velocity = m_host_speed_source.read() * 3.6f; // km/h
    m_active_payload.header.activation_ttc = trigger.ttc_at_trigger_seconds;
    m_active_payload.header.activation_type = static_cast<std::uint8_t>(trigger.activation_type);

    // Se vuelca el buffer de anillo en orden cronologico (del mas antiguo
    // al mas reciente) hacia el arreglo pre-evento del payload.
    for (std::size_t i = 0; i < kPreEventSampleCount; ++i) {
        if (i < m_ring_count) {
            const std::size_t oldest_index =
                (m_ring_head + kPreEventSampleCount - m_ring_count + i) % kPreEventSampleCount;
            m_active_payload.pre_event_samples[i] = m_ring_buffer[oldest_index];
        }
        // Si aun no hay 100 muestras de historial (arranque del sistema),
        // las posiciones restantes quedan en su valor por defecto
        // (HistoricalSample{}), documentado como limitacion de arranque.
    }

    m_post_event_index = 0;
    m_state = BlackBoxCaptureState::CapturingPost;

    // Mejora #5: estrategia de guardado en dos fases ("dying gasp"). Fase
    // 1 (instantanea): se congela y escribe DE INMEDIATO el buffer
    // pre-evento (que ya esta completo en RAM en este preciso instante),
    // sin esperar los 2.0 s de la ventana post-evento. Si la bateria
    // principal se destruye durante ese intervalo (impacto severo), al
    // menos el historial pre-evento ya quedo a salvo en flash.
    if (m_config.enable_two_phase_dying_gasp) {
        EncodedBlackBoxRecord phase1_record{};
        m_active_payload.header.capture_phase = 1;
        if (encode_blackbox_payload_rle(m_active_payload, m_config, phase1_record)) {
            phase1_record.is_partial_pre_event_only = true;
            sign_record(phase1_record);

            if (m_storage.store_event(phase1_record)) {
                m_health.phase1_dying_gasp_writes_ok.fetch_add(1, std::memory_order_relaxed);
            } else {
                m_health.phase1_dying_gasp_writes_failed.fetch_add(1, std::memory_order_relaxed);
            }
            // Intento de mejor esfuerzo tambien por radio: si hay
            // cobertura en ese instante, tanto mejor, pero no es el canal
            // primario de supervivencia ante perdida de energia (por eso
            // la Fase 1 prioriza la escritura local sincronica primero).
            dispatch_to_uplink(phase1_record);
        }
        // Se restaura capture_phase=2 para que el bloque de Fase 2
        // (finalize_and_dispatch) se marque correctamente como completo.
        m_active_payload.header.capture_phase = 2;
    }
}

void BlackBoxRecorderModule::notify_airbag_deployment_flags(std::uint8_t flags) {
    if (m_state == BlackBoxCaptureState::CapturingPost) {
        m_active_payload.airbag_deployment_flags = flags;
    }
}

void BlackBoxRecorderModule::finalize_and_dispatch() {
    EncodedBlackBoxRecord record{};

    if (encode_blackbox_payload_rle(m_active_payload, m_config, record)) {
        if (record.payload_truncated) {
            m_health.payloads_truncated.fetch_add(1, std::memory_order_relaxed);
        }

        sign_record(record);

        if (m_storage.store_event(record)) {
            m_health.storage_writes_ok.fetch_add(1, std::memory_order_relaxed);
        } else {
            m_health.storage_writes_failed.fetch_add(1, std::memory_order_relaxed);
        }

        dispatch_to_uplink(record);
    }

    m_health.captures_completed.fetch_add(1, std::memory_order_relaxed);
    m_state = BlackBoxCaptureState::Idle;
}

void BlackBoxRecorderModule::tick(const HistoricalSample& current_cycle_sample,
                                   std::uint64_t current_timestamp_ns) {
    // Mejora #6: se intenta primero drenar la cola de reintento de subida
    // antes de procesar cualquier logica nueva de este ciclo.
    retry_pending_uplinks();

    const bool was_capturing_before = (m_state == BlackBoxCaptureState::CapturingPost);

    // El buffer de anillo pre-evento se alimenta siempre, incluso durante
    // una captura en curso, para no perder continuidad de historial ante
    // el siguiente evento.
    insert_into_ring_buffer(current_cycle_sample);

    if (was_capturing_before) {
        m_active_payload.post_event_samples[m_post_event_index] = current_cycle_sample;
        ++m_post_event_index;
        if (m_post_event_index >= kPostEventSampleCount) {
            finalize_and_dispatch();
        }
    }

    BlackBoxTriggerEvent trigger{};
    while (m_trigger_bus.pop(trigger)) {
        m_health.triggers_received.fetch_add(1, std::memory_order_relaxed);

        if (m_state == BlackBoxCaptureState::CapturingPost) {
            // Captura ya en curso: el disparo adicional se ignora para
            // preservar la integridad de la ventana en construccion.
            m_health.triggers_ignored_capture_in_progress.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        start_capture(trigger, current_timestamp_ns);
    }
}

#if defined(TG360_ENABLE_BLACKBOX_BIST)
BlackBoxSelfTestResult BlackBoxRecorderModule::execute_blackbox_self_test() {
    // Mejora #8: disparo artificial minimo, aislado del estado real de
    // captura (usa un payload local propio, no m_active_payload), para no
    // interferir con una captura genuina que pudiera estar en curso.
    BlackBoxSelfTestResult result{};

    BlackBoxPayload synthetic_payload{};
    synthetic_payload.header.event_id = 0xFFFFFFFFu; // Marca reconocible de autotest
    synthetic_payload.header.activation_type =
        static_cast<std::uint8_t>(BlackBoxActivationType::RedBraking);

    EncodedBlackBoxRecord synthetic_record{};
    if (!encode_blackbox_payload_rle(synthetic_payload, m_config, synthetic_record)) {
        return result; // passed queda en false: ni la codificacion sintetica funciono.
    }

    const auto storage_start = std::chrono::steady_clock::now();
    result.storage_call_returned_ok = m_storage.store_event(synthetic_record);
    const auto storage_end = std::chrono::steady_clock::now();
    result.storage_latency_ms =
        std::chrono::duration<double, std::milli>(storage_end - storage_start).count();
    result.storage_within_latency_budget =
        result.storage_latency_ms <= m_config.bist_max_acceptable_latency_ms;

    const auto uplink_start = std::chrono::steady_clock::now();
    result.uplink_call_returned_ok = m_uplink.enqueue_event_for_uplink(synthetic_record);
    const auto uplink_end = std::chrono::steady_clock::now();
    result.uplink_latency_ms =
        std::chrono::duration<double, std::milli>(uplink_end - uplink_start).count();
    result.uplink_within_latency_budget =
        result.uplink_latency_ms <= m_config.bist_max_acceptable_latency_ms;

    // NOTA: no se exige result.uplink_call_returned_ok para "passed", ya
    // que una falta de cobertura celular en el momento del autotest es una
    // condicion de red esperable, no una falla del propio Modulo 5 (el
    // camino de reintento, mejora #6, existe precisamente para cubrir ese
    // caso). Si se desea una prueba de conformidad mas estricta que
    // tambien exija cobertura de red, el llamante puede inspeccionar
    // result.uplink_call_returned_ok directamente.
    result.passed = result.storage_call_returned_ok && result.storage_within_latency_budget &&
                     result.uplink_within_latency_budget;

    return result;
}
#endif

}  // namespace tg360::sensing
