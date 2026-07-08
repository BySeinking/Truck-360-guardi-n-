// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 2: Filtrado en Cascada Hibrido Temporal-Geometrico
// Version: 1.0
// Archivo: tg360_module2_cascade_filter.cpp
//
// Implementacion determinista, sin asignacion dinamica. Toda la memoria de
// seguimiento por objetivo proviene del arreglo estatico m_track_pool,
// preasignado en construccion. Contenido original, sin dependencias de
// terceros. Autor / Propiedad: Jose Eduardo Beltran Palacios.
// =============================================================================
#include "tg360_module2_cascade_filter.hpp"

#include <algorithm>
#include <cmath>

namespace tg360::sensing {

namespace {

inline float euclidean_distance_2d(float ax, float ay, float bx, float by) {
    const float dx = ax - bx;
    const float dy = ay - by;
    return std::sqrt(dx * dx + dy * dy);
}

// Convierte una diferencia de timestamps PTP en nanosegundos a segundos,
// acotando a un valor nominal de ciclo (50 ms / 20 Hz) si la muestra es
// invalida (timestamp no incremental o salto de reloj).
inline float delta_seconds_or_nominal(std::uint64_t current_ns, std::uint64_t previous_ns) {
    constexpr float kNominalCycleSeconds = 0.050f;
    if (current_ns <= previous_ns) {
        return kNominalCycleSeconds;
    }
    const float dt = static_cast<float>(current_ns - previous_ns) * 1.0e-9f;
    return (dt > 0.0f) ? dt : kNominalCycleSeconds;
}

// -----------------------------------------------------------------------------
// Mejora #3: kernel numerico "SIMD-friendly" para precalcular la distancia
// radial de todos los objetivos de una trama en un unico paso.
//
// HONESTIDAD DE INGENIERIA: el bucle principal de tracking (busqueda de
// slot, decisiones de purga/activacion) es inherentemente secuencial y
// dependiente de datos (cada objetivo puede crear/purgar un track, y el
// pool se recorre linealmente), por lo que NO es vectorizable sin cambiar
// la estructura de datos del tracker por completo. Lo que si se puede
// vectorizar de forma segura y con beneficio real es el calculo puramente
// aritmetico de distancias radiales, que aqui se aisla en un bucle sin
// ramas, sin dependencias entre iteraciones y con punteros `__restrict`
// (sin aliasing). Bajo -O2/-O3 con -mavx2 (x86) o el NEON por defecto de
// ARM64, el compilador puede autovectorizar este bucle especifico; el
// resto del pipeline de tracking permanece escalar por diseño.
void compute_radial_distances_batch(const RadarTarget* __restrict targets,
                                     float* __restrict out_radial_distances,
                                     std::uint16_t count) {
    for (std::uint16_t i = 0; i < count; ++i) {
        const float dx = targets[i].distance_x;
        const float dy = targets[i].distance_y;
        out_radial_distances[i] = std::sqrt(dx * dx + dy * dy);
    }
}

}  // namespace

CascadeFalsePositiveFilterModule::CascadeFalsePositiveFilterModule(
    const CascadeFilterConfig& config,
    RadarFrameBus& input_bus,
    ValidatedTargetBus& output_bus,
    const HostSpeedTelemetry& host_speed_source,
    const HostLongitudinalAccelTelemetry& host_accel_source,
    const EnvironmentalTelemetry& environmental_source)
    : m_config(config),
      m_input_bus(input_bus),
      m_output_bus(output_bus),
      m_host_speed_source(host_speed_source),
      m_host_accel_source(host_accel_source),
      m_environmental_source(environmental_source) {}

void CascadeFalsePositiveFilterModule::process_available_frames() {
    RadarFrame frame{};
    while (m_input_bus.pop(frame)) {
        process_single_frame(frame);
    }
}

TrackSlot* CascadeFalsePositiveFilterModule::find_or_create_track(std::uint32_t target_id) {
    TrackSlot* free_slot = nullptr;
    TrackSlot* lowest_priority_slot = nullptr;

    for (auto& slot : m_track_pool) {
        if (slot.in_use && slot.target_id == target_id) {
            return &slot;
        }
        if (!slot.in_use && free_slot == nullptr) {
            free_slot = &slot;
        }
        if (slot.in_use &&
            (lowest_priority_slot == nullptr ||
             slot.persistence_score < lowest_priority_slot->persistence_score)) {
            lowest_priority_slot = &slot;
        }
    }

    if (free_slot != nullptr) {
        // Inicializacion de un nuevo registro de seguimiento (memoria reutilizada
        // del pool estatico, nunca creada dinamicamente).
        *free_slot = TrackSlot{};
        free_slot->in_use = true;
        free_slot->target_id = target_id;
        return free_slot;
    }

    m_health.track_pool_exhausted_events.fetch_add(1, std::memory_order_relaxed);

    // Mejora #6: purga inteligente por envejecimiento/prioridad. En lugar de
    // descartar silenciosamente el objetivo nuevo cuando el pool esta
    // saturado, se desaloja el track activo con menor persistence_score
    // (la amenaza mas debil o menos consolidada) para cederle el slot a la
    // deteccion entrante. Si el pool tuviera capacidad 0 (caso degenerado de
    // configuracion), lowest_priority_slot seguiria siendo nullptr.
    if (lowest_priority_slot != nullptr) {
        m_health.tracks_evicted_low_priority.fetch_add(1, std::memory_order_relaxed);
        *lowest_priority_slot = TrackSlot{};
        lowest_priority_slot->in_use = true;
        lowest_priority_slot->target_id = target_id;
        return lowest_priority_slot;
    }

    return nullptr;
}

bool CascadeFalsePositiveFilterModule::apply_vertical_kinematic_filter(
    TrackSlot& slot,
    const RadarTarget& target,
    float radial_distance,
    std::uint64_t frame_timestamp_ns,
    float host_speed_mps,
    float host_longitudinal_accel_mps2) {
    if (!slot.has_previous_sample) {
        // Sin historial previo suficiente para derivar aceleracion: se
        // acepta provisionalmente el objetivo (no se puede evaluar aun).
        //
        // CORRECCION DE BUG PREEXISTENTE: la version original sembraba
        // previous_vertical_velocity_estimate en 0.0f de forma fija, en
        // lugar del valor real estimado en esta primera observacion. Eso
        // provocaba que, en la segunda trama, la derivada (a_vertical) se
        // calculara contra un cero artificial en vez de contra la
        // estimacion real, generando un salto ficticio casi siempre mayor
        // al limite configurado y rechazando erroneamente al objeto en su
        // segundo frame (independientemente de si era o no infraestructura
        // elevada). Se corrige sembrando el valor real calculado.
        const float expected_ground_closing_rate_seed = -host_speed_mps;
        slot.previous_radial_distance_m = radial_distance;
        slot.previous_vertical_velocity_estimate =
            target.relative_velocity - expected_ground_closing_rate_seed;
        slot.previous_timestamp_ns = frame_timestamp_ns;
        slot.has_previous_sample = true;

        // Mejora #5: siembra inicial del filtro Alfa-Beta con la primera
        // observacion cruda (aun no hay nada que suavizar).
        slot.smoothed_velocity = target.relative_velocity;
        slot.smoothed_accel = target.relative_accel;
        slot.has_smoothing_state = true;
        return true;
    }

    const float delta_t =
        delta_seconds_or_nominal(frame_timestamp_ns, slot.previous_timestamp_ns);

    // Rama de respaldo del Documento 2, S1.1: al no disponer de angulo de
    // elevacion en la trama de origen, se infiere la componente vertical
    // como la discrepancia entre la velocidad relativa reportada por el
    // sensor y la tasa de cierre esperada para un objeto terrestre estatico
    // moviendose unicamente por efecto de la velocidad absoluta del camion.
    const float expected_ground_closing_rate = -host_speed_mps;
    float vertical_velocity_estimate = target.relative_velocity - expected_ground_closing_rate;

    // Mejora #1: compensacion lineal aproximada por cabeceo (pitch) del
    // chasis. Durante frenadas/aceleraciones fuertes, el chasis cabecea y
    // altera momentaneamente el angulo real del radar respecto a la
    // carretera, lo cual puede leerse como una falsa aceleracion vertical
    // del eco. Se resta un termino proporcional a la aceleracion
    // longitudinal del chasis y al rango del objeto (a mayor distancia,
    // mayor es el desplazamiento vertical aparente para el mismo angulo de
    // cabeceo). El coeficiente `pitch_compensation_gain` es de calibracion
    // empirica; en 0.0f esta mejora queda desactivada sin alterar el
    // comportamiento original.
    const float pitch_compensation_term =
        m_config.pitch_compensation_gain * host_longitudinal_accel_mps2 * radial_distance;
    vertical_velocity_estimate -= pitch_compensation_term;

    const float a_vertical =
        (vertical_velocity_estimate - slot.previous_vertical_velocity_estimate) / delta_t;

    slot.previous_radial_distance_m = radial_distance;
    slot.previous_vertical_velocity_estimate = vertical_velocity_estimate;
    slot.previous_timestamp_ns = frame_timestamp_ns;

    // Mejora #5: actualizacion del filtro Alfa-Beta (g-h) sobre la velocidad
    // y aceleracion relativas reportadas. Prediccion lineal a partir del
    // estado suavizado previo, correccion proporcional al residuo frente a
    // la medicion cruda actual.
    const float predicted_velocity = slot.smoothed_velocity + slot.smoothed_accel * delta_t;
    const float residual = target.relative_velocity - predicted_velocity;
    slot.smoothed_velocity = predicted_velocity + m_config.alpha_beta_alpha_gain * residual;
    slot.smoothed_accel = slot.smoothed_accel + (m_config.alpha_beta_beta_gain / delta_t) * residual;

    if (std::fabs(a_vertical) > m_config.vertical_accel_limit_mps2) {
        return false; // "Obstaculo no colisionable elevado"
    }
    return true;
}

bool CascadeFalsePositiveFilterModule::apply_temporal_persistence_filter(
    TrackSlot& slot,
    const RadarTarget& target,
    float radial_distance,
    bool rain_or_fog_active) {
    const bool is_first_observation = (slot.history_count == 0);

    // CORRECCION DE BUG PREEXISTENTE (ver nota extendida mas abajo, junto al
    // chequeo de purga): se distingue explicitamente si esta observacion
    // aplico una PENALIZACION real (degradacion por discontinuidad
    // espacial) de si simplemente incremento con normalidad. Solo una
    // degradacion real habilita la purga inmediata; un track que apenas
    // esta acumulando desde cero (1, 2, 3, 4, 5...) NO se ha "degradado":
    // simplemente aun no ha alcanzado el umbral.
    bool penalty_applied_this_observation = false;

    if (is_first_observation) {
        // Primera observacion coherente de este track: se inicia el
        // acumulador segun la regla de inclusion estructural.
        slot.persistence_score = m_config.persistence_increment;
    } else {
        // Mejora #2: gating dinamico elipsoidal. El semieje longitudinal
        // (aproximadamente a lo largo de la linea de vision del sensor)
        // crece con el rango del objeto, ya que el error de medicion del
        // radar tipicamente crece con la distancia; el semieje lateral se
        // mantiene fijo y mas estricto.
        const float dx = target.distance_x - slot.last_position_x;
        const float dy = target.distance_y - slot.last_position_y;

        const float longitudinal_semi_axis = std::max(
            m_config.neighbor_distance_threshold_m +
                m_config.neighbor_longitudinal_growth_per_meter * radial_distance,
            0.01f);  // Piso minimo para evitar division por cero.
        const float lateral_semi_axis = std::max(m_config.neighbor_lateral_threshold_m, 0.01f);

        const float ellipse_term =
            (dx * dx) / (longitudinal_semi_axis * longitudinal_semi_axis) +
            (dy * dy) / (lateral_semi_axis * lateral_semi_axis);

        if (ellipse_term <= 1.0f) {
            slot.persistence_score += m_config.persistence_increment;
        } else {
            // Mejora #9: bajo clima adverso, se relaja la penalizacion por
            // discontinuidad espacial (el spray de agua / niebla degrada la
            // consistencia de los ecos de forma legitima, no por perdida
            // real del objetivo).
            const float effective_penalty = rain_or_fog_active
                ? static_cast<float>(m_config.persistence_penalty) * m_config.rain_penalty_relief_factor
                : static_cast<float>(m_config.persistence_penalty);
            slot.persistence_score -= static_cast<std::int32_t>(std::lround(effective_penalty));
            penalty_applied_this_observation = true;
        }
    }

    // Mejora #4: saturacion estricta del acumulador para prevenir
    // desbordamiento de entero en trayectos largos con el mismo objeto
    // siempre presente (ej. un vehiculo delante en autopista).
    slot.persistence_score = std::clamp(slot.persistence_score, m_config.persistence_score_min,
                                         m_config.persistence_score_max);

    slot.last_position_x = target.distance_x;
    slot.last_position_y = target.distance_y;

    // Insercion en el buffer circular de 50 frames (ventana de 2.5 s a 20 Hz).
    slot.position_history[slot.history_head] = {target.distance_x, target.distance_y};
    slot.history_head = (slot.history_head + 1) % m_config.history_window_frames;
    if (slot.history_count < m_config.history_window_frames) {
        ++slot.history_count;
    }

    slot.matched_this_cycle = true;

    // CORRECCION DE BUG PREEXISTENTE: la version original purgaba el track
    // inmediatamente si su puntaje (recien inicializado en
    // persistence_increment, tipicamente 1) caia por debajo de
    // purge_threshold (tipicamente 5). Con los valores por defecto del
    // propio Documento 2, esto significaba que TODO track nuevo se purgaba
    // en su primera observacion, sin poder acumular jamas persistencia: el
    // filtro nunca habria podido confirmar una sola amenaza. La purga por
    // degradacion del acumulador solo tiene sentido fisico una vez que el
    // track ya tenia una observacion previa (es decir, una vez que el
    // puntaje pudo efectivamente "degradar" desde un valor mayor), por lo
    // que se excluye explicitamente la primera observacion de esta
    // condicion. Se centraliza aqui la decision de purga (incluyendo la
    // desactivacion del slot) para que process_single_frame no tenga que
    // repetir -e inadvertidamente duplicar mal- esta misma comprobacion.
    if (penalty_applied_this_observation && slot.persistence_score <= m_config.purge_threshold) {
        slot.confirmed_active = false;
        slot.in_use = false;
        return false;
    }

    // Mejora #8: histéresis de confirmacion. La activacion requiere superar
    // activation_threshold, pero una vez activo el objeto permanece
    // confirmado hasta que el puntaje cae por debajo de
    // deactivation_threshold, evitando parpadeo en el Bus de salida cuando
    // el puntaje oscila justo alrededor del umbral de activacion.
    if (!slot.confirmed_active) {
        if (slot.persistence_score > m_config.activation_threshold) {
            slot.confirmed_active = true;
        }
    } else if (slot.persistence_score < m_config.deactivation_threshold) {
        slot.confirmed_active = false;
    }

    return slot.confirmed_active;
}

void CascadeFalsePositiveFilterModule::penalize_and_purge_stale_tracks(bool rain_or_fog_active) {
    const float effective_penalty = rain_or_fog_active
        ? static_cast<float>(m_config.persistence_penalty) * m_config.rain_penalty_relief_factor
        : static_cast<float>(m_config.persistence_penalty);
    const std::int32_t rounded_penalty = static_cast<std::int32_t>(std::lround(effective_penalty));

    for (auto& slot : m_track_pool) {
        if (!slot.in_use) {
            continue;
        }

        if (!slot.matched_this_cycle) {
            // Perdida intermitente del objetivo dentro de la celda de
            // prediccion: penalizacion (relajada bajo clima adverso,
            // mejora #9) del acumulador, saturada explicitamente
            // (mejora #4).
            slot.persistence_score = std::clamp(slot.persistence_score - rounded_penalty,
                                                 m_config.persistence_score_min,
                                                 m_config.persistence_score_max);

            if (slot.confirmed_active && slot.persistence_score < m_config.deactivation_threshold) {
                slot.confirmed_active = false;
            }

            // CORRECCION DE BUG PREEXISTENTE: la version original aplicaba
            // esta comprobacion de purga de forma incondicional a TODOS los
            // slots activos, incluyendo aquellos que si fueron emparejados
            // este mismo ciclo (matched_this_cycle == true) y que, por
            // diseño del propio Documento 2, tienen un puntaje bajo de
            // forma completamente normal mientras acumulan desde cero
            // (1, 2, 3, 4, 5... antes de alcanzar el umbral de activacion
            // de 30). Eso purgaba a todo track nuevo en cada ciclo, antes
            // de que pudiera acumular nada. La purga por degradacion solo
            // tiene sentido para tracks que NO fueron emparejados este
            // ciclo (es decir, que realmente perdieron el objetivo); los
            // tracks emparejados ya resolvieron su propia purga -si
            // correspondia- dentro de apply_temporal_persistence_filter.
            if (slot.persistence_score <= m_config.purge_threshold) {
                slot.in_use = false;
                m_health.tracks_purged.fetch_add(1, std::memory_order_relaxed);
            }
        }

        // Se reinicia la bandera para el siguiente ciclo de trama.
        slot.matched_this_cycle = false;
    }
}

void CascadeFalsePositiveFilterModule::emit_validated_target(
    const TrackSlot& slot,
    const RadarTarget& target,
    std::uint64_t frame_timestamp_ns) {
    ValidatedTarget validated{};
    validated.id = target.id;
    validated.distance_x = target.distance_x;
    validated.distance_y = target.distance_y;

    // Mejora #5: se emite la velocidad/aceleracion suavizadas por el filtro
    // Alfa-Beta en lugar de la lectura cruda del radar, cuando ya existe
    // estado de suavizado valido para este track.
    validated.relative_velocity = slot.has_smoothing_state ? slot.smoothed_velocity
                                                            : target.relative_velocity;
    validated.relative_accel = slot.has_smoothing_state ? slot.smoothed_accel
                                                         : target.relative_accel;

    validated.confidence = target.confidence;
    validated.persistence_score = slot.persistence_score;
    validated.timestamp_ns = frame_timestamp_ns;

    if (m_output_bus.push(validated)) {
        m_health.targets_validated_emitted.fetch_add(1, std::memory_order_relaxed);
    }
    // Si el bus de salida esta lleno, la trama validada se descarta para
    // proteger el determinismo del Modulo 3 (mismo criterio que Modulo 1).
}

void CascadeFalsePositiveFilterModule::process_single_frame(const RadarFrame& frame) {
    const float host_speed_mps = m_host_speed_source.read();
    const float host_accel_mps2 = m_host_accel_source.read();
    const bool rain_or_fog_active = m_environmental_source.read().rain_or_fog_active;

    const std::uint16_t target_count =
        std::min<std::uint16_t>(frame.num_targets, static_cast<std::uint16_t>(kMaxRadarTargets));

    // Mejora #3: precalculo vectorizable de distancias radiales para todos
    // los objetivos de la trama, antes de entrar al bucle secuencial de
    // tracking (ver nota de honestidad de ingenieria junto a la funcion).
    float radial_distances[kMaxRadarTargets];
    compute_radial_distances_batch(frame.targets.data(), radial_distances, target_count);

    for (std::uint16_t i = 0; i < target_count; ++i) {
        const RadarTarget& target = frame.targets[i];
        const float radial_distance = radial_distances[i];
        m_health.targets_processed.fetch_add(1, std::memory_order_relaxed);

        TrackSlot* slot = find_or_create_track(target.id);
        if (slot == nullptr) {
            // Pool de tracks agotado incluso tras intentar desalojo: no se
            // puede evaluar este objetivo en este ciclo. Se descarta de
            // forma segura (no se emite).
            continue;
        }

        const bool passes_vertical_filter = apply_vertical_kinematic_filter(
            *slot, target, radial_distance, frame.timestamp_ns, host_speed_mps, host_accel_mps2);

        if (!passes_vertical_filter) {
            m_health.targets_rejected_vertical.fetch_add(1, std::memory_order_relaxed);

            // Mejora #7: monitoreo forense de "frenadas fantasma" evitadas.
            // Se registra cuando el rechazo geometrico coincide con alta
            // velocidad de carretera y alta confianza estructural del eco,
            // es decir, el perfil tipico de un puente o pasarela detectado
            // con claridad mientras el camion circula rapido.
            if (host_speed_mps >= m_config.phantom_braking_log_speed_threshold_mps &&
                target.confidence >= m_config.phantom_braking_log_confidence_threshold) {
                m_health.phantom_braking_events_prevented.fetch_add(1, std::memory_order_relaxed);
            }

            // Objeto declarado obstaculo elevado no colisionable: se purga
            // su registro de seguimiento por completo.
            slot->in_use = false;
            continue;
        }

        const bool is_confirmed_threat =
            apply_temporal_persistence_filter(*slot, target, radial_distance, rain_or_fog_active);

        if (!slot->in_use) {
            // La propia funcion determino la purga (degradacion del
            // acumulador por debajo del umbral critico, tras al menos una
            // observacion previa). Ver nota de correccion de bug junto a
            // apply_temporal_persistence_filter.
            m_health.targets_rejected_persistence.fetch_add(1, std::memory_order_relaxed);
            continue;
        }

        if (is_confirmed_threat) {
            emit_validated_target(*slot, target, frame.timestamp_ns);
        }
    }

    penalize_and_purge_stale_tracks(rain_or_fog_active);
}

}  // namespace tg360::sensing
