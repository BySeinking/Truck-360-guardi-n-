// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 3: Nucleo de Calculo TTC Multicapa
// Version: 1.0
// Archivo: tg360_module3_ttc_core.cpp
//
// Implementacion determinista, sin asignacion dinamica ni estado mutable
// compartido fuera de los primitivos de telemetria inyectados. Contenido
// original. Autor / Propiedad: Jose Eduardo Beltran Palacios.
// =============================================================================
#include "tg360_module3_ttc_core.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

namespace tg360::sensing {

namespace {

inline constexpr float kMetersPerSecondToKmh = 3.6f;

inline constexpr int zone_severity(CollisionZone zone) {
    return static_cast<int>(zone);  // Green=0 < Yellow=1 < Red=2
}

}  // namespace

TTCMultilayerCoreModule::TTCMultilayerCoreModule(
    const TTCCoreConfig& config,
    ValidatedTargetBus& input_bus,
    DecisionZoneBus& output_bus,
    const HostSpeedTelemetry& host_speed_source,
    const EnvironmentalTelemetry& environment_source,
    const RoadGradeTelemetry& road_grade_source,
    const TargetClassificationSource& classification_source)
    : m_config(config),
      m_input_bus(input_bus),
      m_output_bus(output_bus),
      m_host_speed_source(host_speed_source),
      m_environment_source(environment_source),
      m_road_grade_source(road_grade_source),
      m_classification_source(classification_source) {}

TTCMultilayerCoreModule::ZoneThresholds TTCMultilayerCoreModule::compute_zone_thresholds(
    float host_speed_kmh, float road_grade_percent) const {
    ZoneThresholds thresholds{m_config.red_zone_base_threshold_seconds,
                              m_config.yellow_zone_base_threshold_seconds};

    if (host_speed_kmh > m_config.high_speed_trigger_kmh) {
        thresholds.red_threshold_seconds *= m_config.high_speed_scale_factor;
        thresholds.yellow_threshold_seconds *= m_config.high_speed_scale_factor;
    } else if (host_speed_kmh < m_config.low_speed_trigger_kmh) {
        thresholds.red_threshold_seconds *= m_config.low_speed_scale_factor;
        thresholds.yellow_threshold_seconds *= m_config.low_speed_scale_factor;
    }

    // Mejora #7: en pendiente descendente pronunciada, se expande unicamente
    // el umbral de zona ROJA (no el amarillo), forzando una clasificacion de
    // riesgo maximo mas temprana para compensar el mayor tiempo de reaccion
    // neumatica de los frenos traseros de un camion con remolque cuesta
    // abajo. road_grade_percent es negativo en bajada.
    if (road_grade_percent <= m_config.downhill_grade_trigger_percent) {
        thresholds.red_threshold_seconds *= m_config.downhill_red_zone_expansion_factor;
    }

    return thresholds;
}

CollisionZone TTCMultilayerCoreModule::raw_zone_from_thresholds(float ttc_final_seconds,
                                                                 const ZoneThresholds& thresholds) {
    if (ttc_final_seconds <= thresholds.red_threshold_seconds) {
        return CollisionZone::Red;
    }
    if (ttc_final_seconds <= thresholds.yellow_threshold_seconds) {
        return CollisionZone::Yellow;
    }
    return CollisionZone::Green;
}

ZoneHysteresisSlot* TTCMultilayerCoreModule::find_or_create_hysteresis_slot(
    std::uint32_t target_id) {
    ZoneHysteresisSlot* free_slot = nullptr;

    for (auto& slot : m_hysteresis_pool) {
        if (slot.in_use && slot.target_id == target_id) {
            return &slot;
        }
        if (!slot.in_use && free_slot == nullptr) {
            free_slot = &slot;
        }
    }

    if (free_slot != nullptr) {
        *free_slot = ZoneHysteresisSlot{};
        free_slot->in_use = true;
        free_slot->target_id = target_id;
        return free_slot;
    }

    // Pool de histeresis agotado (caso extremo: mas objetivos simultaneos
    // unicos que kZoneHysteresisPoolCapacity). Diseno de seguridad
    // deliberado: se prefiere degradar de forma segura (sin histeresis para
    // este objetivo, ver apply_zone_hysteresis) antes que corromper el
    // estado de histeresis de OTRO objetivo por una eviccion incorrecta.
    return nullptr;
}

CollisionZone TTCMultilayerCoreModule::apply_zone_hysteresis(std::uint32_t target_id,
                                                              CollisionZone raw_zone,
                                                              float ttc_final_seconds,
                                                              const ZoneThresholds& thresholds) {
    ZoneHysteresisSlot* slot = find_or_create_hysteresis_slot(target_id);
    if (slot == nullptr) {
        // Fail-open: sin estado disponible, se reporta la zona instantanea
        // sin filtrar (mejor pecar de sensible que de corromper el estado
        // de otro objetivo). Ver nota en find_or_create_hysteresis_slot.
        return raw_zone;
    }

    const int raw_severity = zone_severity(raw_zone);
    const int current_severity = zone_severity(slot->current_zone);

    if (raw_severity > current_severity) {
        // Mejora #2: ASCENDER a una zona de mayor riesgo es siempre
        // inmediato, sin histeresis: la seguridad nunca se retrasa.
        slot->current_zone = raw_zone;
        slot->consecutive_frames_below_current = 0;
        m_health.zone_upgrades.fetch_add(1, std::memory_order_relaxed);
        return slot->current_zone;
    }

    if (raw_severity < current_severity) {
        // Posible DESCENSO a una zona de menor riesgo: exige margen de
        // seguridad o estabilidad durante varios frames consecutivos.
        const float relevant_threshold = (slot->current_zone == CollisionZone::Red)
                                              ? thresholds.red_threshold_seconds
                                              : thresholds.yellow_threshold_seconds;
        const float required_ttc_for_immediate_descent =
            relevant_threshold + m_config.zone_downgrade_margin_seconds;

        if (ttc_final_seconds >= required_ttc_for_immediate_descent) {
            slot->current_zone = raw_zone;
            slot->consecutive_frames_below_current = 0;
            m_health.zone_downgrades.fetch_add(1, std::memory_order_relaxed);
            return slot->current_zone;
        }

        ++slot->consecutive_frames_below_current;
        if (slot->consecutive_frames_below_current >= m_config.zone_downgrade_stable_frames_required) {
            slot->current_zone = raw_zone;
            slot->consecutive_frames_below_current = 0;
            m_health.zone_downgrades.fetch_add(1, std::memory_order_relaxed);
            return slot->current_zone;
        }

        m_health.zone_downgrades_suppressed_by_hysteresis.fetch_add(1, std::memory_order_relaxed);
        return slot->current_zone;  // Se mantiene en la zona actual (mas conservadora).
    }

    // raw_severity == current_severity: sin cambio, se reinicia el contador
    // de estabilidad (una fluctuacion de vuelta a la zona actual no debe
    // acumularse hacia un descenso futuro).
    slot->consecutive_frames_below_current = 0;
    return slot->current_zone;
}

bool TTCMultilayerCoreModule::evaluate_target(const ValidatedTarget& target,
                                               DecisionZoneEvent& out_event) {
    m_health.targets_processed.fetch_add(1, std::memory_order_relaxed);

    out_event = DecisionZoneEvent{};
    out_event.target_id = target.id;
    out_event.distance_x = target.distance_x;
    out_event.timestamp_ns = target.timestamp_ns;
    out_event.degraded_sample = false;

    // Mejora #4: validacion de latencia frente al reloj de pared.
    //
    // NOTA DE HONESTIDAD DE INGENIERIA: la mejora solicitada sugiere usar
    // std::chrono::steady_clock para esta comparacion. steady_clock es
    // deliberadamente monotono pero NO esta anclado a ninguna epoca real
    // (su origen es arbitrario y especifico de la implementacion,
    // tipicamente el arranque del sistema), por lo que NO es comparable de
    // forma valida contra un timestamp_ns de origen PTP (que si representa
    // una epoca real, tipicamente UTC/TAI). Comparar un timestamp PTP
    // contra steady_clock::now() produciria un numero sin significado
    // fisico. Aqui se usa std::chrono::system_clock, que si representa una
    // epoca real (Unix epoch), y es la comparacion correcta para este
    // proposito. Se documenta esta desviacion deliberada de la redaccion
    // literal de la mejora, no de su intencion.
    //
    // Limitacion conocida y no resuelta aqui: si el timestamp PTP real
    // difiere de la epoca Unix por los ~37s de segundos intercalares
    // (leap seconds) acumulados, o si el Modulo 1 esta operando en
    // simulation_mode (que sella timestamp_ns con steady_clock, de epoca NO
    // comparable a system_clock), esta validacion puede producir resultados
    // sin sentido. Por eso se expone m_config.enable_latency_validation
    // para poder desactivarla en bancos de pruebas/simulacion hasta que
    // exista una fuente de tiempo unificada end-to-end.
    if (m_config.enable_latency_validation) {
        const auto now_ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                 std::chrono::system_clock::now().time_since_epoch())
                                 .count();
        double latency_ms =
            static_cast<double>(now_ns - static_cast<std::int64_t>(target.timestamp_ns)) / 1.0e6;
        if (latency_ms < 0.0) {
            // Muestra aparentemente "del futuro": desfase de reloj entre
            // dominios (p. ej. simulacion) en lugar de latencia real. No se
            // penaliza para evitar descartes falsos en bancos de prueba.
            latency_ms = 0.0;
        }

        if (latency_ms > m_config.critical_latency_threshold_ms) {
            m_health.stale_samples_dropped.fetch_add(1, std::memory_order_relaxed);
            return false;  // Dato demasiado viejo: no se toman decisiones de frenado con el.
        }
        if (latency_ms > m_config.degraded_latency_threshold_ms) {
            out_event.degraded_sample = true;
            m_health.degraded_samples_count.fetch_add(1, std::memory_order_relaxed);
        }
    }

    // Reconciliacion de convencion de signo: el Documento Tecnico 1 define
    // relative_velocity con aproximacion NEGATIVA (RadarTarget, S3). El
    // modelo cinematico del Documento Tecnico 2 (S2) opera sobre una
    // velocidad de cierre POSITIVA (TTC_raw = X / (V_camion - V_objeto)).
    // Se invierte el signo aqui, en el limite del nucleo TTC, para no
    // propagar la ambiguedad de convencion a capas posteriores.
    const float closing_speed_mps = -target.relative_velocity;

    // Mejora #1: proteccion contra division por cero / asintotica. Este
    // retorno temprano ocurre ANTES de cualquier division (ver mas abajo),
    // por lo que un relative_velocity identico a la velocidad del camion
    // (closing_speed_mps == 0.0f) o un objeto alejandose (closing_speed_mps
    // negativo) jamas llegan a evaluarse en el cociente. Este guard ya
    // cumplia la funcion solicitada por la mejora en el codigo original;
    // se conserva sin alterar su semantica, solo se documenta explicitamente
    // la trazabilidad hacia la mejora.
    if (closing_speed_mps <= m_config.minimum_closing_speed_mps) {
        m_health.not_approaching_skipped.fetch_add(1, std::memory_order_relaxed);
        m_health.zone_green_count.fetch_add(1, std::memory_order_relaxed);

        out_event.ttc_final_seconds = 99.9f;  // Centinela de "sin riesgo calculable"
        out_event.zone = apply_zone_hysteresis(target.id, CollisionZone::Green, 99.9f,
                                                compute_zone_thresholds(0.0f, 0.0f));
        out_event.trigger_passive_safety = false;
        return true;
    }

    // 1. TTC base (modelo cinematico lineal, Documento 2 S2).
    float ttc = target.distance_x / closing_speed_mps;

    // Defensa adicional, redundante con la guarda anterior pero explicita
    // porque la mejora #1 la pide en estos terminos exactos: si por
    // cualquier motivo el resultado no fuese finito, se trata como "sin
    // riesgo calculable" en lugar de propagar un INF/NaN a la zonificacion.
    if (!std::isfinite(ttc)) {
        ttc = 99.9f;
    }

    // 2. Capa 1: modulacion por tendencia de aceleracion relativa.
    if (target.relative_accel < m_config.accel_deceleration_trigger_mps2) {
        ttc *= m_config.accel_contraction_factor;
    } else if (target.relative_accel > m_config.accel_acceleration_trigger_mps2) {
        ttc *= m_config.accel_expansion_factor;
    }

    // 3. Capa 3: atenuacion multiplicativa por telemetria ambiental y
    // clasificacion morfologica del objetivo, saturada explicitamente
    // (mejora #5) para blindar contra distorsiones si en el futuro se
    // agregan mas factores multiplicativos a la configuracion.
    const EnvironmentalTelemetrySample environment = m_environment_source.read();
    float total_attenuation = 1.0f;
    if (environment.rain_or_fog_active) {
        total_attenuation *= m_config.weather_attenuation_factor;
    }
    if (environment.night_condition) {
        total_attenuation *= m_config.low_light_attenuation_factor;
    }

    const TargetClassCode classification = m_classification_source.classification_for(target.id);
    if (classification == TargetClassCode::Pedestrian ||
        classification == TargetClassCode::Bicycle) {
        total_attenuation *= m_config.vulnerable_user_attenuation_factor;
    }

    total_attenuation = std::clamp(total_attenuation, m_config.min_attenuation_limit,
                                   m_config.max_attenuation_limit);
    ttc *= total_attenuation;

    // 4. Limite critico inevitable: acotamiento estricto de seguridad pasiva.
    // Este umbral es absoluto y NO esta sujeto a la histeresis de zona de la
    // mejora #2: un impacto inevitable jamas debe retrasarse por estabilidad
    // temporal.
    if (ttc < m_config.ttc_absolute_minimum_seconds) {
        out_event.ttc_final_seconds = ttc;
        out_event.zone = CollisionZone::Red;
        out_event.trigger_passive_safety = true;

        // Se fuerza tambien el estado de histeresis a Rojo, para que una
        // eventual recuperacion posterior deba pasar por el mismo proceso
        // de descenso controlado (evita que, tras un impacto inevitable
        // evitado en el ultimo instante, el sistema "olvide" el evento en
        // el siguiente ciclo sin exigir estabilidad).
        ZoneHysteresisSlot* slot = find_or_create_hysteresis_slot(target.id);
        if (slot != nullptr) {
            slot->current_zone = CollisionZone::Red;
            slot->consecutive_frames_below_current = 0;
        }

        m_health.zone_red_count.fetch_add(1, std::memory_order_relaxed);
        m_health.passive_safety_triggers.fetch_add(1, std::memory_order_relaxed);
        return true;
    }

    // 5. Capa 2: zonificacion escalada por velocidad del tractor y pendiente
    // longitudinal (mejora #7), con histeresis anti-parpadeo (mejora #2).
    const float host_speed_kmh = m_host_speed_source.read() * kMetersPerSecondToKmh;
    const float road_grade_percent = m_road_grade_source.read();
    const ZoneThresholds thresholds = compute_zone_thresholds(host_speed_kmh, road_grade_percent);

    const CollisionZone raw_zone = raw_zone_from_thresholds(ttc, thresholds);
    const CollisionZone zone = apply_zone_hysteresis(target.id, raw_zone, ttc, thresholds);

    out_event.ttc_final_seconds = ttc;
    out_event.zone = zone;
    out_event.trigger_passive_safety = false;

    switch (zone) {
        case CollisionZone::Green:
            m_health.zone_green_count.fetch_add(1, std::memory_order_relaxed);
            break;
        case CollisionZone::Yellow:
            m_health.zone_yellow_count.fetch_add(1, std::memory_order_relaxed);
            break;
        case CollisionZone::Red:
            m_health.zone_red_count.fetch_add(1, std::memory_order_relaxed);
            break;
    }

    return true;
}

void TTCMultilayerCoreModule::process_available_targets() {
    // Mejora #6: se acota deterministamente el numero de objetivos drenados
    // en un solo ciclo a kMaxEventsPerCycle (sin asignacion dinamica), se
    // recopilan sus eventos en un bufer local, se ordenan de MENOR a MAYOR
    // TTC (las amenazas mas inminentes primero) y solo entonces se publican
    // en el bus de salida. Asi, si el bus hacia el Modulo 4 se llenara, las
    // amenazas de Zona Roja siempre se intentan publicar antes que ruido
    // lejano o vehiculos en carriles laterales.
    std::array<DecisionZoneEvent, kMaxEventsPerCycle> event_buffer{};
    std::size_t event_count = 0;

    ValidatedTarget target{};
    while (event_count < kMaxEventsPerCycle && m_input_bus.pop(target)) {
        DecisionZoneEvent event{};
        if (evaluate_target(target, event)) {
            event_buffer[event_count++] = event;
        }
    }

    std::sort(event_buffer.begin(), event_buffer.begin() + event_count,
              [](const DecisionZoneEvent& a, const DecisionZoneEvent& b) {
                  return a.ttc_final_seconds < b.ttc_final_seconds;
              });

    for (std::size_t i = 0; i < event_count; ++i) {
        m_output_bus.push(event_buffer[i]);
        // Nota: si el bus de salida esta lleno, push() devuelve false y el
        // evento se descarta silenciosamente. Gracias al ordenamiento
        // anterior, los eventos descartados por saturacion seran siempre
        // los de MAYOR TTC (menor urgencia), nunca las amenazas inminentes.
    }
}

}  // namespace tg360::sensing
