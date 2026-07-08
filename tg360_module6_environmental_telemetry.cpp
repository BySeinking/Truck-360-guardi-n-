// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 6 (Refuerzo): Telemetria Ambiental - Clima y Luminosidad
// Version: 1.0
// Archivo: tg360_module6_environmental_telemetry.cpp
//
// Implementacion determinista, sin asignacion dinamica. Contenido
// original. Autor / Propiedad: Jose Eduardo Beltran Palacios.
// =============================================================================
#include "tg360_module6_environmental_telemetry.hpp"

#include <cmath>

namespace tg360::sensing {

EnvironmentalTelemetryModule::EnvironmentalTelemetryModule(
    const EnvironmentalTelemetryConfig& config,
    const RainFogSensorTelemetry& rain_fog_source,
    const AmbientLightSensorTelemetry& light_source,
    EnvironmentalTelemetry& output)
    : m_config(config),
      m_rain_fog_source(rain_fog_source),
      m_light_source(light_source),
      m_output(output) {
    // Saneamiento de configuracion (mejora por criterio propio): si los
    // umbrales de desactivacion fueran menos conservadores que los de
    // activacion, la histeresis quedaria invertida (riesgo de oscilacion
    // en cada ciclo, o de una zona muerta que nunca desactiva). Se corrige
    // hacia el lado seguro y se deja constancia en salud.
    bool corrected = false;

    if (m_config.rain_intensity_deactivate_pct > m_config.rain_intensity_activate_pct) {
        m_config.rain_intensity_deactivate_pct = m_config.rain_intensity_activate_pct;
        corrected = true;
    }
    if (m_config.visibility_deactivate_meters < m_config.visibility_activate_meters) {
        m_config.visibility_deactivate_meters = m_config.visibility_activate_meters;
        corrected = true;
    }
    if (m_config.night_lux_deactivate_threshold < m_config.night_lux_activate_threshold) {
        m_config.night_lux_deactivate_threshold = m_config.night_lux_activate_threshold;
        corrected = true;
    }

    if (corrected) {
        m_health.config_corrections_applied.fetch_add(1, std::memory_order_relaxed);
    }
}

void EnvironmentalTelemetryModule::tick() {
    m_health.cycles_processed.fetch_add(1, std::memory_order_relaxed);

    const RainFogSensorRawSample rain_fog_raw = m_rain_fog_source.read();
    const float ambient_lux = m_light_source.read();

    // Validacion de entrada (mejora por criterio propio): un sensor
    // fallado que devuelve NaN/Inf haria que TANTO la condicion de
    // activacion como la de desactivacion evaluen a false (cualquier
    // comparacion con NaN es false), congelando el estado silenciosamente
    // -- y sesgado hacia "todo normal" si el fallo ocurre desde el
    // arranque, la direccion incorrecta para un sistema de seguridad. Los
    // dos canales (lluvia/niebla y luz) se validan de forma INDEPENDIENTE:
    // un fallo en uno no debe contaminar el estado del otro.
    const bool rain_fog_sensor_valid = std::isfinite(rain_fog_raw.precipitation_intensity_pct) &&
                                        std::isfinite(rain_fog_raw.visibility_meters);
    const bool light_sensor_valid = std::isfinite(ambient_lux);

    // Histeresis independiente de activacion/desactivacion para
    // lluvia/niebla: se activa por cualquiera de los dos criterios
    // (precipitacion o visibilidad), y solo se desactiva cuando ambos
    // regresan a condicion normal. Esto sesga el sistema hacia mantener
    // el factor de proteccion alpha=0.80 mas tiempo del estrictamente
    // necesario antes que retirarlo prematuramente.
    const bool previous_rain_or_fog_active = m_rain_or_fog_active;

    if (!rain_fog_sensor_valid) {
        m_health.rain_fog_sensor_fault_cycles.fetch_add(1, std::memory_order_relaxed);
        // Fail-safe: ante un sensor no confiable, se asume la condicion
        // mas cautelosa (llueve/hay niebla) en lugar de arriesgar a que el
        // Modulo 3 aplique un factor de atenuacion mas permisivo del que
        // la realidad ameritaria.
        m_rain_or_fog_active = true;
    } else {
        const bool rain_fog_activation_condition =
            (rain_fog_raw.precipitation_intensity_pct >= m_config.rain_intensity_activate_pct) ||
            (rain_fog_raw.visibility_meters <= m_config.visibility_activate_meters);

        const bool rain_fog_deactivation_condition =
            (rain_fog_raw.precipitation_intensity_pct <= m_config.rain_intensity_deactivate_pct) &&
            (rain_fog_raw.visibility_meters >= m_config.visibility_deactivate_meters);

        if (!m_rain_or_fog_active && rain_fog_activation_condition) {
            m_rain_or_fog_active = true;
        } else if (m_rain_or_fog_active && rain_fog_deactivation_condition) {
            m_rain_or_fog_active = false;
        }
    }
    if (m_rain_or_fog_active != previous_rain_or_fog_active) {
        m_health.rain_fog_state_transitions.fetch_add(1, std::memory_order_relaxed);
    }

    // Histeresis simple de luminosidad nocturna.
    const bool previous_night_condition = m_night_condition;

    if (!light_sensor_valid) {
        m_health.light_sensor_fault_cycles.fetch_add(1, std::memory_order_relaxed);
        // Fail-safe: ante un sensor de luz no confiable, se asume
        // condicion nocturna (mas cautelosa: factor beta=0.85 aplicado).
        m_night_condition = true;
    } else {
        if (!m_night_condition && ambient_lux < m_config.night_lux_activate_threshold) {
            m_night_condition = true;
        } else if (m_night_condition && ambient_lux > m_config.night_lux_deactivate_threshold) {
            m_night_condition = false;
        }
    }
    if (m_night_condition != previous_night_condition) {
        m_health.night_state_transitions.fetch_add(1, std::memory_order_relaxed);
    }

    EnvironmentalTelemetrySample sample{};
    sample.rain_or_fog_active = m_rain_or_fog_active;
    sample.night_condition = m_night_condition;
    m_output.write(sample);
}

}  // namespace tg360::sensing
