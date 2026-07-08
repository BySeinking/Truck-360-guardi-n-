// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 6 (Refuerzo): Telemetria Ambiental - Clima y Luminosidad
// Version: 1.0
// Archivo: tg360_module6_environmental_telemetry.hpp
//
// NOTA DE ALCANCE: este modulo no proviene de los Documentos Tecnicos 1-3.
// Se agrega para cerrar una dependencia que el Modulo 3 dejo declarada
// pero sin fuente concreta: la Capa 3 de atenuacion del nucleo TTC
// (Documento 2, S2.1) exige coeficientes alpha (clima) y beta (luz), que
// se leen desde EnvironmentalTelemetry (AtomicLatestSample), pero ningun
// documento especifica que produce esos valores. Este modulo consume
// lecturas crudas de sensores de lluvia/niebla y luz ambiental, aplica
// histeresis para evitar oscilacion de estado en los umbrales, y escribe
// el resultado en el mismo EnvironmentalTelemetry que ya consume el
// Modulo 3. No introduce un nuevo bus de eventos: es, como
// HostSpeedTelemetry, un productor de estado continuo.
//
// -----------------------------------------------------------------------------
// Mejoras aplicadas por criterio propio (no solicitadas explicitamente)
// -----------------------------------------------------------------------------
// 1. Validacion de entrada NaN/Inf: se confirmo empiricamente que, sin
//    esta validacion, un sensor fallado que devuelve NaN hace que TANTO la
//    condicion de activacion como la de desactivacion evaluen a false
//    (cualquier comparacion con NaN es false), congelando el estado
//    silenciosamente en lo que sea que tuviera antes -- sesgado hacia "sin
//    lluvia/sin noche" si el fallo ocurre desde el arranque, que es
//    precisamente la direccion INCORRECTA para un sistema de seguridad
//    (mejor asumir la condicion mas cautelosa ante un sensor no confiable
//    que la mas permisiva). Ahora, un NaN/Inf en cualquiera de los dos
//    campos del sensor de lluvia/niebla fuerza rain_or_fog_active=true
//    para ESE ciclo (se salta la logica de histeresis normal) y se cuenta
//    en salud; analogamente, NaN/Inf en el sensor de luz fuerza
//    night_condition=true. Ambos canales se tratan de forma independiente:
//    un fallo en un sensor no contamina el estado del otro.
// 2. Saneamiento de configuracion en construccion: si los umbrales de
//    activacion/desactivacion vinieran invertidos (ej. alguien configura
//    un umbral de desactivacion MENOS conservador que el de activacion),
//    la histeresis dejaria de tener sentido (podria oscilar en cada ciclo
//    o quedar en una zona muerta permanente). El constructor corrige esto
//    automaticamente hacia el lado conservador y lo deja registrado en
//    config_corrections_applied.
//
// Contenido original, sin dependencias de terceros. Autor / Propiedad:
// Jose Eduardo Beltran Palacios - Todos los derechos reservados.
// =============================================================================
#pragma once

#include "tg360_bus_types.hpp"

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Lectura cruda del sensor combinado de lluvia/niebla (tipico sensor
// optico de parabrisas: intensidad de precipitacion + estimacion de
// visibilidad por dispersion de luz). Fuente de hardware fuera del
// alcance de los Documentos 1-3.
// -----------------------------------------------------------------------------
struct RainFogSensorRawSample {
    float precipitation_intensity_pct = 0.0f; // [0, 100]
    float visibility_meters = 2000.0f;        // Alcance optico estimado
};

using RainFogSensorTelemetry = AtomicLatestSample<RainFogSensorRawSample>;

// -----------------------------------------------------------------------------
// Lectura cruda del sensor de luz ambiental (fotodiodo/lux-metro de
// parabrisas, ya presente en la mayoria de sistemas de luces automaticas).
// -----------------------------------------------------------------------------
using AmbientLightSensorTelemetry = AtomicLatestSample<float>; // lux

// -----------------------------------------------------------------------------
// Umbrales deterministas con histeresis independiente de activacion y
// desactivacion, para evitar que el factor de atenuacion oscile cuando la
// lectura cruda fluctua cerca de un unico umbral.
// -----------------------------------------------------------------------------
struct EnvironmentalTelemetryConfig {
    // Lluvia / niebla: se activa por CUALQUIERA de los dos criterios
    // (precipitacion alta O visibilidad reducida), y se desactiva solo
    // cuando AMBOS criterios regresan a condicion normal (mas conservador
    // ante la duda, coherente con el resto del sistema de seguridad).
    float rain_intensity_activate_pct = 20.0f;
    float rain_intensity_deactivate_pct = 10.0f;
    float visibility_activate_meters = 200.0f;
    float visibility_deactivate_meters = 300.0f;

    // Luminosidad nocturna, con histeresis simple.
    float night_lux_activate_threshold = 50.0f;   // Por debajo -> noche
    float night_lux_deactivate_threshold = 150.0f; // Por encima -> dia
};

// -----------------------------------------------------------------------------
// Contadores de salud expuestos al monitor general del sistema.
// -----------------------------------------------------------------------------
struct EnvironmentalTelemetryHealthCounters {
    std::atomic<std::uint64_t> cycles_processed{0};
    std::atomic<std::uint64_t> rain_fog_state_transitions{0};
    std::atomic<std::uint64_t> night_state_transitions{0};

    // Mejora (por criterio propio): ciclos en los que el sensor de
    // lluvia/niebla o el de luz ambiental devolvieron un valor no
    // numerico (NaN/Inf), detectado y contabilizado por separado.
    std::atomic<std::uint64_t> rain_fog_sensor_fault_cycles{0};
    std::atomic<std::uint64_t> light_sensor_fault_cycles{0};

    // Se incrementa una unica vez en construccion si la configuracion
    // recibida tenia una histeresis mal ordenada (umbral de desactivacion
    // menos conservador que el de activacion) y tuvo que corregirse.
    std::atomic<std::uint64_t> config_corrections_applied{0};
};

// -----------------------------------------------------------------------------
// Modulo 6 (Refuerzo): productor de EnvironmentalTelemetry. Entrada:
// lecturas crudas de sensores de lluvia/niebla y luz ambiental (estado
// continuo). Salida: EnvironmentalTelemetry (mismo primitivo que ya
// consume el Modulo 3, inyectado por referencia compartida).
// -----------------------------------------------------------------------------
class EnvironmentalTelemetryModule {
public:
    EnvironmentalTelemetryModule(const EnvironmentalTelemetryConfig& config,
                                  const RainFogSensorTelemetry& rain_fog_source,
                                  const AmbientLightSensorTelemetry& light_source,
                                  EnvironmentalTelemetry& output);

    // Debe invocarse periodicamente (no requiere ser a 20 Hz; el clima y
    // la luz ambiental cambian en escalas de tiempo mucho mas lentas que
    // la dinamica de colision; 1-5 Hz es tipicamente suficiente).
    void tick();

    const EnvironmentalTelemetryHealthCounters& health() const { return m_health; }

private:
    EnvironmentalTelemetryConfig m_config;
    const RainFogSensorTelemetry& m_rain_fog_source;
    const AmbientLightSensorTelemetry& m_light_source;
    EnvironmentalTelemetry& m_output;

    bool m_rain_or_fog_active = false;
    bool m_night_condition = false;

    EnvironmentalTelemetryHealthCounters m_health;
};

}  // namespace tg360::sensing
