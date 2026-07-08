// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 3: Nucleo de Calculo TTC Multicapa
// Version: 1.0
// Archivo: tg360_module3_ttc_core.hpp
//
// Responsabilidad exclusiva de este modulo: consumir objetivos confirmados
// del Bus_ValidatedTargets_Queue (salida del Modulo 2), calcular el Tiempo
// de Impacto (TTC) corregido en 3 capas deterministas segun el Documento
// Tecnico 2 (S2), clasificar el resultado en una zona de riesgo segun los
// umbrales del Documento Tecnico 3 (S1-S2), y depositar el evento de
// decision en el Bus_DecisionZone_Queue para el Modulo 4. Este modulo NO
// acciona actuadores ni gestiona el HMI.
//
/*
 * -----------------------------------------------------------------------------
 * Modelo matematico (Documento Tecnico 2, S2)
 * -----------------------------------------------------------------------------
 * TTC crudo (modelo cinematico lineal de aproximacion):
 *
 * \f[
 *   TTC_{raw} = \frac{X}{V_{camion} - V_{objeto}} = \frac{X}{v_{cierre}}
 * \f]
 *
 * Capa 1 - Modulacion por tendencia de aceleracion relativa:
 * \f[
 *   TTC_{L1} = \begin{cases}
 *     TTC_{raw} \times 0.7 & \text{si } a_{rel} < -2\,\text{m/s}^2 \\
 *     TTC_{raw} \times 1.3 & \text{si } a_{rel} > +2\,\text{m/s}^2 \\
 *     TTC_{raw}            & \text{en otro caso}
 *   \end{cases}
 * \f]
 *
 * Capa 3 - Atenuacion externa multiplicativa, saturada (mejora #5):
 * \f[
 *   \alpha_{total} = \text{clamp}(\alpha_{clima} \cdot \beta_{luz} \cdot
 *                    \gamma_{clasificacion},\; \alpha_{min},\; \alpha_{max})
 * \f]
 * \f[
 *   TTC_{L3} = TTC_{L1} \times \alpha_{total}
 * \f]
 *
 * Limite critico inevitable (Documento 2, S3):
 * \f[
 *   TTC_{final} < 0.5\,\text{s} \implies \text{Impacto Inevitable, seguridad pasiva}
 * \f]
 *
 * Capa 2 - Zonificacion escalada por velocidad del tractor y pendiente
 * (Documento Tecnico 3, S1-S2, extendida por la mejora #7):
 * \f[
 *   T_{rojo} = T_{rojo,base} \times k_{V_{host}} \times k_{pendiente}
 * \f]
 * donde \f$k_{V_{host}} = 1.5\f$ si \f$V_{host} > 80\,km/h\f$,
 * \f$k_{V_{host}} = 0.8\f$ si \f$V_{host} < 40\,km/h\f$, y
 * \f$k_{pendiente} > 1.0\f$ si la carretera desciende mas empinado que un
 * umbral configurado (mayor margen de frenado en bajada).
 */
//
// Contenido original, sin dependencias de terceros. Autor / Propiedad:
// Jose Eduardo Beltran Palacios - Todos los derechos reservados.
// =============================================================================
#pragma once

#include <array>
#include <cstdint>

#include "tg360_bus_types.hpp"

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Interfaz de clasificacion morfologica externa. El Modulo 3 la consulta
// por ID de objetivo; la implementacion real (fusion con camara) queda
// fuera del alcance de los Documentos 1-3 y debe inyectarse por composicion.
// -----------------------------------------------------------------------------
class TargetClassificationSource {
public:
    virtual ~TargetClassificationSource() = default;
    virtual TargetClassCode classification_for(std::uint32_t target_id) const = 0;
};

// -----------------------------------------------------------------------------
// Implementacion de respaldo mientras no exista un modulo de fusion visual
// real conectado. Por diseno de seguridad conservador (fail-safe), asume la
// clase mas vulnerable (Peaton) cuando no hay informacion disponible, para
// no perder el factor de proteccion gamma=0.75 por ausencia de dato. Este
// comportamiento es configurable: puede sustituirse por otra fuente en
// cualquier momento sin modificar el nucleo TTC.
// -----------------------------------------------------------------------------
class DefaultConservativeClassificationSource : public TargetClassificationSource {
public:
    TargetClassCode classification_for(std::uint32_t /*target_id*/) const override {
        return TargetClassCode::Pedestrian;
    }
};

// -----------------------------------------------------------------------------
// Parametros deterministas del nucleo TTC, fijados por los Documentos 2 y 3.
// -----------------------------------------------------------------------------
struct TTCCoreConfig {
    // Capa 1: modulacion por aceleracion relativa.
    float accel_deceleration_trigger_mps2 = -2.0f;
    float accel_acceleration_trigger_mps2 = 2.0f;
    float accel_contraction_factor = 0.7f;
    float accel_expansion_factor = 1.3f;

    // Capa 3: coeficientes de atenuacion externa.
    float weather_attenuation_factor = 0.80f;   // Precipitacion / niebla
    float low_light_attenuation_factor = 0.85f; // Ausencia de luz solar
    float vulnerable_user_attenuation_factor = 0.75f; // Peaton / ciclista

    // Mejora #5: saturacion estricta del factor de atenuacion externa total
    // (producto de clima x luz x clasificacion). Protege contra que futuras
    // adiciones de factores multiplicativos distorsionen el TTC mas alla de
    // limites fisicamente razonables para el vehiculo.
    float min_attenuation_limit = 0.3f;
    float max_attenuation_limit = 1.5f;

    // Limite critico inevitable.
    float ttc_absolute_minimum_seconds = 0.5f;

    // Capa 2: umbrales base de zonificacion y escalamiento por V_host.
    float red_zone_base_threshold_seconds = 2.5f;
    float yellow_zone_base_threshold_seconds = 5.0f;
    float high_speed_trigger_kmh = 80.0f;
    float high_speed_scale_factor = 1.5f;
    float low_speed_trigger_kmh = 40.0f;
    float low_speed_scale_factor = 0.8f;

    // Mejora #7: compensacion por pendiente descendente. Si la carretera
    // desciende mas empinado que este umbral (porcentaje con signo, negativo
    // = bajada), el umbral de zona roja se expande por el factor indicado,
    // forzando una clasificacion de riesgo mas temprana (a un TTC mas alto)
    // para compensar el mayor tiempo de respuesta neumatica de los frenos
    // traseros de un camion con remolque en bajada.
    float downhill_grade_trigger_percent = -3.0f;
    float downhill_red_zone_expansion_factor = 1.2f;

    // Guarda numerica: velocidad de cierre minima para considerar
    // aproximacion real (evita division por cero / ruido de sensor).
    // Mejora #1: esta guarda YA protege contra la division por cero /
    // asintotica descrita en la mejora (ver evaluate_target: el retorno
    // temprano ocurre antes de cualquier division). Se documenta aqui
    // explicitamente para que la proteccion sea trazable a la mejora
    // solicitada.
    float minimum_closing_speed_mps = 0.001f;

    // Mejora #2: histeresis temporal de zona (anti-chattering).
    // Para DESCENDER a una zona de menor riesgo se exige, ademas de que el
    // TTC ya no clasifique en la zona actual, que se cumpla UNA de dos
    // condiciones: (a) el TTC supera el umbral relevante en al menos este
    // margen, o (b) la condicion de descenso se mantuvo estable durante N
    // ciclos consecutivos. Para ASCENDER a una zona de mayor riesgo basta
    // con tocar el umbral una sola vez (sin histeresis: la seguridad nunca
    // se retrasa).
    float zone_downgrade_margin_seconds = 0.15f;
    std::uint32_t zone_downgrade_stable_frames_required = 3;

    // Mejora #4: validacion de latencia de datos frente al reloj de pared
    // (ver nota de honestidad de ingenieria junto a evaluate_target sobre
    // por que se usa system_clock y no steady_clock). Por debajo de
    // degraded, la muestra se trata como normal; entre degraded y critical,
    // se marca degraded_sample=true pero se sigue procesando; por encima de
    // critical, se descarta por completo (dato demasiado viejo para decidir
    // frenado autonomo).
    float degraded_latency_threshold_ms = 100.0f;
    float critical_latency_threshold_ms = 150.0f;

    // Permite desactivar la validacion de latencia por completo. Necesario
    // en bancos de pruebas o cuando el Modulo 1 opera en simulation_mode
    // (timestamp_ns sellado con steady_clock, de epoca no comparable con
    // system_clock; ver nota de honestidad de ingenieria en evaluate_target).
    bool enable_latency_validation = true;
};

// -----------------------------------------------------------------------------
// Contadores de salud expuestos al monitor general del sistema.
// -----------------------------------------------------------------------------
struct TTCCoreHealthCounters {
    std::atomic<std::uint64_t> targets_processed{0};
    std::atomic<std::uint64_t> not_approaching_skipped{0};
    std::atomic<std::uint64_t> zone_green_count{0};
    std::atomic<std::uint64_t> zone_yellow_count{0};
    std::atomic<std::uint64_t> zone_red_count{0};
    std::atomic<std::uint64_t> passive_safety_triggers{0};

    // Mejora #4.
    std::atomic<std::uint64_t> degraded_samples_count{0};
    std::atomic<std::uint64_t> stale_samples_dropped{0};

    // Mejora #2: transiciones de zona efectivamente aplicadas (tras
    // histeresis), utiles para verificar en campo que el anti-chattering
    // esta realmente suprimiendo fluctuaciones espurias.
    std::atomic<std::uint64_t> zone_upgrades{0};
    std::atomic<std::uint64_t> zone_downgrades{0};
    std::atomic<std::uint64_t> zone_downgrades_suppressed_by_hysteresis{0};
};

// -----------------------------------------------------------------------------
// Estado de histeresis de zona por objetivo (mejora #2). Memoria estatica
// preasignada, sin busqueda dinamica: un pool fijo indexado linealmente por
// target_id, igual filosofia que el pool de tracks del Modulo 2.
// -----------------------------------------------------------------------------
struct ZoneHysteresisSlot {
    bool in_use = false;
    std::uint32_t target_id = 0;
    CollisionZone current_zone = CollisionZone::Green;
    std::uint32_t consecutive_frames_below_current = 0;
};

// -----------------------------------------------------------------------------
// Modulo 3: etapa de procesamiento aislada. Entrada: ValidatedTargetBus
// (Modulo 2). Salida: DecisionZoneBus (hacia Modulo 4). Telemetria de
// estado continuo (velocidad del host, clima/luz, pendiente) recibida como
// lecturas de "ultimo valor" sin bloqueos, igual que en el Modulo 2.
// -----------------------------------------------------------------------------
class TTCMultilayerCoreModule {
public:
    // Capacidad del pool de histeresis de zona. Se dimensiona igual a la
    // profundidad del bus de entrada, ya que en el peor caso realista puede
    // haber tantos objetivos activos simultaneos como objetos en transito
    // por el bus (ver tambien mejora #6 y su nota sobre el tope de un ciclo
    // de procesamiento).
    static constexpr std::size_t kZoneHysteresisPoolCapacity = kValidatedTargetBusCapacity * 4;

    // Mejora #6: capacidad del bufer local de ordenamiento por TTC. Acotada
    // deterministamente al numero maximo de objetivos que se drenan en un
    // solo ciclo de process_available_targets() (ver nota junto a esa
    // funcion): no hay asignacion dinamica en ningun caso.
    static constexpr std::size_t kMaxEventsPerCycle = kValidatedTargetBusCapacity;

    TTCMultilayerCoreModule(const TTCCoreConfig& config,
                            ValidatedTargetBus& input_bus,
                            DecisionZoneBus& output_bus,
                            const HostSpeedTelemetry& host_speed_source,
                            const EnvironmentalTelemetry& environment_source,
                            const RoadGradeTelemetry& road_grade_source,
                            const TargetClassificationSource& classification_source);

    // Procesa hasta kMaxEventsPerCycle objetivos validados disponibles,
    // ordena los eventos resultantes de menor a mayor TTC (mejora #6, las
    // amenazas mas inminentes primero) y los publica en el bus de salida.
    void process_available_targets();

    const TTCCoreHealthCounters& health() const { return m_health; }

private:
    // Calcula el TTC final multicapa para un unico objetivo. Retorna false
    // si la muestra debe descartarse por completo (latencia critica, mejora
    // #4) y por tanto no debe participar ni en el ordenamiento ni en la
    // publicacion.
    bool evaluate_target(const ValidatedTarget& target, DecisionZoneEvent& out_event);

    // Capa 2: calcula los umbrales efectivos (ya escalados por V_host y
    // pendiente) para un ciclo dado.
    struct ZoneThresholds {
        float red_threshold_seconds;
        float yellow_threshold_seconds;
    };
    ZoneThresholds compute_zone_thresholds(float host_speed_kmh, float road_grade_percent) const;

    // Determina la zona instantanea (sin histeresis) dado el TTC final y los
    // umbrales efectivos ya calculados.
    static CollisionZone raw_zone_from_thresholds(float ttc_final_seconds,
                                                   const ZoneThresholds& thresholds);

    // Mejora #2: aplica histeresis de zona sobre el resultado instantaneo,
    // usando (o creando) el slot de estado correspondiente al objetivo.
    CollisionZone apply_zone_hysteresis(std::uint32_t target_id,
                                         CollisionZone raw_zone,
                                         float ttc_final_seconds,
                                         const ZoneThresholds& thresholds);

    ZoneHysteresisSlot* find_or_create_hysteresis_slot(std::uint32_t target_id);

    TTCCoreConfig m_config;
    ValidatedTargetBus& m_input_bus;
    DecisionZoneBus& m_output_bus;
    const HostSpeedTelemetry& m_host_speed_source;
    const EnvironmentalTelemetry& m_environment_source;
    const RoadGradeTelemetry& m_road_grade_source;
    const TargetClassificationSource& m_classification_source;

    std::array<ZoneHysteresisSlot, kZoneHysteresisPoolCapacity> m_hysteresis_pool{};

    TTCCoreHealthCounters m_health;
};

}  // namespace tg360::sensing
