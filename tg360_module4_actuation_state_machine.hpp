// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 4: Maquina de Estados de Actuacion y HMI
// Version: 1.0
// Archivo: tg360_module4_actuation_state_machine.hpp
//
// Responsabilidad exclusiva de este modulo: consumir eventos de zona de
// decision del Bus_DecisionZone_Queue (salida del Modulo 3), gobernar la
// maquina de estados de actuacion (Documento Tecnico 3, S1-S2), emitir
// comandos a los actuadores fisicos (HMI, precarga hidraulica, frenado
// autonomo, anulacion de par motor, modo colaborativo de direccion), y
// notificar al Modulo 5 las condiciones de disparo de la caja negra via
// Bus_BlackBoxTrigger_Queue. Este modulo NO construye el payload binario
// forense; esa es responsabilidad exclusiva del Modulo 5.
//
// Zona Amarilla (Documento 3, S1): 2.5 < TTC <= 5.0 s
//   - HMI incremental (LED ambar + tono audible, frecuencia lineal inversa
//     al TTC remanente).
//   - Precarga hidraulica dinamica 2.0-3.0 bar.
//   - Condicion de salida: TTC > 5.0 s -> rampa de liberacion de 2.0 s.
//
// Zona Roja (Documento 3, S2): 0.5 < TTC <= 2.5 s
//   - Frenado autonomo de autoridad maxima (~9.5 m/s^2).
//   - Desactivacion por histeresis (mejora #1): exige un tiempo minimo de
//     permanencia (red_min_dwell_seconds) Y TTC > red_zone_deactivate_ttc
//     (3.0 s); una "valvula de escape" permite salir de inmediato, sin
//     esperar el tiempo minimo, solo si el TTC sube muy por encima incluso
//     de ese umbral (red_emergency_escape_ttc).
//   - Enclavamiento en freno de estacionamiento si V_host converge a 0.
//   - Transicion a seguridad pasiva si TTC < 0.5 s.
//   - Filosofia de anulacion: acelerador ignorado, direccion colaborativa
//     (ESP), override manual solo tras presion continua >= 3.0 s, con
//     aborto automatico anti-panico (mejora #2) ante una amenaza nueva.
//
// -----------------------------------------------------------------------------
// Grafo completo de transiciones de estado
// -----------------------------------------------------------------------------
/**
 * \mermaid
 * stateDiagram-v2
 *     [*] --> Idle
 *
 *     Idle --> YellowAlert: zona Amarilla detectada
 *     Idle --> RedEmergency: zona Roja detectada
 *     Idle --> ManualOverrideDisengaged: boton mantenido >= 3.0s
 *     Idle --> FaultDegraded: watchdog / telemetria invalida
 *
 *     YellowAlert --> RedEmergency: zona Roja detectada
 *     YellowAlert --> Idle: TTC > 5.0s (tras rampa de liberacion 2.0s)
 *     YellowAlert --> ManualOverrideDisengaged: boton mantenido >= 3.0s
 *     YellowAlert --> PassiveSafetyActivated: TTC < 0.5s
 *     YellowAlert --> FaultDegraded: watchdog / telemetria invalida
 *
 *     RedEmergency --> YellowAlert: dwell minimo cumplido Y TTC > 3.0s (o escape TTC alto)
 *     RedEmergency --> Idle: sin amenazas activas Y condicion de salida cumplida
 *     RedEmergency --> ParkBrakeLocked: V_host converge a 0
 *     RedEmergency --> PassiveSafetyActivated: TTC < 0.5s
 *     RedEmergency --> FaultDegraded: watchdog / telemetria invalida
 *
 *     ManualOverrideDisengaged --> RedEmergency: Anti-Panic Abort (nueva amenaza Roja)
 *     ManualOverrideDisengaged --> YellowAlert: Anti-Panic Abort (nueva amenaza Amarilla)
 *     ManualOverrideDisengaged --> Idle: reset_to_idle() externo (ignicion / tecnico)
 *
 *     ParkBrakeLocked --> Idle: reset_to_idle() externo (ignicion / tecnico) [enclavamiento]
 *     PassiveSafetyActivated --> Idle: reset_to_idle() externo (ignicion / tecnico) [enclavamiento]
 *     FaultDegraded --> Idle: reset_to_idle() externo (ignicion / tecnico) [enclavamiento]
 *
 *     note right of ParkBrakeLocked
 *         Mejora #8: enclavamiento permanente.
 *         Jamas regresa a Idle de forma automatica.
 *     end note
 *     note right of PassiveSafetyActivated
 *         Mejora #8: enclavamiento permanente.
 *         Jamas regresa a Idle de forma automatica.
 *     end note
 *     note right of FaultDegraded
 *         Mejoras #3 y #6: enclavamiento permanente.
 *         Requiere diagnostico externo antes de reanudar.
 *     end note
 * \endmermaid
 */
//
// Contenido original, sin dependencias de terceros. Autor / Propiedad:
// Jose Eduardo Beltran Palacios - Todos los derechos reservados.
// =============================================================================
#pragma once

#include <array>
#include <chrono>
#include <cstdint>

#include "tg360_bus_types.hpp"

namespace tg360::sensing {

// -----------------------------------------------------------------------------
// Interfaz hacia los actuadores fisicos y el HMI de cabina. La
// implementacion concreta (drivers de LED, DAC de audio, valvulas
// moduladoras ABS, bus CAN de motor, ESP) queda fuera del alcance de los
// Documentos 1-3 y debe inyectarse por composicion (capa de abstraccion
// de hardware, HAL).
//
// Mejora #9: cada metodo retorna `bool` como verificacion de eco
// (read-back): `true` si el hardware confirmo la ejecucion del comando
// (o, en ausencia de retroalimentacion real de hardware, si la orden se
// aceph sin error detectado); `false` si se detecto una falla de
// actuacion (por ejemplo, corriente fuera de rango en una electrovalvula,
// o ausencia de respuesta del driver PWM). El nucleo de la maquina de
// estados registra estas fallas en ActuationHealthCounters, distinguiendo
// las que ocurren sobre canales de seguridad critica (frenado autonomo,
// seguridad pasiva, freno de estacionamiento) de las cosmeticas (HMI).
// -----------------------------------------------------------------------------
class PhysicalActuatorInterface {
public:
    virtual ~PhysicalActuatorInterface() = default;

    // Canal visual: LED ambar intermitente + texto "OBSTACULO" con
    // temporizador (Documento 3, S1.1).
    virtual bool set_visual_alert(bool active, float blink_frequency_hz,
                                   float ttc_seconds) = 0;

    // Canal acustico: tono modulado en rafagas (Documento 3, S1.1).
    virtual bool set_audio_alert(bool active, float tone_frequency_hz,
                                  float pulse_interval_s) = 0;

    // Precarga hidraulica dinamica del sistema de frenos (Documento 3, S1.2).
    virtual bool set_hydraulic_preload_bar(float bar) = 0;

    // Frenado autonomo de autoridad maxima (Documento 3, S2.1). Canal critico.
    virtual bool request_autonomous_deceleration(float deceleration_mps2_magnitude) = 0;
    virtual bool release_autonomous_deceleration() = 0;

    // Filosofia de anulacion (Documento 3, S2.2).
    virtual bool set_engine_torque_override(bool torque_suppressed) = 0;
    virtual bool set_steering_esp_collaborative_mode(bool active) = 0;

    // Estados terminales que requieren intervencion externa para rearmar.
    // Canales criticos.
    virtual bool engage_permanent_park_brake_lock() = 0;
    virtual bool trigger_passive_safety_deployment() = 0;
    virtual bool disengage_cms_to_manual_control() = 0;

    // Neutraliza todos los canales de HMI y actuacion (estado Idle).
    virtual bool clear_all_actuators() = 0;
};

// -----------------------------------------------------------------------------
// Estados de la maquina de actuacion.
// -----------------------------------------------------------------------------
enum class ActuationState : std::uint8_t {
    Idle = 0,
    YellowAlert = 1,
    RedEmergency = 2,
    ParkBrakeLocked = 3,
    PassiveSafetyActivated = 4,
    ManualOverrideDisengaged = 5,

    // Mejora #3 y #6: estado de falla degradada segura. Se entra a el
    // cuando el watchdog interno detecta que el propio ciclo de control
    // se ha retrasado mas alla de lo tolerable, que el reloj externo
    // parece congelado, o que la telemetria basica del vehiculo (velocidad)
    // no es numericamente valida (NaN/Inf). Es un estado de enclavamiento
    // permanente (mejora #8): jamas se abandona solo.
    FaultDegraded = 6,
};

// -----------------------------------------------------------------------------
// Motivo de autorizacion para rearmar la maquina desde un estado de
// enclavamiento permanente (mejora #8, endurecimiento de la mejora
// original: en lugar de un reset_to_idle() sin parametros que cualquier
// codigo podria invocar por error, se exige declarar explicitamente el
// origen de la autorizacion).
// -----------------------------------------------------------------------------
enum class ResetAuthorization : std::uint8_t {
    IgnitionCycle = 0,           // Ciclo completo de encendido del camion
    ServiceTechnicianOverride = 1, // Flag manual de diagnostico/servicio tecnico
};

// -----------------------------------------------------------------------------
// Parametros deterministas del Documento Tecnico 3.
// -----------------------------------------------------------------------------
struct ActuationConfig {
    // Zonificacion (debe coincidir con los umbrales base usados en el
    // Modulo 3 para mantener coherencia de histeresis).
    float yellow_zone_upper_ttc = 5.0f;
    float yellow_zone_lower_ttc = 2.5f;
    float red_zone_deactivate_ttc = 3.0f; // Histeresis: no es 2.5
    float passive_safety_ttc = 0.5f;

    // Mejora #1: histeresis TEMPORAL (ademas de la ya existente histeresis
    // de umbral). Una vez en RedEmergency, se exige permanecer al menos
    // este tiempo minimo antes de poder salir por la via normal (evita que
    // las valvulas neumaticas conmuten violentamente si el TTC parpadea
    // justo en el borde). NOTA DE INGENIERIA: la mejora original sugeria un
    // "umbral de escape" de 2.8s, pero ese valor es MENOR que
    // red_zone_deactivate_ttc (3.0s) ya existente, por lo que no séria una
    // valvula de escape "por encima" de nada: no tendria efecto util (el
    // camino normal ya exige superar 3.0s). Se corrige aqui usando un
    // umbral de escape genuinamente mas alto (4.0s por defecto,
    // configurable) que SI representa una mejora de seguridad adicional
    // sobre 3.0s.
    float red_min_dwell_seconds = 0.200f;
    float red_emergency_escape_ttc = 4.0f;

    // HMI: anclas de interpolacion lineal por tramos (Documento 3, S1.1).
    // LED: (TTC, frecuencia Hz)
    float led_freq_at_upper_hz = 1.0f;   // TTC = 5.0 s
    float led_freq_at_mid_hz = 2.0f;     // TTC = 3.7 s
    float led_freq_at_lower_hz = 4.0f;   // TTC = 2.5 s
    float led_freq_mid_ttc = 3.7f;

    // Audio: (TTC, tono Hz, intervalo de silencio s)
    float audio_tone_at_upper_hz = 500.0f;
    float audio_interval_at_upper_s = 1.0f;
    float audio_tone_at_mid_hz = 800.0f;
    float audio_interval_at_mid_s = 0.6f;
    float audio_tone_at_lower_hz = 1200.0f;
    float audio_interval_at_lower_s = 0.3f;

    // Precarga hidraulica (Documento 3, S1.2). El documento fija el rango
    // pero no una formula explicita de escalado; se interpola linealmente
    // con la misma urgencia que el resto de canales HMI (decision de
    // ingenieria documentada, configurable).
    float hydraulic_preload_min_bar = 2.0f;
    float hydraulic_preload_max_bar = 3.0f;
    float hydraulic_release_ramp_seconds = 2.0f;

    // Frenado autonomo (Documento 3, S2.1).
    float autonomous_deceleration_mps2 = 9.5f;

    // Mejora #5: techo fisico absoluto de seguridad para CUALQUIER comando
    // de deceleracion enviado al actuador, independientemente de la
    // configuracion anterior. Protege contra una configuracion erronea o
    // corrupta que intentase solicitar una deceleracion fisicamente
    // imposible/peligrosa.
    float absolute_max_deceleration_mps2 = 11.0f;

    // Enclavamiento de freno de estacionamiento: velocidad considerada
    // "cero absoluto" dentro de tolerancia de sensor.
    float park_lock_speed_epsilon_mps = 0.05f;

    // Override manual (Documento 3, S2.2).
    float override_hold_required_seconds = 3.0f;

    // Envejecimiento de entradas en la tabla de amenazas activas: un
    // objetivo sin actualizacion durante mas de este tiempo se considera
    // fuera de seguimiento (equivalente a ~3 ciclos a 20 Hz).
    float threat_staleness_timeout_seconds = 0.150f;

    // Mejora #3: watchdog de tiempo real. max_real_time_gap_ms acota
    // cuanto tiempo de RELOJ REAL (std::chrono::steady_clock, interno,
    // independiente del timestamp externo recibido por tick()) puede
    // transcurrir entre dos invocaciones de tick() antes de considerar que
    // el bucle de control se atraso de forma peligrosa. max_timestamp_
    // stall_ms acota, de forma independiente, cuanto tiempo real puede
    // pasar sin que el timestamp EXTERNO avance (detecta una fuente de
    // reloj congelada/corrupta rio arriba, un fallo distinto a que el
    // propio hilo se atrase).
    float watchdog_max_real_time_gap_ms = 100.0f;
    float watchdog_max_timestamp_stall_ms = 100.0f;
};

// -----------------------------------------------------------------------------
// Contadores de salud expuestos al monitor general del sistema.
// -----------------------------------------------------------------------------
struct ActuationHealthCounters {
    std::atomic<std::uint64_t> events_processed{0};
    std::atomic<std::uint64_t> yellow_activations{0};
    std::atomic<std::uint64_t> red_activations{0};
    std::atomic<std::uint64_t> passive_safety_activations{0};
    std::atomic<std::uint64_t> park_brake_lock_activations{0};
    std::atomic<std::uint64_t> manual_override_activations{0};
    std::atomic<std::uint64_t> threat_table_exhausted_events{0};

    // Mejora #2.
    std::atomic<std::uint64_t> manual_override_anti_panic_aborts{0};

    // Mejora #3 y #6.
    std::atomic<std::uint64_t> watchdog_failsafe_triggers{0};
    std::atomic<std::uint64_t> telemetry_fault_triggers{0};

    // Mejora #4.
    std::atomic<std::uint64_t> threats_evicted_low_priority{0};

    // Mejora #7.
    std::atomic<std::uint64_t> blackbox_events_lost{0};
    std::atomic<std::uint64_t> blackbox_events_retried_ok{0};

    // Mejora #9.
    std::atomic<std::uint64_t> actuator_ack_faults{0};
    std::atomic<std::uint64_t> critical_actuator_ack_faults{0};

    // Mejora #8 (endurecimiento): trazabilidad de que autorizacion se uso
    // para cada rearme.
    std::atomic<std::uint64_t> ignition_cycle_resets{0};
    std::atomic<std::uint64_t> service_technician_resets{0};
};

// -----------------------------------------------------------------------------
// Registro de una amenaza activa dentro de la tabla estatica del Modulo 4.
// -----------------------------------------------------------------------------
struct ActiveThreatSlot {
    bool in_use = false;
    std::uint32_t target_id = 0;
    CollisionZone zone = CollisionZone::Green;
    float ttc_seconds = 99.9f;
    bool passive_trigger = false;
    std::uint64_t last_update_ns = 0;
};

// -----------------------------------------------------------------------------
// Modulo 4: maquina de estados de actuacion. Entrada: DecisionZoneBus
// (Modulo 3), OverrideButtonTelemetry, HostSpeedTelemetry. Salidas:
// PhysicalActuatorInterface (comandos directos de hardware) y
// BlackBoxTriggerBus (hacia Modulo 5). Disenado para ser invocado por
// tick() a la tasa fija del sistema (20 Hz), independientemente de si hay
// o no amenazas activas, ya que el monitoreo del boton de anulacion, la
// rampa de liberacion hidraulica y el watchdog de tiempo real deben
// continuar siempre.
// -----------------------------------------------------------------------------
class ActuationStateMachineModule {
public:
    static constexpr std::size_t kThreatTableCapacity = 64;

    ActuationStateMachineModule(const ActuationConfig& config,
                                 DecisionZoneBus& input_bus,
                                 BlackBoxTriggerBus& blackbox_trigger_bus,
                                 const HostSpeedTelemetry& host_speed_source,
                                 const OverrideButtonTelemetry& override_button_source,
                                 PhysicalActuatorInterface& actuators);

    // Ejecuta un ciclo completo de la maquina de estados. Debe invocarse a
    // la tasa fija del sistema (20 Hz / cada 50 ms) por el planificador de
    // tiempo real. current_timestamp_ns debe ser monotono y coherente con
    // la base PTP utilizada en el resto del sistema. Mejora #3: tick()
    // ademas mide tiempo REAL de pared (independiente de este argumento)
    // entre invocaciones para detectar un bucle de control atrasado o una
    // fuente de tiempo externa congelada.
    void tick(std::uint64_t current_timestamp_ns);

    ActuationState current_state() const { return m_state; }
    const ActuationHealthCounters& health() const { return m_health; }

    // Procedimiento explicito de rearme tras un estado terminal
    // (ManualOverrideDisengaged, PassiveSafetyActivated, ParkBrakeLocked,
    // FaultDegraded). Mejora #8 (endurecimiento): se exige declarar
    // explicitamente el origen de la autorizacion; ya no existe una
    // sobrecarga sin parametros que pudiera invocarse por descuido.
    void reset_to_idle(ResetAuthorization reason);

private:
    void ingest_available_events(std::uint64_t current_timestamp_ns);
    void purge_stale_threats(std::uint64_t current_timestamp_ns);

    struct AggregatedThreatState {
        bool any_active = false;
        bool any_passive_trigger = false;
        CollisionZone worst_zone = CollisionZone::Green;
        float most_critical_ttc = 99.9f;
        std::uint32_t most_critical_target_id = 0;
    };
    AggregatedThreatState aggregate_current_threats() const;

    void update_override_hold_timer(std::uint64_t current_timestamp_ns);

    // Mejora #3: retorna true si se detecto y disparo una condicion de
    // watchdog (tiempo real excesivo entre ticks, o reloj externo
    // congelado). Si retorna true, el llamante NO debe continuar
    // procesando el resto del ciclo (ya se transiciono a FaultDegraded).
    bool check_realtime_watchdog(std::uint64_t current_timestamp_ns);

    // Mejora #6: valida que la telemetria basica del vehiculo sea
    // numericamente utilizable. Retorna false (y dispara el failsafe) si
    // detecta NaN/Inf.
    bool validate_vehicle_telemetry();

    void enter_fault_degraded(BlackBoxActivationType trigger_reason_for_log,
                              std::uint64_t current_timestamp_ns);

    void run_idle_state(const AggregatedThreatState& threats,
                        std::uint64_t current_timestamp_ns);
    void run_yellow_state(const AggregatedThreatState& threats,
                         std::uint64_t current_timestamp_ns);
    void run_red_state(const AggregatedThreatState& threats,
                       std::uint64_t current_timestamp_ns);
    void run_manual_override_state(std::uint64_t current_timestamp_ns);

    void enter_yellow(std::uint64_t current_timestamp_ns);
    void enter_red(const AggregatedThreatState& threats, std::uint64_t current_timestamp_ns);
    void enter_passive_safety(const AggregatedThreatState& threats,
                              std::uint64_t current_timestamp_ns);
    void enter_park_brake_lock(std::uint64_t current_timestamp_ns);
    void enter_manual_override(const AggregatedThreatState& threats,
                               std::uint64_t current_timestamp_ns);
    void enter_idle();

    void drive_yellow_hmi(float ttc_seconds);
    void drive_hydraulic_release_ramp(std::uint64_t current_timestamp_ns);

    void emit_blackbox_trigger(BlackBoxActivationType type, std::uint32_t target_id,
                               float ttc_seconds, std::uint64_t timestamp_ns);
    // Mejora #7: intenta reenviar un evento de caja negra que no pudo
    // publicarse en un ciclo anterior por saturacion del bus.
    void retry_pending_blackbox_trigger();

    // Mejora #9: registra en salud el resultado (eco) de un comando de
    // actuador. is_critical_channel distingue canales de seguridad critica.
    void record_actuator_ack(bool acknowledged, bool is_critical_channel);

    ActuationConfig m_config;
    DecisionZoneBus& m_input_bus;
    BlackBoxTriggerBus& m_blackbox_trigger_bus;
    const HostSpeedTelemetry& m_host_speed_source;
    const OverrideButtonTelemetry& m_override_button_source;
    PhysicalActuatorInterface& m_actuators;

    std::array<ActiveThreatSlot, kThreatTableCapacity> m_threat_table{};

    ActuationState m_state = ActuationState::Idle;

    // Temporizacion del boton de anulacion manual.
    bool m_override_button_was_pressed = false;
    std::uint64_t m_override_press_start_ns = 0;

    // Mejora #2: ID del objetivo que era "mas critico" en el instante de
    // entrar a ManualOverrideDisengaged. Si el objetivo mas critico cambia
    // mientras se esta en ese estado, y su zona es Amarilla o Roja, se
    // aborta la supresion (Anti-Panic Override Abort).
    std::uint32_t m_last_active_override_target_id = 0;

    // Temporizacion de la rampa de liberacion hidraulica al salir de
    // Zona Amarilla sin escalar a Zona Roja.
    bool m_releasing_hydraulic_preload = false;
    std::uint64_t m_release_ramp_start_ns = 0;
    float m_hydraulic_level_at_release_start_bar = 0.0f;

    // Mejora #1: instante (timestamp externo) en que se entro a
    // RedEmergency por ultima vez, para exigir el tiempo minimo de
    // permanencia.
    std::uint64_t m_red_state_entry_ns = 0;

    // Mejora #3: watchdog de tiempo real, independiente del timestamp
    // externo.
    bool m_has_ticked_before = false;
    std::chrono::steady_clock::time_point m_last_real_tick_time{};
    std::uint64_t m_last_seen_external_timestamp_ns = 0;

    // Mejora #7: bandera de reintento estatico para un unico evento de
    // caja negra pendiente de reenvio.
    bool m_blackbox_retry_pending = false;
    BlackBoxTriggerEvent m_blackbox_retry_event{};

    ActuationHealthCounters m_health;
};

}  // namespace tg360::sensing
