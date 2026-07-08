// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 4: Maquina de Estados de Actuacion y HMI
// Version: 1.0
// Archivo: tg360_module4_actuation_state_machine.cpp
//
// Implementacion determinista, sin asignacion dinamica. Contenido
// original. Autor / Propiedad: Jose Eduardo Beltran Palacios.
// =============================================================================
#include "tg360_module4_actuation_state_machine.hpp"

#include <algorithm>
#include <cmath>

namespace tg360::sensing {

namespace {

inline constexpr float kNanosecondsPerSecond = 1.0e9f;

// Interpolacion lineal simple, con acotamiento a los extremos del rango.
inline float lerp(float a, float b, float t) {
    t = std::clamp(t, 0.0f, 1.0f);
    return a + (b - a) * t;
}

// Interpolacion lineal por tramos sobre 3 anclas ordenadas de forma
// decreciente en TTC (ttc_hi > ttc_mid > ttc_lo), tal como especifica el
// Documento Tecnico 3, S1.1 para LED y audio.
inline float piecewise_interpolate(float ttc, float ttc_hi, float val_hi, float ttc_mid,
                                    float val_mid, float ttc_lo, float val_lo) {
    if (ttc >= ttc_hi) {
        return val_hi;
    }
    if (ttc <= ttc_lo) {
        return val_lo;
    }
    if (ttc > ttc_mid) {
        const float t = (ttc_hi - ttc) / (ttc_hi - ttc_mid);
        return lerp(val_hi, val_mid, t);
    }
    const float t = (ttc_mid - ttc) / (ttc_mid - ttc_lo);
    return lerp(val_mid, val_lo, t);
}

// Mejora #4: comparador de prioridad de desalojo. Un slot es "de menor
// prioridad" que otro si esta en una zona de riesgo menor, o si estando en
// la MISMA zona, tiene un TTC mayor (menos urgente).
inline bool is_lower_eviction_priority(const ActiveThreatSlot& candidate,
                                       const ActiveThreatSlot& current_lowest) {
    if (candidate.zone != current_lowest.zone) {
        return candidate.zone < current_lowest.zone;
    }
    return candidate.ttc_seconds > current_lowest.ttc_seconds;
}

}  // namespace

ActuationStateMachineModule::ActuationStateMachineModule(
    const ActuationConfig& config,
    DecisionZoneBus& input_bus,
    BlackBoxTriggerBus& blackbox_trigger_bus,
    const HostSpeedTelemetry& host_speed_source,
    const OverrideButtonTelemetry& override_button_source,
    PhysicalActuatorInterface& actuators)
    : m_config(config),
      m_input_bus(input_bus),
      m_blackbox_trigger_bus(blackbox_trigger_bus),
      m_host_speed_source(host_speed_source),
      m_override_button_source(override_button_source),
      m_actuators(actuators) {
    // Mejora #5: saneamiento defensivo de la configuracion en construccion.
    // Ninguna magnitud de deceleracion configurada puede exceder el techo
    // fisico absoluto, independientemente de lo que se haya pasado en
    // ActuationConfig (protege contra una configuracion corrupta o mal
    // calibrada).
    m_config.autonomous_deceleration_mps2 =
        std::clamp(m_config.autonomous_deceleration_mps2, 0.0f, m_config.absolute_max_deceleration_mps2);
}

void ActuationStateMachineModule::record_actuator_ack(bool acknowledged, bool is_critical_channel) {
    if (!acknowledged) {
        m_health.actuator_ack_faults.fetch_add(1, std::memory_order_relaxed);
        if (is_critical_channel) {
            m_health.critical_actuator_ack_faults.fetch_add(1, std::memory_order_relaxed);
        }
    }
}

void ActuationStateMachineModule::emit_blackbox_trigger(BlackBoxActivationType type,
                                                          std::uint32_t target_id,
                                                          float ttc_seconds,
                                                          std::uint64_t timestamp_ns) {
    BlackBoxTriggerEvent event{};
    event.activation_type = type;
    event.causing_target_id = target_id;
    event.ttc_at_trigger_seconds = ttc_seconds;
    event.timestamp_ns = timestamp_ns;

    if (m_blackbox_trigger_bus.push(event)) {
        return;
    }

    // Mejora #7: el bus hacia el Modulo 5 esta lleno. En lugar de perder el
    // disparo en silencio, se cuenta la perdida y se activa una bandera de
    // reintento estatico (sticky flag) para reenviarlo en el proximo ciclo
    // disponible (ver retry_pending_blackbox_trigger, invocada al inicio de
    // tick()).
    m_health.blackbox_events_lost.fetch_add(1, std::memory_order_relaxed);

    if (!m_blackbox_retry_pending) {
        m_blackbox_retry_pending = true;
        m_blackbox_retry_event = event;
    }
    // Si YA habia un evento pendiente de reintento (caso extremo: dos
    // disparos consecutivos con el bus del Modulo 5 saturado), se conserva
    // deliberadamente el mas ANTIGUO: marca el inicio real del incidente
    // forense, que es la informacion mas valiosa de preservar. La perdida
    // adicional ya quedo contabilizada arriba en blackbox_events_lost.
}

void ActuationStateMachineModule::retry_pending_blackbox_trigger() {
    if (!m_blackbox_retry_pending) {
        return;
    }
    if (m_blackbox_trigger_bus.push(m_blackbox_retry_event)) {
        m_blackbox_retry_pending = false;
        m_health.blackbox_events_retried_ok.fetch_add(1, std::memory_order_relaxed);
    }
    // Si sigue lleno, se reintentara de nuevo en el proximo tick().
}

void ActuationStateMachineModule::ingest_available_events(std::uint64_t current_timestamp_ns) {
    DecisionZoneEvent event{};
    while (m_input_bus.pop(event)) {
        m_health.events_processed.fetch_add(1, std::memory_order_relaxed);

        ActiveThreatSlot* target_slot = nullptr;
        ActiveThreatSlot* free_slot = nullptr;
        ActiveThreatSlot* lowest_priority_slot = nullptr;

        for (auto& slot : m_threat_table) {
            if (slot.in_use && slot.target_id == event.target_id) {
                target_slot = &slot;
                break;
            }
            if (!slot.in_use && free_slot == nullptr) {
                free_slot = &slot;
            }
            if (slot.in_use &&
                (lowest_priority_slot == nullptr || is_lower_eviction_priority(slot, *lowest_priority_slot))) {
                lowest_priority_slot = &slot;
            }
        }

        if (target_slot == nullptr) {
            if (free_slot != nullptr) {
                target_slot = free_slot;
                target_slot->in_use = true;
                target_slot->target_id = event.target_id;
            } else {
                m_health.threat_table_exhausted_events.fetch_add(1, std::memory_order_relaxed);

                // Mejora #4: desalojo por severidad cinematica. Solo se
                // desaloja si el evento ENTRANTE es de igual o mayor
                // severidad que el slot candidato mas debil: nunca se
                // sacrifica una amenaza mas importante por una menos
                // urgente.
                if (lowest_priority_slot != nullptr && event.zone >= lowest_priority_slot->zone) {
                    m_health.threats_evicted_low_priority.fetch_add(1, std::memory_order_relaxed);
                    *lowest_priority_slot = ActiveThreatSlot{};
                    lowest_priority_slot->in_use = true;
                    lowest_priority_slot->target_id = event.target_id;
                    target_slot = lowest_priority_slot;
                } else {
                    continue;  // Se descarta esta actualizacion puntual.
                }
            }
        }

        target_slot->zone = event.zone;
        target_slot->ttc_seconds = event.ttc_final_seconds;
        target_slot->passive_trigger = event.trigger_passive_safety;
        target_slot->last_update_ns = current_timestamp_ns;
    }
}

void ActuationStateMachineModule::purge_stale_threats(std::uint64_t current_timestamp_ns) {
    const std::uint64_t timeout_ns = static_cast<std::uint64_t>(
        m_config.threat_staleness_timeout_seconds * kNanosecondsPerSecond);

    for (auto& slot : m_threat_table) {
        if (!slot.in_use) {
            continue;
        }
        if (current_timestamp_ns > slot.last_update_ns &&
            (current_timestamp_ns - slot.last_update_ns) > timeout_ns) {
            slot.in_use = false; // El Modulo 2/3 dejo de reportar este objetivo
        }
    }
}

ActuationStateMachineModule::AggregatedThreatState
ActuationStateMachineModule::aggregate_current_threats() const {
    AggregatedThreatState result{};
    result.most_critical_ttc = 99.9f;

    for (const auto& slot : m_threat_table) {
        if (!slot.in_use) {
            continue;
        }
        result.any_active = true;

        if (slot.passive_trigger) {
            result.any_passive_trigger = true;
        }

        if (slot.zone > result.worst_zone) {
            result.worst_zone = slot.zone;
        }

        if (slot.ttc_seconds < result.most_critical_ttc) {
            result.most_critical_ttc = slot.ttc_seconds;
            result.most_critical_target_id = slot.target_id;
        }
    }

    return result;
}

void ActuationStateMachineModule::update_override_hold_timer(std::uint64_t current_timestamp_ns) {
    const bool pressed_now = m_override_button_source.read();

    if (pressed_now && !m_override_button_was_pressed) {
        m_override_press_start_ns = current_timestamp_ns; // Flanco de subida
    }
    m_override_button_was_pressed = pressed_now;
}

bool ActuationStateMachineModule::check_realtime_watchdog(std::uint64_t current_timestamp_ns) {
    const auto now_steady = std::chrono::steady_clock::now();

    if (!m_has_ticked_before) {
        m_has_ticked_before = true;
        m_last_real_tick_time = now_steady;
        m_last_seen_external_timestamp_ns = current_timestamp_ns;
        return false;
    }

    const double real_elapsed_ms =
        std::chrono::duration<double, std::milli>(now_steady - m_last_real_tick_time).count();

    // Mejora #3: dos condiciones de falla, independientes entre si:
    //  (a) el propio bucle de control (este hilo) tardo demasiado en
    //      volver a invocar tick() -- reloj REAL de pared, ajeno al
    //      timestamp externo.
    //  (b) el timestamp EXTERNO (argumento current_timestamp_ns, tipicamente
    //      derivado de PTP) no avanzo en absoluto pese a que si transcurrio
    //      tiempo real suficiente -- indica una fuente de tiempo externa
    //      congelada o corrupta rio arriba, un fallo DISTINTO al anterior.
    const bool control_loop_stalled = real_elapsed_ms > m_config.watchdog_max_real_time_gap_ms;
    const bool external_clock_frozen = (current_timestamp_ns == m_last_seen_external_timestamp_ns) &&
                                        (real_elapsed_ms > m_config.watchdog_max_timestamp_stall_ms);

    m_last_real_tick_time = now_steady;
    m_last_seen_external_timestamp_ns = current_timestamp_ns;

    if (control_loop_stalled || external_clock_frozen) {
        m_health.watchdog_failsafe_triggers.fetch_add(1, std::memory_order_relaxed);
        enter_fault_degraded(BlackBoxActivationType::SystemFaultDegraded, current_timestamp_ns);
        return true;
    }

    return false;
}

bool ActuationStateMachineModule::validate_vehicle_telemetry() {
    const float host_speed_mps = m_host_speed_source.read();
    if (std::isnan(host_speed_mps) || std::isinf(host_speed_mps)) {
        m_health.telemetry_fault_triggers.fetch_add(1, std::memory_order_relaxed);
        return false;
    }
    return true;
}

void ActuationStateMachineModule::enter_fault_degraded(BlackBoxActivationType trigger_reason_for_log,
                                                        std::uint64_t current_timestamp_ns) {
    // Se libera cualquier actuacion activa: mantener el freno autonomo
    // aplicado de forma indefinida por causa de un fallo interno del
    // propio sistema de control es, en si mismo, un riesgo (por ejemplo,
    // de colision por alcance desde atras), y ya no existe garantia de que
    // los datos que sustentaban esa decision sigan siendo validos.
    record_actuator_ack(m_actuators.release_autonomous_deceleration(), /*is_critical_channel=*/true);
    record_actuator_ack(m_actuators.set_engine_torque_override(false), false);
    record_actuator_ack(m_actuators.set_steering_esp_collaborative_mode(false), false);
    record_actuator_ack(m_actuators.clear_all_actuators(), false);

    for (auto& slot : m_threat_table) {
        slot.in_use = false;
    }
    m_releasing_hydraulic_preload = false;

    emit_blackbox_trigger(trigger_reason_for_log, 0, 99.9f, current_timestamp_ns);

    m_state = ActuationState::FaultDegraded;
}

void ActuationStateMachineModule::tick(std::uint64_t current_timestamp_ns) {
    // Mejora #7: se intenta primero liberar cualquier disparo de caja
    // negra pendiente de un ciclo anterior, antes de generar cualquier
    // evento nuevo en este ciclo.
    retry_pending_blackbox_trigger();

    // Mejora #3: watchdog de tiempo real. Si dispara, ya se transiciono a
    // FaultDegraded dentro de la funcion; el resto de este ciclo se maneja
    // igual que cualquier otro paso por el bloque de estados terminales
    // mas abajo (se sigue drenando el bus para no bloquear al Modulo 3).
    const bool watchdog_triggered = check_realtime_watchdog(current_timestamp_ns);

    // Mejora #6: validacion de telemetria basica ANTES de usarla en
    // cualquier calculo. Si esta corrupta, se fuerza el mismo estado de
    // falla degradada.
    if (!watchdog_triggered && !validate_vehicle_telemetry()) {
        enter_fault_degraded(BlackBoxActivationType::SystemFaultDegraded, current_timestamp_ns);
    }

    if (m_state == ActuationState::PassiveSafetyActivated ||
        m_state == ActuationState::ParkBrakeLocked ||
        m_state == ActuationState::FaultDegraded) {
        // Mejora #8: estados de enclavamiento permanente. Jamas
        // transicionan por si solos; requieren reset_to_idle() explicito
        // con una autorizacion declarada. Se sigue drenando el bus de
        // entrada para no bloquear al Modulo 3, pero no se procesa
        // logica de actuacion ni se actualiza la tabla de amenazas.
        DecisionZoneEvent discard{};
        while (m_input_bus.pop(discard)) {
        }
        return;
    }

    if (m_state == ActuationState::ManualOverrideDisengaged) {
        run_manual_override_state(current_timestamp_ns);
        return;
    }

    update_override_hold_timer(current_timestamp_ns);
    ingest_available_events(current_timestamp_ns);
    purge_stale_threats(current_timestamp_ns);
    const AggregatedThreatState threats = aggregate_current_threats();

    const bool override_held_long_enough =
        m_override_button_source.read() &&
        (static_cast<float>(current_timestamp_ns - m_override_press_start_ns) /
             kNanosecondsPerSecond >=
         m_config.override_hold_required_seconds);

    if (override_held_long_enough) {
        enter_manual_override(threats, current_timestamp_ns);
        return;
    }

    if (threats.any_passive_trigger) {
        enter_passive_safety(threats, current_timestamp_ns);
        return;
    }

    switch (m_state) {
        case ActuationState::Idle:
            run_idle_state(threats, current_timestamp_ns);
            break;
        case ActuationState::YellowAlert:
            run_yellow_state(threats, current_timestamp_ns);
            break;
        case ActuationState::RedEmergency:
            run_red_state(threats, current_timestamp_ns);
            break;
        default:
            break; // Estados terminales ya manejados arriba
    }
}

void ActuationStateMachineModule::run_manual_override_state(std::uint64_t current_timestamp_ns) {
    // Mejora #2 (Anti-Panic Override Abort): a diferencia de los estados de
    // enclavamiento permanente (mejora #8), ManualOverrideDisengaged SI se
    // reevalua en cada ciclo para poder detectar una amenaza nueva y
    // critica que justifique reactivar la proteccion automatica de
    // inmediato, sin esperar una intervencion externa.
    ingest_available_events(current_timestamp_ns);
    purge_stale_threats(current_timestamp_ns);
    const AggregatedThreatState threats = aggregate_current_threats();

    const bool new_critical_threat =
        threats.any_active &&
        (threats.worst_zone == CollisionZone::Red || threats.worst_zone == CollisionZone::Yellow) &&
        threats.most_critical_target_id != m_last_active_override_target_id;

    if (!new_critical_threat) {
        return;
    }

    m_health.manual_override_anti_panic_aborts.fetch_add(1, std::memory_order_relaxed);
    emit_blackbox_trigger(BlackBoxActivationType::AntiPanicOverrideAbort,
                          threats.most_critical_target_id, threats.most_critical_ttc,
                          current_timestamp_ns);

    // Nota de ingenieria: si el conductor sigue sosteniendo fisicamente el
    // boton en este instante, no queremos que la anulacion manual se
    // reactive de inmediato en el ciclo siguiente solo porque el boton
    // "ya llevaba" mas de 3s presionado antes del aborto. Se reinicia el
    // conteo de sostenimiento a partir de AHORA: el conductor debe volver a
    // sostener el boton por 3.0s completos DESPUES del aborto para poder
    // reactivar la anulacion manual.
    m_override_press_start_ns = current_timestamp_ns;

    if (threats.worst_zone == CollisionZone::Red) {
        enter_red(threats, current_timestamp_ns);
    } else {
        enter_yellow(current_timestamp_ns);
        drive_yellow_hmi(threats.most_critical_ttc);
    }
}

void ActuationStateMachineModule::run_idle_state(const AggregatedThreatState& threats,
                                                  std::uint64_t current_timestamp_ns) {
    if (threats.any_active && threats.worst_zone == CollisionZone::Red) {
        enter_red(threats, current_timestamp_ns);
        return;
    }
    if (threats.any_active && threats.worst_zone == CollisionZone::Yellow) {
        enter_yellow(current_timestamp_ns);
        drive_yellow_hmi(threats.most_critical_ttc);
        return;
    }
    record_actuator_ack(m_actuators.clear_all_actuators(), false);
}

void ActuationStateMachineModule::run_yellow_state(const AggregatedThreatState& threats,
                                                     std::uint64_t current_timestamp_ns) {
    if (threats.any_active && threats.worst_zone == CollisionZone::Red) {
        enter_red(threats, current_timestamp_ns);
        return;
    }

    const bool danger_persists =
        threats.any_active && threats.worst_zone == CollisionZone::Yellow;

    if (danger_persists) {
        m_releasing_hydraulic_preload = false;
        drive_yellow_hmi(threats.most_critical_ttc);
        return;
    }

    // Condicion de salida (Documento 3, S1.2): el peligro se normalizo
    // (TTC > 5.0 s o ya no hay objetivos activos). Rampa de liberacion
    // lineal de 2.0 s antes de retornar a Idle.
    if (!m_releasing_hydraulic_preload) {
        m_releasing_hydraulic_preload = true;
        m_release_ramp_start_ns = current_timestamp_ns;
        m_hydraulic_level_at_release_start_bar = m_config.hydraulic_preload_max_bar;
        record_actuator_ack(m_actuators.set_visual_alert(false, 0.0f, 99.9f), false);
        record_actuator_ack(m_actuators.set_audio_alert(false, 0.0f, 0.0f), false);
    }

    drive_hydraulic_release_ramp(current_timestamp_ns);
}

void ActuationStateMachineModule::drive_hydraulic_release_ramp(std::uint64_t current_timestamp_ns) {
    const float elapsed_s = static_cast<float>(current_timestamp_ns - m_release_ramp_start_ns) /
                            kNanosecondsPerSecond;

    if (elapsed_s >= m_config.hydraulic_release_ramp_seconds) {
        record_actuator_ack(m_actuators.set_hydraulic_preload_bar(0.0f), false);
        m_releasing_hydraulic_preload = false;
        enter_idle();
        return;
    }

    const float t = elapsed_s / m_config.hydraulic_release_ramp_seconds;
    float current_level = lerp(m_hydraulic_level_at_release_start_bar, 0.0f, t);

    // Mejora #5: saturacion estricta explicita antes de enviar el valor al
    // actuador. lerp() ya acota internamente t a [0,1], por lo que este
    // camino especifico no podia producir un valor fuera de rango incluso
    // antes de este cambio (a diferencia del patron de resta acumulativa
    // descrito en la mejora original, que no existe literalmente en este
    // codigo); se deja el clamp explicito de todas formas como defensa en
    // profundidad, ya que no tiene costo y es exactamente lo que pide la
    // mejora para cualquier variable de control fisico.
    current_level = std::clamp(current_level, 0.0f, m_config.hydraulic_preload_max_bar);
    record_actuator_ack(m_actuators.set_hydraulic_preload_bar(current_level), false);
}

void ActuationStateMachineModule::run_red_state(const AggregatedThreatState& threats,
                                                 std::uint64_t current_timestamp_ns) {
    const float host_speed_mps = m_host_speed_source.read();

    if (host_speed_mps <= m_config.park_lock_speed_epsilon_mps) {
        enter_park_brake_lock(current_timestamp_ns);
        return;
    }

    // Mejora #1: histeresis TEMPORAL ademas de la histeresis de umbral ya
    // existente. Salida normal: exige tiempo minimo de permanencia Y
    // TTC > red_zone_deactivate_ttc. Valvula de escape: si el TTC sube muy
    // por encima incluso de ese umbral, se permite salir de inmediato sin
    // esperar el tiempo minimo (ver nota de ingenieria en ActuationConfig
    // sobre por que se corrigio el valor de escape sugerido).
    const float elapsed_in_red_s = (current_timestamp_ns > m_red_state_entry_ns)
        ? static_cast<float>(current_timestamp_ns - m_red_state_entry_ns) / kNanosecondsPerSecond
        : 0.0f;
    const bool dwell_satisfied = elapsed_in_red_s >= m_config.red_min_dwell_seconds;
    const float effective_ttc = threats.any_active ? threats.most_critical_ttc : 99.9f;

    const bool normal_exit_ok = dwell_satisfied && effective_ttc > m_config.red_zone_deactivate_ttc;
    const bool escape_valve_ok = effective_ttc > m_config.red_emergency_escape_ttc;
    const bool danger_dissipated = normal_exit_ok || escape_valve_ok;

    if (danger_dissipated) {
        record_actuator_ack(m_actuators.release_autonomous_deceleration(), true);
        record_actuator_ack(m_actuators.set_engine_torque_override(false), false);
        record_actuator_ack(m_actuators.set_steering_esp_collaborative_mode(false), false);

        if (threats.any_active && threats.worst_zone == CollisionZone::Yellow) {
            enter_yellow(current_timestamp_ns);
            drive_yellow_hmi(threats.most_critical_ttc);
        } else {
            enter_idle();
        }
        return;
    }

    // El peligro persiste: se mantiene la autoridad maxima de frenado.
    record_actuator_ack(
        m_actuators.request_autonomous_deceleration(m_config.autonomous_deceleration_mps2), true);
    record_actuator_ack(m_actuators.set_engine_torque_override(true), false);   // Acelerador ignorado
    record_actuator_ack(m_actuators.set_steering_esp_collaborative_mode(true), false); // Direccion colaborativa
}

void ActuationStateMachineModule::drive_yellow_hmi(float ttc_seconds) {
    const float led_freq = piecewise_interpolate(
        ttc_seconds, m_config.yellow_zone_upper_ttc, m_config.led_freq_at_upper_hz,
        m_config.led_freq_mid_ttc, m_config.led_freq_at_mid_hz, m_config.yellow_zone_lower_ttc,
        m_config.led_freq_at_lower_hz);

    const float audio_tone = piecewise_interpolate(
        ttc_seconds, m_config.yellow_zone_upper_ttc, m_config.audio_tone_at_upper_hz,
        m_config.led_freq_mid_ttc, m_config.audio_tone_at_mid_hz, m_config.yellow_zone_lower_ttc,
        m_config.audio_tone_at_lower_hz);

    const float audio_interval = piecewise_interpolate(
        ttc_seconds, m_config.yellow_zone_upper_ttc, m_config.audio_interval_at_upper_s,
        m_config.led_freq_mid_ttc, m_config.audio_interval_at_mid_s,
        m_config.yellow_zone_lower_ttc, m_config.audio_interval_at_lower_s);

    // Precarga hidraulica: interpolacion lineal simple sobre el rango
    // completo de la Zona Amarilla (decision de ingenieria documentada en
    // la configuracion, ver ActuationConfig::hydraulic_preload_*).
    const float urgency_t = (m_config.yellow_zone_upper_ttc - ttc_seconds) /
                             (m_config.yellow_zone_upper_ttc - m_config.yellow_zone_lower_ttc);
    float hydraulic_bar =
        lerp(m_config.hydraulic_preload_min_bar, m_config.hydraulic_preload_max_bar, urgency_t);

    // Mejora #5: saturacion estricta explicita antes de enviar al actuador.
    hydraulic_bar = std::clamp(hydraulic_bar, m_config.hydraulic_preload_min_bar,
                                m_config.hydraulic_preload_max_bar);

    record_actuator_ack(m_actuators.set_visual_alert(true, led_freq, ttc_seconds), false);
    record_actuator_ack(m_actuators.set_audio_alert(true, audio_tone, audio_interval), false);
    record_actuator_ack(m_actuators.set_hydraulic_preload_bar(hydraulic_bar), false);
}

void ActuationStateMachineModule::enter_yellow(std::uint64_t /*current_timestamp_ns*/) {
    if (m_state != ActuationState::YellowAlert) {
        m_health.yellow_activations.fetch_add(1, std::memory_order_relaxed);
    }
    m_state = ActuationState::YellowAlert;
    m_releasing_hydraulic_preload = false;
}

void ActuationStateMachineModule::enter_red(const AggregatedThreatState& threats,
                                             std::uint64_t current_timestamp_ns) {
    if (m_state != ActuationState::RedEmergency) {
        m_health.red_activations.fetch_add(1, std::memory_order_relaxed);
        emit_blackbox_trigger(BlackBoxActivationType::RedBraking, threats.most_critical_target_id,
                               threats.most_critical_ttc, current_timestamp_ns);
        // Mejora #1: se marca el instante de entrada SOLO en una
        // transicion real hacia RedEmergency (no en cada reafirmacion del
        // mismo estado), para que el temporizador de permanencia minima
        // cuente desde el inicio real del evento.
        m_red_state_entry_ns = current_timestamp_ns;
    }
    m_state = ActuationState::RedEmergency;
    record_actuator_ack(m_actuators.set_visual_alert(false, 0.0f, threats.most_critical_ttc), false);
    record_actuator_ack(m_actuators.set_audio_alert(false, 0.0f, 0.0f), false);
    record_actuator_ack(
        m_actuators.request_autonomous_deceleration(m_config.autonomous_deceleration_mps2), true);
    record_actuator_ack(m_actuators.set_engine_torque_override(true), false);
    record_actuator_ack(m_actuators.set_steering_esp_collaborative_mode(true), false);
}

void ActuationStateMachineModule::enter_passive_safety(const AggregatedThreatState& threats,
                                                         std::uint64_t current_timestamp_ns) {
    m_health.passive_safety_activations.fetch_add(1, std::memory_order_relaxed);
    emit_blackbox_trigger(BlackBoxActivationType::CriticalImpact,
                           threats.most_critical_target_id, threats.most_critical_ttc,
                           current_timestamp_ns);
    m_state = ActuationState::PassiveSafetyActivated;
    record_actuator_ack(m_actuators.trigger_passive_safety_deployment(), true);
}

void ActuationStateMachineModule::enter_park_brake_lock(std::uint64_t current_timestamp_ns) {
    m_health.park_brake_lock_activations.fetch_add(1, std::memory_order_relaxed);
    m_state = ActuationState::ParkBrakeLocked;
    record_actuator_ack(m_actuators.engage_permanent_park_brake_lock(), true);
    (void)current_timestamp_ns;
}

void ActuationStateMachineModule::enter_manual_override(const AggregatedThreatState& threats,
                                                         std::uint64_t current_timestamp_ns) {
    m_health.manual_override_activations.fetch_add(1, std::memory_order_relaxed);
    emit_blackbox_trigger(BlackBoxActivationType::ForcedOverride, 0, 99.9f,
                           current_timestamp_ns);
    m_state = ActuationState::ManualOverrideDisengaged;

    // Mejora #2: se recuerda cual era el objetivo mas critico (si alguno)
    // en el instante de entrada, para poder detectar mas adelante si
    // aparece uno DISTINTO mientras la supresion este activa.
    m_last_active_override_target_id = threats.any_active ? threats.most_critical_target_id : 0;

    record_actuator_ack(m_actuators.disengage_cms_to_manual_control(), false);
}

void ActuationStateMachineModule::enter_idle() {
    m_state = ActuationState::Idle;
    record_actuator_ack(m_actuators.clear_all_actuators(), false);
}

void ActuationStateMachineModule::reset_to_idle(ResetAuthorization reason) {
    switch (reason) {
        case ResetAuthorization::IgnitionCycle:
            m_health.ignition_cycle_resets.fetch_add(1, std::memory_order_relaxed);
            break;
        case ResetAuthorization::ServiceTechnicianOverride:
            m_health.service_technician_resets.fetch_add(1, std::memory_order_relaxed);
            break;
    }

    for (auto& slot : m_threat_table) {
        slot.in_use = false;
    }
    m_releasing_hydraulic_preload = false;
    m_override_button_was_pressed = false;
    m_last_active_override_target_id = 0;
    enter_idle();
}

}  // namespace tg360::sensing
