// Prueba de integracion end-to-end: NO es parte del repositorio final,
// existe unicamente para verificar honestamente que los 6 modulos
// compilan y se comunican correctamente a traves de bus_types.hpp
// unificado antes de empaquetar la documentacion de GitHub.
#include "tg360_module1_udp_ingestion.hpp"
#include "tg360_module2_cascade_filter.hpp"
#include "tg360_module3_ttc_core.hpp"
#include "tg360_module4_actuation_state_machine.hpp"
#include "tg360_module5_blackbox.hpp"
#include "tg360_module6_environmental_telemetry.hpp"

#include <iostream>

using namespace tg360::sensing;

class MockActuator : public PhysicalActuatorInterface {
public:
    bool set_visual_alert(bool, float, float) override { return true; }
    bool set_audio_alert(bool, float, float) override { return true; }
    bool set_hydraulic_preload_bar(float) override { return true; }
    bool request_autonomous_deceleration(float) override { return true; }
    bool release_autonomous_deceleration() override { return true; }
    bool set_engine_torque_override(bool) override { return true; }
    bool set_steering_esp_collaborative_mode(bool) override { return true; }
    bool engage_permanent_park_brake_lock() override { return true; }
    bool trigger_passive_safety_deployment() override { return true; }
    bool disengage_cms_to_manual_control() override { return true; }
    bool clear_all_actuators() override { return true; }
};

class MockStorage : public NonVolatileEventStorageInterface {
public:
    bool store_event(const EncodedBlackBoxRecord&) override { return true; }
};

class MockUplink : public TelemetryUplinkInterface {
public:
    bool enqueue_event_for_uplink(const EncodedBlackBoxRecord&) override { return true; }
    bool enqueue_fragment_for_uplink(const UplinkFragment&) override { return true; }
};

class MockHsm : public HardwareSecurityModuleInterface {
public:
    bool sign_block(const std::uint8_t*, std::size_t,
                     std::array<std::uint8_t, kMaxSignatureBytes>&, std::size_t&) override {
        return true;
    }
};

class VehicleClassSource : public TargetClassificationSource {
public:
    TargetClassCode classification_for(std::uint32_t) const override {
        return TargetClassCode::Vehicle;
    }
};

int main() {
    int failures = 0;
    auto check = [&](bool cond, const char* what) {
        if (!cond) { std::cout << "FALLO: " << what << "\n"; failures++; }
        else std::cout << "OK: " << what << "\n";
    };

    // --- Buses inter-modulo ---
    RadarFrameBus bus_1_2;
    ValidatedTargetBus bus_2_3;
    DecisionZoneBus bus_3_4;
    BlackBoxTriggerBus bus_4_5;

    // --- Telemetria continua compartida ---
    HostSpeedTelemetry host_speed(20.0f);
    HostLongitudinalAccelTelemetry host_accel(0.0f);
    EnvironmentalTelemetry environment;             // Modulo 6 escribe, Modulo 2 y 3 leen
    RoadGradeTelemetry road_grade(0.0f);
    OverrideButtonTelemetry override_button(false);
    GpsTelemetry gps(GpsFixSample{13.6929, -89.2182}); // San Salvador
    RainFogSensorTelemetry rain_fog_sensor(RainFogSensorRawSample{0.0f, 2000.0f});
    AmbientLightSensorTelemetry light_sensor(1000.0f);

    // --- Interfaces de hardware (mocks) ---
    MockActuator actuators;
    MockStorage storage;
    MockUplink uplink;
    MockHsm hsm;
    VehicleClassSource classification;

    // --- Construccion de los 6 modulos, exactamente como se integrarian ---
    UdpIngestionConfig cfg1;
    cfg1.listen_port = 45555;
    UdpRadarIngestionModule module1(cfg1, bus_1_2);

    CascadeFilterConfig cfg2;
    CascadeFalsePositiveFilterModule module2(cfg2, bus_1_2, bus_2_3, host_speed, host_accel,
                                              environment);

    TTCCoreConfig cfg3;
    cfg3.enable_latency_validation = false; // Simplifica la prueba de integracion
    TTCMultilayerCoreModule module3(cfg3, bus_2_3, bus_3_4, host_speed, environment, road_grade,
                                     classification);

    ActuationConfig cfg4;
    ActuationStateMachineModule module4(cfg4, bus_3_4, bus_4_5, host_speed, override_button,
                                         actuators);

    BlackBoxConfig cfg5;
    BlackBoxRecorderModule module5(cfg5, bus_4_5, host_speed, gps, storage, uplink, hsm);

    EnvironmentalTelemetryConfig cfg6;
    EnvironmentalTelemetryModule module6(cfg6, rain_fog_sensor, light_sensor, environment);

    check(true, "los 6 modulos se construyen y enlazan sin errores de tipos (compilacion + wiring)");

    // --- Ciclo end-to-end: Modulo 6 primero (produce EnvironmentalTelemetry) ---
    module6.tick();
    check(!environment.read().rain_or_fog_active, "Modulo 6 produce EnvironmentalTelemetry inicial (sin lluvia)");

    // --- Inyectamos una trama de radar directamente en el bus 1->2 (sin
    // pasar por el socket real) simulando un objeto en colision inminente. ---
    RadarFrame frame{};
    frame.timestamp_ns = 1'000'000'000ULL;
    frame.sequence_id = 1;
    frame.sensor_id = 0;
    frame.num_targets = 1;
    frame.targets[0].id = 1;
    frame.targets[0].distance_x = 12.0f;   // 12 m
    frame.targets[0].distance_y = 0.0f;
    frame.targets[0].relative_velocity = -10.0f; // cierre a 10 m/s -> TTC ~1.2s (Rojo)
    frame.targets[0].relative_accel = 0.0f;
    frame.targets[0].confidence = 0.95f;
    bus_1_2.push(frame);

    // --- Construimos suficiente historial de persistencia en Modulo 2 (~35 frames) ---
    std::uint64_t ts = frame.timestamp_ns;
    for (int i = 0; i < 35; ++i) {
        RadarFrame f = frame;
        f.timestamp_ns = ts;
        f.sequence_id = static_cast<std::uint32_t>(i + 1);
        bus_1_2.push(f);
        module2.process_available_frames();
        module3.process_available_targets();
        module4.tick(ts);
        ts += 50'000'000ULL;
    }

    check(module2.health().targets_validated_emitted.load() > 0,
          "Modulo 2 valida y emite el objetivo hacia Modulo 3 (cascada de filtrado real)");
    check(module3.health().zone_red_count.load() > 0,
          "Modulo 3 calcula TTC y clasifica Zona Roja para el objetivo (nucleo TTC real)");
    check(module4.current_state() == ActuationState::RedEmergency,
          "Modulo 4 reacciona a la Zona Roja y entra en RedEmergency (maquina de estados real)");

    // --- Drenamos el disparo hacia Modulo 5 y verificamos la caja negra ---
    module5.tick(HistoricalSample{}, ts);
    check(module5.health().triggers_received.load() > 0,
          "Modulo 5 recibe el disparo de caja negra emitido por Modulo 4 (BlackBoxTriggerBus real)");

    std::cout << "\n";
    if (failures == 0) {
        std::cout << "INTEGRACION END-TO-END: TODOS LOS MODULOS SE COMUNICAN CORRECTAMENTE\n";
        return 0;
    }
    std::cout << failures << " FALLO(S) DE INTEGRACION\n";
    return 1;
}
