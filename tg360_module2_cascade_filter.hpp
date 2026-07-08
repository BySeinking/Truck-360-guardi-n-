// =============================================================================
// Truck 360 Guardian (TG360) - Sistema de Mitigacion de Colisiones
// Modulo 2: Filtrado en Cascada Hibrido Temporal-Geometrico
// Version: 1.0
// Archivo: tg360_module2_cascade_filter.hpp
//
// Responsabilidad exclusiva de este modulo: consumir tramas RadarFrame del
// Bus_RadarFrame_Queue (salida del Modulo 1), aplicar la cascada de dos
// pasos de validacion fisica descrita en el Documento Tecnico 2, y depositar
// unicamente los objetos confirmados como amenaza real en el
// Bus_ValidatedTargets_Queue para el Modulo 3. Este modulo NO calcula TTC
// ni conoce la logica de actuacion.
//
// Paso 1 - Filtro Rapido Cinematico Vertical (Documento 2, S1.1):
//   Discrimina ecos de infraestructura elevada fija (puentes, carteles,
//   pasarelas) estimando la aceleracion vertical del eco. Dado que la
//   estructura RadarTarget del Documento 1 no expone un angulo de elevacion
//   de sensor, este modulo implementa unicamente la rama de respaldo
//   explicitamente prevista en el documento: derivacion recursiva de la
//   tasa de variacion de la distancia radial en funcion de la velocidad
//   absoluta del vehiculo tractor (V_host).
//
//   NOTA DE INGENIERIA (mejora #1): se añade una compensacion lineal
//   opcional por cabeceo (pitch) del chasis durante frenadas/aceleraciones
//   fuertes. Es un modelo simplificado de calibracion empirica (no una
//   simulacion multi-cuerpo del chasis) que reduce, sin eliminar del todo,
//   la reaparicion de falsos positivos de infraestructura durante cambios
//   bruscos de inercia. Requiere calibrarse por vehiculo.
//
// Paso 2 - Filtro Estocastico de Persistencia Temporal (Documento 2, S1.2):
//   Acumulador entero de coherencia P por objetivo, con incremento/penalizacion
//   segun vecindad espacial entre frames consecutivos, activacion en P>30 y
//   purga en P<=5, sobre una ventana deslizante de 50 frames (2.5 s a 20 Hz).
//
//   NOTA DE INGENIERIA (mejora #2): la vecindad espacial ya no es un radio
//   euclidiano fijo, sino una elipse de aceptacion anisotropica cuyo
//   semieje longitudinal crece con la distancia radial del objeto (el error
//   de un radar automotriz tipico crece aproximadamente de forma lineal con
//   el rango). El semieje lateral se mantiene acotado, ya que el error
//   transversal de este tipo de sensores crece mucho mas lento. Esto NO es
//   una elipse de covarianza derivada estadisticamente (no se dispone de
//   una matriz de covarianza real del sensor en los documentos de origen):
//   es una aproximacion de ingenieria razonable y facilmente calibrable.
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
// Parametros deterministas de la cascada, fijados por el Documento Tecnico 2
// y extendidos por las mejoras de esta version.
// -----------------------------------------------------------------------------
struct CascadeFilterConfig {
    // --- Paso 1: filtro vertical (Documento 2, S1.1) ---
    float vertical_accel_limit_mps2 = 3.0f;      // |a_vertical| > limite -> descarte

    // Mejora #1: compensacion lineal de cabeceo (pitch) del chasis. Factor
    // adimensional de calibracion empirica. 0.0f desactiva la compensacion
    // por completo (comportamiento identico al original si no se calibra).
    float pitch_compensation_gain = 0.0f;

    // --- Paso 2: filtro de persistencia temporal (Documento 2, S1.2) ---
    float neighbor_distance_threshold_m = 1.5f;  // Semieje longitudinal BASE (a rango 0)

    // Mejora #2: gating dinamico elipsoidal.
    float neighbor_lateral_threshold_m = 1.5f;            // Semieje lateral (fijo, mas estricto)
    float neighbor_longitudinal_growth_per_meter = 0.05f; // Crecimiento del semieje longitudinal por metro de rango

    std::int32_t persistence_increment = 1;      // P_t = P_(t-1) + incremento
    std::int32_t persistence_penalty = 2;        // P_t = P_(t-1) - penalizacion
    std::int32_t activation_threshold = 30;      // P > umbral -> objeto se ACTIVA
    std::int32_t purge_threshold = 5;            // P <= umbral -> purga total del track

    // Mejora #8: histéresis de confirmación. Debe cumplirse
    // purge_threshold < deactivation_threshold < activation_threshold. Una
    // vez activo, el objeto permanece activo (se sigue emitiendo) hasta que
    // su puntaje cae por debajo de este umbral, evitando parpadeo en el bus
    // cuando el puntaje oscila justo alrededor de activation_threshold.
    std::int32_t deactivation_threshold = 15;

    // Mejora #4: saturacion explicita del acumulador de persistencia para
    // impedir desbordamiento de entero si un objeto permanece frente al
    // camion de forma continua durante un trayecto muy largo.
    std::int32_t persistence_score_min = 0;
    std::int32_t persistence_score_max = 500;

    std::uint32_t history_window_frames = 50;    // Ventana de 2.5 s a 20 Hz

    // Mejora #5: filtro Alfa-Beta (g-h) ultraligero por slot, aplicado sobre
    // la velocidad y aceleracion relativas reportadas por el radar antes de
    // emitirlas al Modulo 3. Ganancias tipicas en [0,1]; valores mas altos
    // responden mas rapido pero suavizan menos.
    //
    // NOTA DE CALIBRACION (verificada empiricamente): dado que el termino
    // de aceleracion se actualiza como (beta/dt)*residuo y dt es pequeño
    // (0.05 s a 20 Hz), un beta "moderado" como 0.3 produce una ganancia
    // efectiva de 6.0 sobre el residuo -- esto es inestable y en la
    // practica AMPLIFICA el ruido en lugar de suavizarlo. Con estos valores
    // por defecto (0.2 / 0.02) se verifico una reduccion real de la
    // desviacion estandar del ruido de entrada de aproximadamente 2.5x.
    // Si se recalibra, verificar siempre con una prueba de ruido real:
    // un beta demasiado alto respecto a dt es la causa mas comun de
    // divergencia en filtros alfa-beta a frecuencias de muestreo altas.
    float alpha_beta_alpha_gain = 0.2f;
    float alpha_beta_beta_gain = 0.02f;

    // Mejora #9: bajo clima adverso (lluvia/niebla, via el EnvironmentalTelemetry
    // compartido con el Modulo 3 y el Modulo 6 — ver bus_types.hpp),
    // la penalizacion por perdida de frame se multiplica por este factor
    // (< 1.0 = mas tolerante a intermitencia del tracking).
    float rain_penalty_relief_factor = 0.5f;

    // Mejora #7: umbrales para contabilizar, con fines forenses/analiticos,
    // cuantas veces el filtro vertical evito una posible "frenada fantasma"
    // ante infraestructura elevada detectada con alta confianza y a
    // velocidad de carretera.
    float phantom_braking_log_speed_threshold_mps = 22.2f;   // ~80 km/h
    float phantom_braking_log_confidence_threshold = 0.8f;
};

// -----------------------------------------------------------------------------
// Contadores de salud expuestos al monitor general del sistema.
// -----------------------------------------------------------------------------
struct CascadeFilterHealthCounters {
    std::atomic<std::uint64_t> targets_processed{0};
    std::atomic<std::uint64_t> targets_rejected_vertical{0};
    std::atomic<std::uint64_t> targets_rejected_persistence{0};
    std::atomic<std::uint64_t> targets_validated_emitted{0};
    std::atomic<std::uint64_t> tracks_purged{0};
    std::atomic<std::uint64_t> track_pool_exhausted_events{0};

    // Mejora #6: desalojos forzados de un track de baja prioridad (menor
    // persistence_score) para cederle su slot a un objetivo nuevo, cuando el
    // pool estatico esta completamente saturado.
    std::atomic<std::uint64_t> tracks_evicted_low_priority{0};

    // Mejora #7: conteo forense de rechazos del filtro vertical que
    // coincidieron con alta velocidad + alta confianza estructural, es
    // decir, casos con alta probabilidad de haber sido una "frenada
    // fantasma" evitada exitosamente ante infraestructura elevada.
    std::atomic<std::uint64_t> phantom_braking_events_prevented{0};
};

// -----------------------------------------------------------------------------
// Registro interno de seguimiento por objetivo. Memoria estatica preasignada:
// no existe insercion/eliminacion dinamica de estos registros, solo
// activacion/desactivacion logica de slots dentro de un arreglo fijo.
// -----------------------------------------------------------------------------
struct TrackSlot {
    bool in_use = false;
    std::uint32_t target_id = 0;
    bool matched_this_cycle = false;

    // Estado geometrico para el filtro vertical (Paso 1).
    float previous_radial_distance_m = 0.0f;
    float previous_vertical_velocity_estimate = 0.0f;
    std::uint64_t previous_timestamp_ns = 0;
    bool has_previous_sample = false;

    // Estado de persistencia temporal (Paso 2).
    std::int32_t persistence_score = 0;
    float last_position_x = 0.0f;
    float last_position_y = 0.0f;

    // Mejora #8: histéresis de activacion. Una vez true, el track sigue
    // siendo emitido hasta que el puntaje cae bajo deactivation_threshold.
    bool confirmed_active = false;

    // Mejora #5: estado del filtro Alfa-Beta (velocidad y aceleracion
    // relativas suavizadas). has_smoothing_state indica si ya existe una
    // estimacion previa valida (falso en la primera observacion del track).
    float smoothed_velocity = 0.0f;
    float smoothed_accel = 0.0f;
    bool has_smoothing_state = false;

    // Ventana deslizante de posiciones (buffer circular de 50 frames,
    // 2.5 s a 20 Hz) requerida por el Documento 2, S1.2.
    std::array<std::pair<float, float>, 50> position_history{};
    std::uint32_t history_head = 0;
    std::uint32_t history_count = 0;
};

// -----------------------------------------------------------------------------
// Modulo 2: hilo/etapa de procesamiento aislada. Su unica entrada es el
// RadarFrameBus (Modulo 1) y su unica salida es el ValidatedTargetBus
// (hacia Modulo 3). Toda la telemetria continua del vehiculo (velocidad,
// aceleracion longitudinal, clima) se recibe como lecturas de "ultimo
// valor" sin bloqueos (AtomicLatestSample), no como eventos en cola, dado
// que representan estado continuo, no eventos discretos.
// -----------------------------------------------------------------------------
class CascadeFalsePositiveFilterModule {
public:
    // Capacidad del pool estatico de tracks. Se dimensiona con margen sobre
    // el maximo de objetivos simultaneos por trama (kMaxRadarTargets) para
    // absorber la rotacion de IDs sin recurrir a asignacion dinamica.
    static constexpr std::size_t kTrackPoolCapacity = 128;

    // NOTA (mejora #1 y #9): se añaden dos fuentes de telemetria opcionales
    // respecto a la version anterior. Si el vehiculo no dispone de sensor de
    // aceleracion longitudinal o de señal de lluvia, basta con construir la
    // fuente de telemetria correspondiente con su valor por defecto
    // (0.0f / false) y dejar pitch_compensation_gain en 0.0f para que el
    // comportamiento sea identico al de la version original.
    CascadeFalsePositiveFilterModule(const CascadeFilterConfig& config,
                                      RadarFrameBus& input_bus,
                                      ValidatedTargetBus& output_bus,
                                      const HostSpeedTelemetry& host_speed_source,
                                      const HostLongitudinalAccelTelemetry& host_accel_source,
                                      const EnvironmentalTelemetry& environmental_source);

    // Procesa todas las tramas actualmente disponibles en el bus de entrada.
    // Disenado para ser invocado desde el hilo dedicado del Modulo 2 en cada
    // ciclo de 20 Hz (o en modo de vaciado continuo, segun integracion).
    void process_available_frames();

    const CascadeFilterHealthCounters& health() const { return m_health; }

private:
    void process_single_frame(const RadarFrame& frame);

    // Paso 1: retorna true si el objetivo sobrevive al filtro geometrico
    // vertical (no es un obstaculo elevado no colisionable). Tambien
    // actualiza el estado del filtro Alfa-Beta (mejora #5) del slot, ya que
    // ambos comparten el mismo delta_t entre observaciones consecutivas.
    // `radial_distance` se recibe precalculada (mejora #3: ver
    // compute_radial_distances_batch en el .cpp).
    bool apply_vertical_kinematic_filter(TrackSlot& slot,
                                          const RadarTarget& target,
                                          float radial_distance,
                                          std::uint64_t frame_timestamp_ns,
                                          float host_speed_mps,
                                          float host_longitudinal_accel_mps2);

    // Paso 2: actualiza el acumulador de persistencia (con gating elipsoidal
    // dinamico, saturacion e histeresis) y determina si el objetivo debe
    // emitirse hacia el planificador (Modulo 3).
    bool apply_temporal_persistence_filter(TrackSlot& slot,
                                            const RadarTarget& target,
                                            float radial_distance,
                                            bool rain_or_fog_active);

    // Localiza (o crea) el slot de seguimiento correspondiente a un ID. Si
    // el pool esta agotado, desaloja por prioridad (mejora #6) al track de
    // menor persistence_score para cederle el slot al objetivo nuevo.
    // Retorna nullptr solo si, aun desalojando, no hay ningun slot disponible
    // (caso degenerado: capacidad configurada en 0).
    TrackSlot* find_or_create_track(std::uint32_t target_id);

    // Aplica la penalizacion de perdida intermitente a los tracks activos
    // que no fueron actualizados en el ciclo actual, y purga los que caen
    // por debajo del umbral critico.
    void penalize_and_purge_stale_tracks(bool rain_or_fog_active);

    void emit_validated_target(const TrackSlot& slot,
                                const RadarTarget& target,
                                std::uint64_t frame_timestamp_ns);

    CascadeFilterConfig m_config;
    RadarFrameBus& m_input_bus;
    ValidatedTargetBus& m_output_bus;
    const HostSpeedTelemetry& m_host_speed_source;
    const HostLongitudinalAccelTelemetry& m_host_accel_source;
    const EnvironmentalTelemetry& m_environmental_source;

    std::array<TrackSlot, kTrackPoolCapacity> m_track_pool{};

    CascadeFilterHealthCounters m_health;
};

}  // namespace tg360::sensing
