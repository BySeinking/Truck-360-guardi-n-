cmake_minimum_required(VERSION 3.16)
project(tg360 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

# -----------------------------------------------------------------------------
# Biblioteca principal: los 6 modulos + tipos compartidos del bus.
# -----------------------------------------------------------------------------
add_library(tg360_core STATIC
  src/module1_ingestion/tg360_module1_udp_ingestion.cpp
  src/module1_ingestion/tg360_socket_wrapper.cpp
  src/module2_cascade_filter/tg360_module2_cascade_filter.cpp
  src/module3_ttc_core/tg360_module3_ttc_core.cpp
  src/module4_actuation/tg360_module4_actuation_state_machine.cpp
  src/module5_blackbox/tg360_module5_blackbox.cpp
  src/module6_environmental/tg360_module6_environmental_telemetry.cpp
)

target_include_directories(tg360_core PUBLIC
  src/common
  src/module1_ingestion
  src/module2_cascade_filter
  src/module3_ttc_core
  src/module4_actuation
  src/module5_blackbox
  src/module6_environmental
)

find_package(Threads REQUIRED)
target_link_libraries(tg360_core PUBLIC Threads::Threads)

# std::atomic<T> para T > 8 bytes (p. ej. GpsFixSample, dos double) requiere
# libatomic en algunas plataformas (glibc/x86-64, y ciertos objetivos ARM
# sin soporte nativo de LDXP/STXP de 128 bits). Se enlaza de forma
# condicional segun el compilador.
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_link_libraries(tg360_core PUBLIC atomic)
endif()

# -----------------------------------------------------------------------------
# Pruebas de integracion end-to-end (opcional, activado por defecto en
# builds de desarrollo; ver tests/README.md).
# -----------------------------------------------------------------------------
option(TG360_BUILD_TESTS "Compilar las pruebas de integracion" ON)

if(TG360_BUILD_TESTS)
  enable_testing()
  add_executable(tg360_integration_test tests/test_full_integration.cpp)
  target_link_libraries(tg360_integration_test PRIVATE tg360_core)
  add_test(NAME integration_end_to_end COMMAND tg360_integration_test)
endif()
