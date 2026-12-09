cmake_minimum_required(VERSION 3.24)
project(TrapAutoTune LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Pure DSP: header-only, no OS dependencies (also built with g++ in WSL).
add_library(ta_dsp INTERFACE)
target_include_directories(ta_dsp INTERFACE src)

enable_testing()
add_executable(test_dsp tests/test_dsp.cpp)
target_link_libraries(test_dsp PRIVATE ta_dsp)
add_test(NAME dsp COMMAND test_dsp)
add_executable(test_tune tests/test_tune.cpp)
target_link_libraries(test_tune PRIVATE ta_dsp)
add_test(NAME tune COMMAND test_tune)

if(WIN32)
  if(MSVC)
    # Static CRT: the .exe runs on a clean Windows 11 without VC++ redistributables.
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
    # Baseline x64 (SSE2) so the DLL also loads on CPUs without AVX2.
    add_compile_options(/W4 /permissive- /utf-8 /fp:fast)
  endif()
  add_library(ta_wasapi STATIC src/platform/windows/wasapi_engine.cpp src/platform/windows/process_loopback.cpp)
  target_link_libraries(ta_wasapi PUBLIC ta_dsp ole32 avrt mmdevapi)
  target_compile_definitions(ta_wasapi PUBLIC WIN32_LEAN_AND_MEAN UNICODE _UNICODE)

  add_executable(trap_passthrough src/app/passthrough_main.cpp)
  target_link_libraries(trap_passthrough PRIVATE ta_wasapi)
  # Hard-tune DSP as a self-contained DLL (static CRT) for other apps via the C ABI.
  add_library(ta_autotune SHARED src/api/ta_autotune.cpp)
  target_link_libraries(ta_autotune PRIVATE ta_dsp ta_wasapi)

endif()
