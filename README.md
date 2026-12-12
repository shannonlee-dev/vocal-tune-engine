# Vocal Tune Engine (Windows, 초저지연)

일반 USB 마이크와 유선 헤드폰으로 쓰는 실시간 보컬 튠 엔진이다.
WSL2에서 개발하고, **네이티브 Windows x64 실행 파일**로 빌드해 실행한다(MSVC, 네이티브 WASAPI).

## Audio Tower 연동

Audio Tower는 `src/api/ta_tune.h`에 정의된 C API v13을 사용한다. 녹음실에서 음정 보정과 반주 녹음을 처리하고, 소리 지도에서 Chrome 소리 캡처와 이중 출력을 제어한다.

Windows 빌드 결과물 `dist/ta_tune.dll`을 Audio Tower의 `speaking_recorder/tune/ta_tune.dll`에 반영한다. API 버전을 변경할 때는 Audio Tower의 `speaking_recorder/tune/native.py`에 있는 `DLL_VERSION`과 함수 선언도 함께 확인한다.

## 기능

- **C API v13:** `ta_monitor_start_dual`은 보정과 음량 적용 뒤의 음성을 두 공유 출력에 보낸다. 두 번째 출력의 독립적인 클록은 별도 FIFO로 보정한다.

- **C API v12:** 특정 앱의 소리만 받을 때는 `ta_loopback_start_process`에 대상 PID를 넘긴다. 해당 프로세스와 자식만 포함하고 0은 거부한다. 기존 반주 녹음과 같은 캡처를 사용한다.

- **튠 DSP:** YIN 음정 검출, 반음 단위·자동 키·수동 키 스냅, 성문 펄스에 맞춘 인과적 TD-PSOLA, 11.3 ms 선행 분석.
- **C API v8, 노이즈 게이트:** 모든 엔진 앞에 바닥 소음을 자동으로 따라가는 노이즈 게이트가 붙는다(`ta_set_gate`, `ta_monitor_set_gate`). 라이브 모니터에서는 같은 스위치로 스펙트럼 노이즈 제거(`src/dsp/denoiser.h`, 지연 +256 프레임)도 돈다. 게이트가 닫혀 있는 동안 마이크 잡음을 배우고, 목소리가 게이트를 열고 있는 동안 그 잡음을 뺀다.
- **C API v9, 반주(MR) 캡처:** `ta_loopback_*`, `src/platform/windows/process_loopback.cpp`. Windows 프로세스 루프백으로 이 프로세스를 뺀 다른 모든 앱의 소리를 QueryPerformanceCounter 시간축에 맞춰 녹음한다.
- **C API v10, 키 밖 음 허용:** 모든 엔진에서 쓸 수 있다(`ta_set_out_of_key`, `ta_monitor_set_out_of_key`). 키가 정해져 있을 때 키 밖의 반음을 30센트 안에서 약 60 ms 유지하면, 키 안으로 끌어당기지 않고 그 음을 목표로 삼는다.
- **C API v10, 녹음 시각 기록:** 모니터의 녹음 탭에 장치가 소리를 받은 시각을 찍고(`ta_monitor_tap_start_time`), 장치가 놓친 프레임은 무음으로 채운다(`ta_monitor_tap_filled`). 그래서 녹음이 반주 트랙과 같은 실제 시간축에 남는다.
- **C API v11, 믹스:** `ta_set_mix`, `ta_monitor_set_mix`. mode3 체인에서 튠 단계만 뺀 것(`VocalChain(rate, false)`, 51 프레임)을 붙인다. 붙는 자리는 셋 중 하나다:
  - HardTune 출력 뒤
  - Classic 출력 뒤
  - mode3 레벨 0일 때의 생목소리 뒤

  튠 중인 mode3 체인에는 아무것도 더 붙지 않는다.

## 빌드와 실행 (WSL에서)

```bash
scripts/test-dsp-wsl.sh            # g++로 순수 DSP 테스트 (Linux ELF, 배포하지 않음)
scripts/build-windows.sh           # MSVC + VS 번들 CMake/Ninja -> dist/*.exe (PE 형식 확인)
scripts/run-windows.sh trap_passthrough list
scripts/run-windows.sh trap_passthrough probe        # 드라이버에 직접 물어본 장치 성능
scripts/run-windows.sh trap_passthrough run --in 1 --out 5 --mode exclusive --seconds 10
#   --monitor   실제로 내 소리를 듣는다 (하울링 방지를 위해 기본은 출력 음소거)
#   --measure   음향 루프백 측정: 클릭을 재생한다. 헤드폰 한쪽을 마이크에 대고 볼륨은 낮게
#   --period N  N 프레임 주기를 요청 (장치가 지원하는 범위로 맞춰짐)
#   --json F    기계가 읽을 수 있는 결과 파일
#   --engine 0|1|2 --level 0|1|2 [--mix 0|1|2]   라이브 튠 엔진 실행
```

Windows 쪽에는 "Desktop development with C++" 워크로드가 설치된 Visual Studio 2022가 있어야 한다. CMake와 Ninja는 Visual Studio에 들어 있다.

빌드는 소스를 `%LOCALAPPDATA%\VocalTuneEngine\src`에 복사해서 한다. `\\wsl.localhost` 경로에서는 MSVC와 Ninja가 느리고 불안정하기 때문이다. `.exe`는 정적 CRT를 쓰므로, 실행하는 PC에 WSL이나 VC++ 재배포 패키지가 없어도 된다.

GUI 결정: JUCE는 쓰지 않는다. 무료 라이선스가 AGPLv3이거나, 매출 상한과 스플래시 화면 조건이 붙기 때문이다. GUI를 만들게 되면 Win32 + Dear ImGui(MIT)를 쓴다.

## 폴더 구성

```text
src/dsp/               순수 DSP, 실행 중 메모리 할당 없음 - WSL에서 테스트 가능
                       (튠 엔진, 보컬 체인, 노이즈 게이트/제거, SPSC 링, 클럭 차이 보정)
src/pitch/             YIN 음정 검출기
src/diagnostics/       시간 백분위, 루프백 클릭 생성기 / 시작점 검출기 - WSL에서 테스트 가능
src/api/               C ABI DLL (ta_tune.dll)
src/platform/windows/  WASAPI 엔진(exclusive / IAudioClient3 / shared, MMCSS, 이벤트), 프로세스 루프백
src/app/               trap_passthrough 명령줄 도구
tests/                 DSP, 튠, Classic, 보컬 체인 테스트
scripts/               build-windows.sh/.ps1, run-windows.sh, test-dsp-wsl.sh
```

## 오디오 스레드 규칙 (설계로 강제)

캡처와 렌더 이벤트를 `WaitForMultipleObjects`로 기다리는 이벤트 구동 스레드 하나만 쓴다. MMCSS "Pro Audio" 클래스의 critical 우선순위로 돈다.

- 이 스레드에서는 메모리 할당, 락, 입출력, 로그를 하지 않는다. 버퍼는 모두 `Engine::start()`에서 만든다.
- 통계는 atomic 변수로 내보낸다.
- 실행 시간 샘플은 미리 할당한 배열에 넣고, 백분위는 나중에 메인 스레드에서 계산한다.

클럭이 서로 다른 장치: 캡처와 렌더 사이에 FIFO가 있고, 목표 수위는 캡처 한 주기다. FIFO 수위의 느린 평균(약 500 주기)을 보다가 클럭이 실제로 어긋나면 한 프레임을 건너뛰거나 반복한다. 리샘플러와 달리 버퍼가 늘지 않는다.

## 1단계 결과, 이 PC (2026-11-19)

장치: `마이크(USB Advanced Audio Device)` -> `스피커(USB Advanced Audio Device)` (USB 헤드셋).

드라이버가 알려준 값 (`probe`, 이 PC의 모든 장치):

| 항목 | 값 |
|---|---|
| IAudioClient3 저지연 shared 모드 | **지원 안 함** (엔진 주기 최소 = 기본 = 480 프레임 / 10 ms) |
| exclusive 최소 장치 주기 | **144 프레임 = 3.00 ms** |
| 32 / 64 / 128 프레임 버퍼 | 이 드라이버로는 **불가능** (최소 3 ms보다 짧음) |
| 256 프레임 버퍼 | 됨 (5.33 ms) |
| USB 마이크 / 헤드셋 exclusive 포맷 | 48 kHz, 2 ch, int16 |

패스스루 비교. 출력을 음소거했으므로 소프트웨어 쪽만 잰 값이다.

| 항목 | exclusive 144 프레임 | exclusive 256 프레임 | 일반 shared |
|---|---|---|---|
| 주기 (API) | 3.00 ms | 5.33 ms | 10.00 ms (버퍼 22 ms) |
| 소프트웨어 버퍼링 **추정** (캡처 주기 + FIFO + 출력 큐) | **9.0 ms** | 16.0 ms | 30.0 ms |
| 콜백 p50 / p99 / 최대 (**측정**) | 29 / 113 / 1110 us | 33 / 1014 / 1085 us | 9 / 35 / 54 us |
| 20-30초 동안 끊김 (**측정**) | **0** | 0 | 0 |
| 마이크와 헤드셋의 클럭 차이 (**측정**) | 0.0 ppm (같은 USB 장치 클럭) | 0.0 ppm | 0.0 ppm |

선택: **exclusive 모드, 144 프레임 주기.** 이 드라이버가 허용하는 가장 작은 버퍼이고, 30초 동안 안정적이었으며, 최악의 콜백도 주기 시간의 37%만 썼다.

exclusive 모드는 실행하는 동안 마이크와 헤드셋을 다른 앱이 쓰지 못하게 잡는다. 실패하면 자동으로 shared 모드로 넘어간다.

### 전체 지연: 미검증

위의 9 ms는 **소프트웨어 버퍼링만 추정한 값**이다. USB 전송, ADC/DAC, 드라이버 내부 버퍼는 빠져 있다. 실제 값은 음향 루프백 측정으로 알아내야 한다.

1. 헤드셋을 책상에 놓고 한쪽 이어컵을 마이크에 붙인다. 시스템 볼륨은 낮게 한다.
2. `scripts/run-windows.sh trap_passthrough run --in 1 --out 5 --mode exclusive --measure --seconds 10`을 실행한다.
3. 도구가 0.5초마다 클릭을 재생한다. 클릭을 출력에 쓴 시각과 마이크로 다시 읽은 시각을 둘 다 QueryPerformanceCounter 클럭으로 기록한다. 그리고 왕복 시간의 중앙값과 `왕복 + FIFO = 라이브 모니터링 지연`을 보여준다.

클릭 검출기 자체는 `tests/test_dsp.cpp`에서 검증했다. 알려진 지연에 대해 시작점을 1 프레임 안으로 찾는다. 하드웨어 측정은 아직 돌리지 않았다.

## 라이선스

MIT. `LICENSE` 파일을 보라.

Auto-Tune은 Antares Audio Technologies의 상표다. 이 프로젝트는 음정 보정을 독자적으로 구현했고, Antares나 문서에 나오는 어떤 제품과도 관계가 없다.
