#!/usr/bin/env bash
# Build and run the pure DSP tests natively in WSL (Linux ELF; never shipped).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p build/wsl
g++ -std=c++20 -O2 -Wall -Wextra -Werror -pthread -Isrc tests/test_dsp.cpp -o build/wsl/test_dsp
build/wsl/test_dsp
g++ -std=c++20 -O2 -Wall -Wextra -Werror -Isrc tests/test_tune.cpp -o build/wsl/test_tune
build/wsl/test_tune
g++ -std=c++20 -O2 -Wall -Wextra -Werror -Isrc tests/test_classic.cpp src/api/ta_autotune.cpp -o build/wsl/test_classic
build/wsl/test_classic
g++ -std=c++20 -O2 -Wall -Wextra -Werror -Isrc tests/test_vocal.cpp -o build/wsl/test_vocal
build/wsl/test_vocal
