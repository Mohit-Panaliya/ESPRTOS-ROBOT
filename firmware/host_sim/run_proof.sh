#!/usr/bin/env bash
# Build and run the ESPRTOS host virtual-environment proof.
# Works on Linux and in WSL2 Ubuntu:
#   wsl -d Ubuntu-24.04 -- bash -lc "cd /mnt/c/.../firmware/host_sim && ./run_proof.sh"
set -euo pipefail
cd "$(dirname "$0")"
make clean >/dev/null
make run
echo "PROOF_LOG: $(pwd)/proof_log.txt"
