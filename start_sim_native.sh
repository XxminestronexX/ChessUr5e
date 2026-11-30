#!/usr/bin/env bash
exec "$(cd "$(dirname "$0")" && pwd)/start_sim.sh" --native "$@"
