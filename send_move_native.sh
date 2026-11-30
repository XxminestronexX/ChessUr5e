#!/usr/bin/env bash
exec "$(cd "$(dirname "$0")" && pwd)/send_move.sh" --native "$@"
