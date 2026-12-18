#!/usr/bin/env bash
# Start the server with the settings from .env (venv path as in the project notes: ~/sahayak)
cd "$(dirname "$0")" || exit 1
set -a; [ -f .env ] && . ./.env; set +a
exec "${SAHARA_PYTHON:-$HOME/sahayak/bin/python}" -u server.py
