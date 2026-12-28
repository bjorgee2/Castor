#!/bin/sh
# First start: write a default configuration to the volume, then run the caster headless.
set -e
CFG=${CASTOR_CONFIG:-/data/config.json}
if [ ! -f "$CFG" ]; then
    castor --config "$CFG" --init-config
fi
exec castor --config "$CFG" --headless "$@"
