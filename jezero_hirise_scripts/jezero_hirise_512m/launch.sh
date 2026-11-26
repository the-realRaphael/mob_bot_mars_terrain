#!/usr/bin/env bash
DIR="$(cd "$(dirname "$0")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$DIR${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
exec gz sim -r "$DIR/jezero_world.sdf" "$@"
