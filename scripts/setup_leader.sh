#!/bin/bash

config_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../config" && pwd)" || return 1
export TELEOP_CONFIG_DIR="$config_dir"
export BARRETT_CONFIG_FILE="$config_dir/leader-zeus-7dof-stick/leader.conf"
unset config_dir
