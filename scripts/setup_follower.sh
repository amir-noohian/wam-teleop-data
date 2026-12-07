#!/bin/bash

config_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/../config" && pwd)" || return 1
export TELEOP_CONFIG_DIR="$config_dir"
export BARRETT_CONFIG_FILE="$config_dir/follower-slax-robotiq/follower.conf"
unset config_dir
