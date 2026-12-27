#!/bin/bash
# Usage: ./launch.sh general | diff | arm     (source env.sh first; stop with Ctrl+C)
set -euo pipefail
if pgrep -x wmx3_engine > /dev/null; then echo "wmx3_engine is still running" >&2; exit 1; fi
share=$(ros2 pkg prefix --share wmx_r2_package)
case ${1:-} in
  general) launch=general_nodes config=config/wmx_r2_general_nodes_config.yaml xml=config/wmx_parameters.xml ;;
  diff) launch=differential config=example/diffbot_differential_config.yaml xml=example/diffbot_wmx_parameters.xml ;;
  arm) launch=manipulator config=example/cr3a_manipulator_config.yaml xml=example/cr3a_wmx_parameters.xml ;;
  *) echo "Usage: $0 general | diff | arm" >&2; exit 2 ;;
esac
exec ros2 launch wmx_r2_package "wmx_r2_$launch.launch.py" config_file:="$share/$config" wmx_param_file:="$share/$xml"
