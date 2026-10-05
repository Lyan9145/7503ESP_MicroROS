#!/usr/bin/env bash
set -eo pipefail

project_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
task_idf_path=${IDF_PATH:-"$HOME/esp-idf"}
if [[ ! -f "$task_idf_path/export.sh" ]]; then
    echo "ESP-IDF export.sh not found at $task_idf_path; set IDF_PATH to ESP-IDF v5.5.5." >&2
    exit 1
fi

# Source-based cross builds must not discover libraries from a host ROS overlay.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
unset ROS_DISTRO ROS_VERSION ROS_PYTHON_VERSION ROS_AUTOMATIC_DISCOVERY_RANGE
task_clean_path=""
IFS=: read -r -a task_path_entries <<< "$PATH"
for task_entry in "${task_path_entries[@]}"; do
    case "$task_entry" in /opt/ros/*|"$project_dir"/src/car_ws/install/*) continue ;; esac
    task_clean_path+="${task_clean_path:+:}$task_entry"
done
export PATH="$task_clean_path"
source "$task_idf_path/export.sh"
task_idf_version=$(idf.py --version)
echo "$task_idf_version"
if [[ "$task_idf_version" != "ESP-IDF v5.5.5" ]]; then
    echo "This project requires ESP-IDF v5.5.5." >&2
    exit 1
fi

cd "$project_dir"
if [[ ! -f sdkconfig ]] || ! grep -q '^CONFIG_IDF_TARGET="esp32s3"$' sdkconfig; then
    idf.py set-target esp32s3
fi
idf.py build "$@"
