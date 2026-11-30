# Copyright (c) 2026 Paul N. Beuchat. SPDX-License-Identifier: MIT
# Source in the stereo-VO process before running setup/with-detector.sh.
_vo_sim=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
_vo_site="$_vo_sim/.local/odometry/site-17.0.1-cu12"
_vo_nv="${ISAAC_SIM_ROOT:-$_vo_sim/.local/isaac-sim-6.2.0}/exts/isaacsim.pip.nv/pip_prebundle/nvidia"
if [[ ! -f "$_vo_site/cuvslam/libcuvslam.so" ]]; then
    echo "Install the desktop cuVSLAM wheel with $_vo_sim/autonomy/install_odometry.sh" >&2
    return 1
fi
_vo_libs=()
for _vo_part in cublas cusolver cusparse nvjitlink cuda_runtime; do
    if [[ ! -d "$_vo_nv/$_vo_part/lib" ]]; then
        echo "Missing Isaac Sim CUDA library directory $_vo_nv/$_vo_part/lib" >&2
        return 1
    fi
    _vo_libs+=("$_vo_nv/$_vo_part/lib")
done
export PYTHONPATH="$_vo_site${PYTHONPATH:+:$PYTHONPATH}"
export LD_LIBRARY_PATH="$(IFS=:; echo "${_vo_libs[*]}")${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset _vo_sim _vo_site _vo_nv _vo_libs _vo_part
