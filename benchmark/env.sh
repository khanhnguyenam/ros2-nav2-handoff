# source benchmark/env.sh from any directory after setup.py succeeds.
benchmark_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [ -f "$benchmark_root/external/install/setup.bash" ]; then
  source "$benchmark_root/external/install/setup.bash"
fi
source "$benchmark_root/install/setup.bash"
export LD_LIBRARY_PATH="$benchmark_root/external/deps/lib:${LD_LIBRARY_PATH:-}"
unset benchmark_root
