#!/usr/bin/env bash
set -euo pipefail

root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
cache="$root/.cache/openrua"
venv="$root/.venv"
scene=${1:-all}
if [[ "$scene" != drawer && "$scene" != mobile && "$scene" != all ]]; then
    printf '%s\n' '用法：bash scripts/setup_openrua_sim.sh [drawer|mobile|all]' >&2
    exit 2
fi
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
    printf '%s\n' '需要已有 /opt/ros/humble 和系统 Python 3.10。' >&2
    exit 1
fi

mkdir -p "$cache"/{src,debs,ros-overlay,wheels}
exec 9>"$cache/setup.lock"
flock -n 9 || { printf '%s\n' 'OpenRUA 的环境配置正在运行。' >&2; exit 1; }

export PYTHONNOUSERSITE=1
/usr/bin/python3 -m venv --system-site-packages --without-pip "$venv"
pip=("$venv/bin/python" -m pip --isolated)
"${pip[@]}" install --index-url https://pypi.org/simple \
    'setuptools<80' wheel 'numpy==1.26.4' 'mujoco==3.3.1' 'numba==0.61.2' \
    'scipy==1.15.3' 'pydantic>=2,<3' 'tomli>=2' 'apscheduler>=3.11.2,<4' \
    pillow 'opencv-python-headless==4.11.0.86' h5py tqdm imageio termcolor lxml \
    'gymnasium==0.29.1' 'pygame==2.6.1' 'qpsolvers==4.13.0' 'quadprog==0.1.13' easydict

(
    cd "$cache/debs"
    apt-get -s --no-install-recommends install \
        ros-humble-control-msgs ros-humble-moveit-configs-utils ros-humble-moveit-kinematics \
        ros-humble-moveit-planners-ompl ros-humble-moveit-resources-panda-moveit-config \
        ros-humble-moveit-ros-move-group ros-humble-moveit-simple-controller-manager \
        | awk '/^Inst / && $3 !~ /^\[/ {print $2 "=" substr($3, 2)}' > packages.txt
    # Plugins and the system MoveIt 2.5.9 use versioned .so names. Keep every
    # MoveIt library and the move_group binary at the repository's same version.
    for package in \
        ros-humble-moveit-common ros-humble-moveit-core \
        ros-humble-moveit-kinematics ros-humble-moveit-ros-move-group \
        ros-humble-moveit-ros-occupancy-map-monitor \
        ros-humble-moveit-ros-planning ros-humble-moveit-ros-planning-interface \
        ros-humble-moveit-ros-warehouse; do
        version=$(apt-cache policy "$package" | awk '/Candidate:/ {print $2}')
        if [[ -z "$version" || "$version" == '(none)' ]]; then
            printf '缺少 ROS 软件包：%s\n' "$package" >&2
            exit 1
        fi
        printf '%s=%s\n' "$package" "$version" >> packages.txt
    done
    sort -u -o packages.txt packages.txt
    xargs -r -P 6 -n 3 apt-get -qq download < packages.txt
    shopt -s nullglob
    for package in *.deb; do dpkg-deb -x "$package" "$cache/ros-overlay"; done
)

checkout() {
    local repo=$1 commit=$2 archive="$cache/src/$3.tar.gz"
    local checkout_dir="$cache/src/${repo##*/}-$commit"
    if [[ ! -f "$checkout_dir/setup.py" ]]; then
        if [[ ! -f "$archive" ]]; then
            curl -fLsS --retry 3 --continue-at - -o "$archive.part" \
                "https://codeload.github.com/$repo/tar.gz/$commit"
            mv -- "$archive.part" "$archive"
        fi
        tar -xzf "$archive" -C "$cache/src"
    fi
}

if [[ "$scene" != mobile ]]; then
    libero=5368540790fde9a18584d64105ec5ac16d8926bd
    checkout uynitsuj/LIBERO-PRO "$libero" libero-pro
    checkout Max-Fu/robosuite a498b087d4bc5a3981e3d27030d09bc537a537f3 robosuite-drawer
    tar -xzf "$root/OpenRUA/openrua/configs/benchmarks/libero_pro/libero-pro-suites.tar.gz" \
        -C "$cache/src/LIBERO-PRO-$libero/libero/libero"
    torch_wheel='torch-2.7.1+cpu-cp310-cp310-manylinux_2_28_x86_64.whl'
    if [[ ! -f "$cache/wheels/$torch_wheel" ]]; then
        curl -fLsS --retry 3 --continue-at - -o "$cache/wheels/$torch_wheel.part" \
            "https://download.pytorch.org/whl/cpu/${torch_wheel/+/%2B}"
        mv -- "$cache/wheels/$torch_wheel.part" "$cache/wheels/$torch_wheel"
    fi
    "${pip[@]}" install --index-url https://pypi.org/simple \
        "$cache/wheels/$torch_wheel" 'bddl==1.0.1' 'gym==0.26.2'
fi

if [[ "$scene" != drawer ]]; then
    checkout robocasa/robocasa 921c9a5736a8d0ea5589657898aadcfa55a6a195 robocasa365
    checkout ARISE-Initiative/robosuite 5ce6643f3092639d08f7b0f90ed1c6a84f50552c robosuite-mobile
    if [[ ! -d "$cache/mobile-python/numpy-2.2.5.dist-info" ]]; then
        "${pip[@]}" install --index-url https://pypi.org/simple --no-deps \
            --target "$cache/mobile-python" 'numpy==2.2.5'
    fi
    # Minimal assets for CloseBlenderLid, seed 0, layout/style 6.
    # Set OPENRUA_FULL_ASSETS=1 before setup to prepare other RoboCasa365 scenes.
    if [[ ${OPENRUA_FULL_ASSETS:-0} == 1 ]]; then
        /usr/bin/python3 "$root/scripts/download_robocasa_assets.py"
    else
        /usr/bin/python3 "$root/scripts/download_robocasa_assets.py" \
            --archive textures.zip --archive fixtures_lightwheel.zip \
            --archive objects_lightwheel.zip
    fi
fi
