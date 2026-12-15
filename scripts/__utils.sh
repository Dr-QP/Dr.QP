# shellcheck shell=bash
script_dir=$(dirname "${BASH_SOURCE[0]}")
root_dir=$(dirname "$script_dir")
export root_dir
export sources_dir="$root_dir/packages"

isCI()
{
  test ! -z "$CI"
}

export ROS_DISTRO=lyrical
export CMAKE_EXPORT_COMPILE_COMMANDS=1
export CC=clang
export CXX=clang++
