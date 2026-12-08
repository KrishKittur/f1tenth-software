#!/usr/bin/env sh
set -e

linkflags="-static"
jetson="-DJETSON=OFF"
for a in "$@"; do
  case "$a" in
    --local) shouldBuildLocal=1 ;;
    --clean) shouldClean=1 ;;
    --local-cache-only) localCacheOnly=1 ;;
    --jetson) jetson="-DJETSON=ON"; linkflags="" ;;
  esac
done

profile="arm_profile"
build_folder="build-arm"

if [ "$shouldBuildLocal" = 1 ]; then
  profile="default"
  build_folder="build-native"
fi

if [ "$shouldClean" = 1 ]; then
  rm -rf .venv
  rm -rf cmake
  rm -rf "$build_folder"
fi

python3 -m venv .venv
. .venv/bin/activate
pip install -q -r requirements.txt

# let cmake infer this
unset CC
unset CXX
unset CMAKE_TOOLCHAIN_FILE

conan profile detect --force

remote_flag=""
if [ "$localCacheOnly" = 1 ]; then
  remote_flag="--no-remote"
fi

conan install . \
  --build=missing \
  --profile:build=default \
  --profile:host="$profile" \
  -of=cmake \
  $remote_flag

mkdir -p "$build_folder"
cd "$build_folder"

. ../cmake/conanbuild.sh

cmake .. \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_TOOLCHAIN_FILE=../cmake/conan_toolchain.cmake \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
  -DCMAKE_EXE_LINKER_FLAGS="$linkflags" \
  $jetson \
  --log-level=NOTICE

make -j

cd ..
ln -sf "$build_folder"/compile_commands.json compile_commands.json
