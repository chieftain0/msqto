#!/usr/bin/env bash
set -e

FIRMWARE_DIR="firmware"

BETAFLIGHT_REPO="https://github.com/betaflight/betaflight.git"
GCC_VERSION=""
FC_CONFIG="MSQTO"

check_dependencies() {
	echo "Checking build dependencies..."

	local dependencies=(
		git
		make
		python3
		arm-none-eabi-gcc
		arm-none-eabi-g++
		arm-none-eabi-objcopy
		arm-none-eabi-objdump
		arm-none-eabi-size
	)

	local missing=()

	for tool in "${dependencies[@]}"; do
		if ! command -v "$tool" >/dev/null 2>&1; then
			missing+=("$tool")
		fi
	done

	if [ ${#missing[@]} -gt 0 ]; then
		echo "ERROR: Missing build dependencies:"
		printf '  - %s\n' "${missing[@]}"
		exit 1
	fi

	echo "All build dependencies are installed."
}

build_fc() {

	check_dependencies
	echo "Building Flight Controller firmware..."

	cd "$FIRMWARE_DIR"

	if [ ! -d betaflight/.git ]; then
		git clone --recurse-submodules "$BETAFLIGHT_REPO"
	fi

	cp -aT betaflight_config/ betaflight/

	cd betaflight

	mkdir -p mk

	echo "GCC_REQUIRED_VERSION = $GCC_VERSION" >mk/local.mk

	make CONFIG="$FC_CONFIG"

	mkdir -p ../bin

	HEX_FILE=$(find obj -type f -name '*.hex' -print -quit)

	if [ -z "$HEX_FILE" ]; then
		echo "ERROR: No binary file found"
		exit 1
	fi

	cp "$HEX_FILE" ../bin/

	echo "Flight Controller build complete. Binary file copied to bin/ directory."
}

build_coproc() {
	echo "Building Coprocessor firmware..."

	# Coprocessor commands here

	echo "Coprocessor build complete. Binary copied to bin/ directory."
}

clean() {
	rm -rf "$FIRMWARE_DIR/betaflight"
	rm -rf "$FIRMWARE_DIR/bin"
}

for arg in "$@"; do
	case "$arg" in
	-fc)
		build_fc
		;;
	-coproc)
		build_coproc
		;;
	-all)
		build_fc
		build_coproc
		;;
	-clean)
		clean
		;;
	*)
		echo "Unknown argument: $arg"
		exit 1
		;;
	esac
done
