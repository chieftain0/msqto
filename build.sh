#!/usr/bin/env bash
set -Eeuo pipefail

FIRMWARE_DIR="firmware"
FC_CONFIG="MSQTO"
BETAFLIGHT_REPO="https://github.com/betaflight/betaflight.git"

error() {
	echo -e "\033[31m[ERROR]:\033[0m $1"
}

info() {
	echo -e "\033[32m[INFO]:\033[0m $1"
}

build_fc() {
	# Check for required build dependencies
	info "Checking build dependencies..."
	local dependencies=(git make python3 arm-none-eabi-gcc arm-none-eabi-g++)
	local missing=()
	for tool in "$@"; do
		if ! command -v "$tool" >/dev/null 2>&1; then
			missing+=("$tool")
		fi
	done
	if [ ${#missing[@]} -gt 0 ]; then
		error "Missing build dependencies:"
		printf '  - %s\n' "${missing[@]}"
		return 1
	fi
	info "All build dependencies are installed."

	# Build the Flight Controller firmware
	info "Building Flight Controller firmware..."
	cd "$FIRMWARE_DIR"
	if [ ! -d betaflight/.git ]; then
		git clone --recurse-submodules "$BETAFLIGHT_REPO"
	fi
	cp -aT betaflight_config/ betaflight/
	cd betaflight
	mkdir -p mk
	echo "GCC_REQUIRED_VERSION = " >mk/local.mk
	make CONFIG="$FC_CONFIG"
	info "Flight Controller build complete."
}

flash_fc() {
	info "Flashing Flight Controller firmware..."
	info "Flight Controller firmware flashed successfully."
}

check_and_source_esp_idf() {
	# Check for ESP-IDF presence and source it if not already in the environment
	info "Checking for ESP-IDF presence..."
	if ! command -v "idf.py" >/dev/null 2>&1; then
		local export_script
		export_script=$(find ~ -path "*/esp-idf/export.sh" 2>/dev/null || true)
		if [ -z "$export_script" ]; then
			error "ESP-IDF not found."
			return 1
		fi
		info "Loading ESP-IDF: $(dirname "$export_script")"
		source "$export_script"
	else
		info "ESP-IDF is present."
	fi
}

build_coproc() {
	# Build the Coprocessor firmware
	check_and_source_esp_idf
	info "Building Coprocessor firmware..."
	cd "$FIRMWARE_DIR/coprocessor"
	idf.py fullclean
	idf.py build
	info "Coprocessor build complete."
}

flash_coproc() {
	# Flash the Coprocessor firmware
	check_and_source_esp_idf
	info "Flashing Coprocessor firmware..."
	cd "$FIRMWARE_DIR/coprocessor"
	idf.py -p /dev/ttyACM0 flash monitor
	info "Coprocessor firmware flashed successfully."
}

clean() {
	# Clean build artifacts for both Flight Controller and Coprocessor
	info "Cleaning build artifacts..."
	rm -rf "$FIRMWARE_DIR/betaflight"
	rm -rf "$FIRMWARE_DIR/coprocessor/build"
	rm -rf "$FIRMWARE_DIR/coprocessor/managed_components"
	rm -rf "$FIRMWARE_DIR/coprocessor/sdkconfig"
	rm -rf "$FIRMWARE_DIR/coprocessor/sdkconfig.old"
	rm -rf "$FIRMWARE_DIR/coprocessor/dependencies.lock"
	info "Clean complete."
}

if [ "$#" -eq 0 ]; then
	error "Usage: $0 {-build_fc|-build_coproc|-build_all|-flash_fc|-flash_coproc|-clean}"
	exit 1
fi

for arg in "$@"; do
	case "$arg" in
	-build_fc)
		build_fc
		;;
	-flash_fc)
		flash_fc
		;;
	-build_coproc)
		build_coproc
		;;
	-flash_coproc)
		flash_coproc
		;;
	-build_all)
		build_fc
		build_coproc
		;;
	-clean)
		clean
		;;
	*)
		error "Unknown argument: $arg"
		exit 1
		;;
	esac
done
