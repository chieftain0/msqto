#!/usr/bin/env bash
set -e

FIRMWARE_DIR="firmware"
FC_CONFIG="MSQTO"
BETAFLIGHT_REPO="https://github.com/betaflight/betaflight.git"

error() {
	printf '\033[31m[ERROR]:\033[0m %s\n' "$*" >&2
}

info() {
	printf '\033[32m[INFO]:\033[0m %s\n' "$*"
}

build_fc() {
	# Check for required build dependencies
	info "Checking build dependencies..."
	local dependencies=(git make python3 arm-none-eabi-gcc arm-none-eabi-g++)
	local missing=()
	for tool in "${dependencies[@]}"; do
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
		if ! git clone --depth 1 --single-branch --branch master --recurse-submodules --shallow-submodules "$BETAFLIGHT_REPO"; then
			error "Failed to clone Betaflight repository."
			return 1
		fi
	fi
	cp -aT betaflight_config/ betaflight/
	cd betaflight
	mkdir -p mk
	echo "GCC_REQUIRED_VERSION = " >mk/local.mk
	if make CONFIG="$FC_CONFIG"; then
		info "Flight Controller build successful."
	else
		error "Flight Controller build failed."
		cd ../..
		return 1
	fi
	cd ../..
}

flash_fc() {
	# Check for required flash dependencies
	info "Checking build dependencies..."
	local dependencies=(st-flash arm-none-eabi-objcopy)
	local missing=()
	for tool in "${dependencies[@]}"; do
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

	# Flash the Flight Controller firmware
	info "Flashing Flight Controller firmware..."
	local firmware_files=("$FIRMWARE_DIR"/betaflight/obj/*.hex)

	if [ ! -f "${firmware_files[0]}" ]; then
		error "No Flight Controller HEX firmware found. Build first."
		return 1
	fi
	if st-flash --reset --format ihex write "${firmware_files[0]}"; then
		info "Flight Controller firmware flashed successfully."
	else
		error "Flight Controller firmware flashing failed."
		return 1
	fi
}

check_and_source_esp_idf() {
	# Check for ESP-IDF presence and source it if not already in the environment
	info "Checking for ESP-IDF presence..."
	if ! command -v "idf.py" >/dev/null 2>&1; then
		local export_script
		export_script=$(find "$HOME" -path "*/.espressif/*" -name "activate*.sh" -type f -print -quit 2>/dev/null || true)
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
	if idf.py build; then
		info "Coprocessor build successful."
	else
		error "Coprocessor build failed."
		cd ../..
		return 1
	fi
	cd ../..
}

flash_coproc() {
	# Flash the Coprocessor firmware
	if ! check_and_source_esp_idf; then
		return 1
	fi
	info "Flashing Coprocessor firmware..."
	cd "$FIRMWARE_DIR/coprocessor"
	if idf.py -p /dev/ttyACM0 flash monitor; then
		info "Coprocessor firmware flashed successfully."
	else
		error "Coprocessor firmware flashing failed."
		cd ../..
		return 1
	fi
	cd ../..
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
	error "Usage: $0 {-build_fc|-build_coproc|-build_all|-flash_fc|-flash_coproc|-flash_all|-clean}"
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
	-flash_all)
		flash_fc
		flash_coproc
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
