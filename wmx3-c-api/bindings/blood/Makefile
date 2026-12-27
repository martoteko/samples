WMX3C_LIB_DIR ?= ../../build
WMX3_ROOT ?= /opt/wmx3
export LD_LIBRARY_PATH := $(abspath $(WMX3C_LIB_DIR)):$(WMX3_ROOT)/lib:$(LD_LIBRARY_PATH)

.PHONY: all test prepare
all: prepare
	blood build wmx3c.main -o bin/status
	blood build wmx3c.all_apis.main -o bin/all_apis

# Blood resolves relative lib_dirs inside the package.
prepare:
	mkdir -p lib bin
	cp "$(WMX3C_LIB_DIR)/libwmx3c.so" lib/libwmx3c.so

test: all
	blood test --engine native -k "ABI v1"
	blood test --engine vm -k "property:" -k "model:" -k "mock:"
	sh tests/ownership.sh
	grep -oE 'WMX3C_CALL wmx3c_[a-z_]+' ../../include/wmx3c.h | cut -d' ' -f2 | sort -u > bin/expected
	nm -D bin/all_apis | awk '/ U wmx3c_/{print $$2}' | sort -u > bin/linked
	diff -u bin/expected bin/linked
