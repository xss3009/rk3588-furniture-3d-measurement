CXX ?= g++

CPPFLAGS += -Iinclude
CXXFLAGS += -std=c++17 -O2 -Wall -Wextra -Wpedantic -Werror

BUILD_DIR := build
HOST_TEST := $(BUILD_DIR)/test_postprocess
BOARD_TARGET := $(BUILD_DIR)/rknn_fast_scnn
PURE_SOURCES := src/postprocess.cpp src/io.cpp src/preprocess.cpp
BOARD_SOURCES := src/main.cpp src/runtime.cpp $(PURE_SOURCES)

RKNN_SDK_ROOT ?=
RKNN_INCLUDE_DIR ?= $(RKNN_SDK_ROOT)/rknpu2/runtime/Linux/librknn_api/include
RKNN_LIB_DIR ?= $(RKNN_SDK_ROOT)/rknpu2/runtime/Linux/librknn_api/aarch64

.PHONY: host-test board board-smoke check-rknn-sdk clean

host-test: $(HOST_TEST)
	$(HOST_TEST)

board: check-rknn-sdk $(BOARD_TARGET)

check-rknn-sdk:
	@test -f "$(RKNN_INCLUDE_DIR)/rknn_api.h" || { echo "ERROR: set RKNN_INCLUDE_DIR to the directory containing official rknn_api.h" >&2; exit 2; }
	@test -f "$(RKNN_LIB_DIR)/librknnrt.so" || { echo "ERROR: set RKNN_LIB_DIR to the directory containing matching librknnrt.so" >&2; exit 2; }

$(BOARD_TARGET): $(BOARD_SOURCES) include/rknn_runtime/runtime.hpp include/rknn_runtime/preprocess.hpp include/rknn_runtime/io.hpp include/rknn_runtime/postprocess.hpp
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) -I$(RKNN_INCLUDE_DIR) $(CXXFLAGS) $(BOARD_SOURCES) -L$(RKNN_LIB_DIR) -Wl,-rpath-link,$(RKNN_LIB_DIR) -lrknnrt -o $@

board-smoke: board
	@test -n "$(MODEL)" -a -n "$(RGB)" -a -n "$(OUT_DIR)" || { echo "ERROR: set MODEL, RGB and OUT_DIR" >&2; exit 2; }
	LD_LIBRARY_PATH="$(RKNN_LIB_DIR):$${LD_LIBRARY_PATH}" $(BOARD_TARGET) --model "$(MODEL)" --rgb "$(RGB)" --prob-out "$(OUT_DIR)/foreground.f32" --mask-out "$(OUT_DIR)/mask.u8"

$(HOST_TEST): test_postprocess.cpp $(PURE_SOURCES) include/rknn_runtime/postprocess.hpp include/rknn_runtime/io.hpp include/rknn_runtime/preprocess.hpp
	mkdir -p $(BUILD_DIR)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) test_postprocess.cpp $(PURE_SOURCES) -o $@

clean:
	rm -rf $(BUILD_DIR)
