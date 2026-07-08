CXX ?= g++
PKG_CONFIG ?= pkg-config

TARGET := xtion_rga_mpp_mjpeg
SRC := xtion_rga_mpp_mjpeg.cpp
BENCH_TARGET := openni_color_bench
BENCH_SRC := openni_color_bench.cpp
TEST_DEPTH_COLORMAP_TARGET := test_depth_colormap
TEST_DEPTH_COLORMAP_SRC := test_depth_colormap.cpp

OPENNI_CFLAGS := $(shell $(PKG_CONFIG) --cflags libopenni2 2>/dev/null)
OPENNI_LIBS := $(shell $(PKG_CONFIG) --libs libopenni2 2>/dev/null)
RGA_CFLAGS := $(shell $(PKG_CONFIG) --cflags librga 2>/dev/null)
RGA_LIBS := $(shell $(PKG_CONFIG) --libs librga 2>/dev/null)
MPP_CFLAGS := $(shell $(PKG_CONFIG) --cflags rockchip_mpp 2>/dev/null)
MPP_LIBS := $(shell $(PKG_CONFIG) --libs rockchip_mpp 2>/dev/null)

CPPFLAGS += -D_FILE_OFFSET_BITS=64 $(OPENNI_CFLAGS) $(RGA_CFLAGS) $(MPP_CFLAGS)
CXXFLAGS += -std=c++17 -O2 -Wall -Wextra -Wpedantic -pthread
LDLIBS += $(OPENNI_LIBS) $(RGA_LIBS) $(MPP_LIBS) -pthread

.PHONY: all clean

all: $(TARGET) $(BENCH_TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@ $(LDLIBS)

$(BENCH_TARGET): $(BENCH_SRC)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@ $(OPENNI_LIBS) -pthread

$(TEST_DEPTH_COLORMAP_TARGET): $(TEST_DEPTH_COLORMAP_SRC) $(SRC)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@ $(LDLIBS)

clean:
	rm -f $(TARGET) $(BENCH_TARGET) $(TEST_DEPTH_COLORMAP_TARGET)
