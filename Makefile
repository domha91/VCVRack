RACK_DIR ?= /media/projects/source/C++/Rack-SDK

FLAGS +=
CFLAGS +=
CXXFLAGS += -I$(RACK_DIR)/include
LDFLAGS +=

SOURCES += $(wildcard src/*.cpp)

DISTRIBUTABLES += res
DISTRIBUTABLES += $(wildcard LICENSE*)
DISTRIBUTABLES += $(wildcard presets)

include $(RACK_DIR)/plugin.mk
