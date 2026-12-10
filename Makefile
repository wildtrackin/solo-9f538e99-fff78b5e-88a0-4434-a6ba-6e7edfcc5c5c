CXX ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic
CPPFLAGS ?= -Isrc -Ibuild
LDFLAGS ?=

BUILD := build
LIB := $(BUILD)/libthermal_interlock.a

LIB_SOURCES := src/solver.cpp src/interlock.cpp
LIB_OBJECTS := $(BUILD)/solver.o $(BUILD)/interlock.o
CLI := $(BUILD)/thermal_cli
SERVER := $(BUILD)/thermal_interlockd

.PHONY: all clean test bench scenario

all: $(LIB) $(CLI) $(SERVER)

$(BUILD):
	mkdir -p $(BUILD)

# Embed the web console as a C string so the service is a single binary.
$(BUILD)/console_html.hpp: web/index.html | $(BUILD)
	@{ \
	  printf 'static const char* kConsoleHtml = \\\n'; \
	  sed -e 's/\\/\\\\/g' -e 's/"/\\"/g' -e 's/^/"/' -e 's/$$/\\n"/' web/index.html; \
	  printf ';\n'; \
	} > $@

$(BUILD)/solver.o: src/solver.cpp src/solver.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c $< -o $@

$(BUILD)/interlock.o: src/interlock.cpp src/interlock.hpp src/solver.hpp | $(BUILD)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) -c $< -o $@

$(LIB): $(LIB_OBJECTS)
	ar rcs $@ $^

$(CLI): src/cli.cpp $(LIB)
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(LIB) -o $@ $(LDFLAGS)

$(SERVER): src/server.cpp $(LIB) $(BUILD)/console_html.hpp
	$(CXX) $(CXXFLAGS) $(CPPFLAGS) $< $(LIB) -o $@ $(LDFLAGS)

test: all
	$(BUILD)/thermal_cli scenario

bench: all
	$(BUILD)/thermal_cli bench

scenario: test

clean:
	rm -rf $(BUILD)
