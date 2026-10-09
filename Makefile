# Build the SCIP control-allocation prototype.
# Override the SCIP location with: make SCIP_DIR=/path/to/scip

SCIP_DIR ?= $(HOME)/scip

CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O3 -march=native
CPPFLAGS += -I$(SCIP_DIR)/include
LDFLAGS  += -L$(SCIP_DIR)/lib -Wl,-rpath,$(SCIP_DIR)/lib
LDLIBS   += -lscip

TARGET := autopilot
SRC    := Autopilot.cpp

.PHONY: all run clean

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CPPFLAGS) $(CXXFLAGS) $< -o $@ $(LDFLAGS) $(LDLIBS)

run: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET)
