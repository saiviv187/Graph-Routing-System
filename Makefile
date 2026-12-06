CXX := g++
CXXFLAGS := -std=c++17 -O2 -Wall -Wextra -pipe
LDFLAGS := -pthread

OBJDIR := build

# ---- Source files ----
PH1_SRCS := $(wildcard Phase-1/*.cpp)
PH2_SRCS := $(wildcard Phase-2/*.cpp)
PH3_SRCS := $(wildcard Phase-3/*.cpp)

# ---- Object files ----
PH1_OBJS := $(patsubst Phase-1/%.cpp,$(OBJDIR)/Phase-1/%.o,$(PH1_SRCS))
PH2_OBJS := $(patsubst Phase-2/%.cpp,$(OBJDIR)/Phase-2/%.o,$(PH2_SRCS))
PH3_OBJS := $(patsubst Phase-3/%.cpp,$(OBJDIR)/Phase-3/%.o,$(PH3_SRCS))

# ---- Output binaries ----
PH1_BIN := phase1
PH2_BIN := phase2
PH3_BIN := phase3

# ---- Default: build all three ----
.PHONY: all
all: $(PH1_BIN) $(PH2_BIN) $(PH3_BIN)

# ---- Explicit targets: build Phase 1/2/3 only ----
.PHONY: phase1
phase1: $(PH1_BIN)

.PHONY: phase2
phase2: $(PH2_BIN)

.PHONY: phase3
phase3: $(PH3_BIN)

# ---- Linking ----
$(PH1_BIN): $(PH1_OBJS)
	@echo "Linking Phase 1 -> $@"
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

$(PH2_BIN): $(PH2_OBJS)
	@echo "Linking Phase 2 -> $@"
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

$(PH3_BIN): $(PH3_OBJS)
	@echo "Linking Phase 3 -> $@"
	$(CXX) $(CXXFLAGS) -o $@ $^ $(LDFLAGS)

# ---- Compile rule for all .cpp files (mirrors directory structure) ----
$(OBJDIR)/%.o: %.cpp
	@mkdir -p $(dir $@)
	@echo "Compiling $<"
	$(CXX) $(CXXFLAGS) -c $< -o $@

# ---- Clean ----
.PHONY: clean
clean:
	@echo "Cleaning build/ and binaries..."
	rm -rf $(OBJDIR)
	rm -f $(PH1_BIN) $(PH2_BIN) $(PH3_BIN)

# ---- Convenience run commands ----
.PHONY: run_phase1 run_phase2 run_phase3

run_phase1:
	@echo "Usage: make run_phase1 ARGS=\"graph.json queries.json output.json\""
	@if [ -z "$(ARGS)" ]; then echo "Missing ARGS"; exit 1; fi
	./$(PH1_BIN) $(ARGS)

run_phase2:
	@echo "Usage: make run_phase2 ARGS=\"graph.json queries.json output.json\""
	@if [ -z "$(ARGS)" ]; then echo "Missing ARGS"; exit 1; fi
	./$(PH2_BIN) $(ARGS)

run_phase3:
	@echo "Usage: make run_phase3 ARGS=\"graph.json queries.json output.json\""
	@if [ -z "$(ARGS)" ]; then echo "Missing ARGS"; exit 1; fi
	./$(PH3_BIN) $(ARGS)
