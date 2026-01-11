# ============================================================================
# Simple Makefile for TEAM_Deadline_Dashers - Phase-1 & Phase-2
# ============================================================================

CXX = g++
CXXFLAGS = -std=c++17 -Wall -Wextra -g -O2

# Phase-1 Configuration
PHASE1_DIR = Phase-1
PHASE1_SRC_DIR = $(PHASE1_DIR)/src
PHASE1_TESTCASES_DIR = $(PHASE1_DIR)/testcases
PHASE1_INCLUDES = -I./$(PHASE1_DIR)/ -I./$(PHASE1_SRC_DIR)/ -I./$(PHASE1_SRC_DIR)/algorithms/
PHASE1_SRC = $(PHASE1_SRC_DIR)/SampleDriver.cpp $(PHASE1_SRC_DIR)/Graph.cpp $(PHASE1_SRC_DIR)/algorithms/algorithms.cpp $(PHASE1_SRC_DIR)/algorithms/knn.cpp $(PHASE1_SRC_DIR)/algorithms/shortest_path.cpp
PHASE1_EXEC = phase1

# Phase-2 Configuration
PHASE2_DIR = Phase-2
PHASE2_TESTCASES_DIR = $(PHASE2_DIR)/testcases
PHASE2_INCLUDES = -I./$(PHASE2_DIR)/
PHASE2_SRC = ./$(PHASE2_DIR)/SampleDriver.cpp $(PHASE2_DIR)/Graph.cpp $(PHASE2_DIR)/algorithms.cpp
PHASE2_EXEC = phase2

# Phase-3 Configuration
# Phase-3 Configuration
PHASE3_DIR = Phase-3
PHASE3_TESTCASES_DIR = $(PHASE3_DIR)/testcases
PHASE3_INCLUDES = -I./$(PHASE3_DIR)/ -I./
PHASE3_SRC = $(PHASE3_DIR)/SampleDriver.cpp $(PHASE3_DIR)/Graph.cpp $(PHASE3_DIR)/DeliveryScheduler.cpp
PHASE3_EXEC = phase3

.PHONY: graph queries run graph1 queries1 run1 graph3 queries3 run3 help clean

help:
	@echo "============================================================================"
	@echo "  TEAM_Deadline_Dashers - Makefile Commands"
	@echo "============================================================================"
	@echo ""
	@echo "  PHASE-2:"
	@echo "    make graph          - Generate graph only for Phase-2"
	@echo "    make queries        - Generate queries based on previous graph (Phase-2)"
	@echo "    make run            - Build and run the Phase-2 executable"
	@echo ""
	@echo "  PHASE-1:"
	@echo "    make graph1         - Generate graph only for Phase-1"
	@echo "    make queries1       - Generate queries based on previous graph (Phase-1)"
	@echo "    make run1           - Build and run the Phase-1 executable"
	@echo ""
	@echo "  PHASE-3:"
	@echo "    make phase3         - Build Phase-3 executable"
	@echo ""
	@echo "  UTILITIES:"
	@echo "    make help           - Show this help message"
	@echo "    make clean          - Remove all executables and output files"
	@echo "============================================================================"

# ============================================================================
# PHASE-2 TARGETS
# ============================================================================

# Generate graph only for Phase-2
graph2:
	@echo "Generating graph for Phase-2..."
	@mkdir -p $(PHASE2_TESTCASES_DIR)
	cd $(PHASE2_DIR) && python3 generator.py --graph-only
	@echo "✓ Graph generated in $(PHASE2_TESTCASES_DIR)/graph_1.json"

# Generate queries based on previous graph for Phase-2
queries2:
	@echo "Generating queries for Phase-2 based on existing graph..."
	@mkdir -p $(PHASE2_TESTCASES_DIR)
	cd $(PHASE2_DIR) && python3 generator.py --queries-only
	@echo "✓ Queries generated in $(PHASE2_TESTCASES_DIR)/queries_1.json"

# Build and run Phase-2 executable
run2: $(PHASE2_EXEC)
	@echo "Running Phase-2 executable..."
	@if [ -f "$(PHASE2_TESTCASES_DIR)/graph_1.json" ] && [ -f "$(PHASE2_TESTCASES_DIR)/queries_1.json" ]; then \
		./$(PHASE2_EXEC) $(PHASE2_TESTCASES_DIR)/graph_1.json $(PHASE2_TESTCASES_DIR)/queries_1.json && \
		echo "✓ Phase-2 completed. Results saved to $(PHASE2_DIR)/output.json"; \
	else \
		echo "✗ Test case files not found. Please run 'make graph' and 'make queries' first."; \
		exit 1; \
	fi

$(PHASE2_EXEC): $(PHASE2_SRC)
	@echo "Building Phase-2 executable..."
	$(CXX) $(CXXFLAGS) $(PHASE2_INCLUDES) $^ -o $@ $(LDFLAGS)
	@echo "✓ Phase-2 executable created: $(PHASE2_EXEC)"

# ============================================================================
# PHASE-1 TARGETS
# ============================================================================

# Generate graph only for Phase-1
graph1:
	@echo "Generating graph for Phase-1..."
	@mkdir -p $(PHASE1_TESTCASES_DIR)/graphs
	cd $(PHASE1_DIR) && python3 generator.py --graph-only
	@echo "✓ Graph generated in $(PHASE1_TESTCASES_DIR)/graphs/graph_1.json"

# Generate queries based on previous graph for Phase-1
queries1:
	@echo "Generating queries for Phase-1 based on existing graph..."
	@mkdir -p $(PHASE1_TESTCASES_DIR)/queries $(PHASE1_TESTCASES_DIR)/expected_output
	cd $(PHASE1_DIR) && python3 generator.py --queries-only
	@echo "✓ Queries generated in $(PHASE1_TESTCASES_DIR)/queries/queries_1.json"
	@echo "✓ Expected output in $(PHASE1_TESTCASES_DIR)/expected_output/output_1.json"

# Build and run Phase-1 executable
run1: $(PHASE1_EXEC)
	@echo "Running Phase-1 executable..."
	@mkdir -p $(PHASE1_TESTCASES_DIR)/generated_output
	@if [ -f "$(PHASE1_TESTCASES_DIR)/graphs/graph_1.json" ] && [ -f "$(PHASE1_TESTCASES_DIR)/queries/queries_1.json" ]; then \
		./$(PHASE1_EXEC) $(PHASE1_TESTCASES_DIR)/graphs/graph_1.json $(PHASE1_TESTCASES_DIR)/queries/queries_1.json $(PHASE1_TESTCASES_DIR)/generated_output/output_1.json && \
		echo "✓ Phase-1 completed. Results saved to $(PHASE1_TESTCASES_DIR)/generated_output/output_1.json"; \
	else \
		echo "✗ Test case files not found. Please run 'make graph1' and 'make queries1' first."; \
		exit 1; \
	fi

$(PHASE1_EXEC): $(PHASE1_SRC)
	@echo "Building Phase-1 executable..."
	$(CXX) $(CXXFLAGS) $(PHASE1_INCLUDES) $^ -o $@ $(LDFLAGS)
	@echo "✓ Phase-1 executable created: $(PHASE1_EXEC)"

# ============================================================================
# PHASE-3 TARGETS
# ============================================================================
# ============================================================================
# PHASE-3 TARGETS
# ============================================================================

# Generate graph for Phase-3
graph3:
	@echo "Generating graph for Phase-3..."
	@mkdir -p $(PHASE3_TESTCASES_DIR)
	cd $(PHASE3_DIR) && python3 generate_test_cases.py --nodes 100 --edges 200 --graph-output ../$(PHASE3_TESTCASES_DIR)/graph.json --queries-output ../$(PHASE3_TESTCASES_DIR)/queries.json
	@echo "✓ Graph generated in $(PHASE3_TESTCASES_DIR)/graph.json"

# Generate queries for Phase-3
queries3: graph3
	@echo "✓ Queries generated in $(PHASE3_TESTCASES_DIR)/queries.json"

# Build and run Phase-3 executable
run3: $(PHASE3_EXEC)
	@echo "Running Phase-3 executable..."
	@mkdir -p $(PHASE3_TESTCASES_DIR)
	@if [ -f "$(PHASE3_TESTCASES_DIR)/graph.json" ] && [ -f "$(PHASE3_TESTCASES_DIR)/queries.json" ]; then \
		./$(PHASE3_EXEC) $(PHASE3_TESTCASES_DIR)/graph.json $(PHASE3_TESTCASES_DIR)/queries.json $(PHASE3_TESTCASES_DIR)/output.json && \
		echo "✓ Phase-3 completed. Results saved to $(PHASE3_TESTCASES_DIR)/output.json"; \
	else \
		echo "✗ Test case files not found. Please run 'make graph3' first."; \
		exit 1; \
	fi


# Build Phase-3 executable
phase3: $(PHASE3_EXEC)
$(PHASE3_EXEC): $(PHASE3_SRC)
	@echo "Building Phase-3 executable..."
	$(CXX) $(CXXFLAGS) $(PHASE3_INCLUDES) $^ -o $(PHASE3_EXEC) $(LDFLAGS)
	@echo "✓ Phase-3 executable created: $(PHASE3_EXEC)"
# ============================================================================
# CLEANUP
# ============================================================================

clean:
	@echo "Cleaning build artifacts..."
	rm -f $(PHASE1_EXEC) $(PHASE2_EXEC) $(PHASE3_EXEC)
	rm -f .o $(PHASE1_DIR)/.o $(PHASE2_DIR)/*.o $(PHASE3_DIR)/*.o $(PHASE3_SRC_DIR)/*.o $(PHASE3_SRC_DIR)/algorithms/*.o
	rm -f output.json $(PHASE1_DIR)/output.json $(PHASE2_DIR)/output.json $(PHASE3_DIR)/output.json
	@echo "✓ Cleanup complete"