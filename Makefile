# =============================================================================
# Makefile - SPI Master Verification Project
# -----------------------------------------------------------------------------
# Required targets:
#
#   make compile              - compile TB + DUT
#   make run TEST=<name>      - run a single test
#   make regress              - run the full regression list
#   make run_bonus            - run the bonus test if exists
#   make cov                  - produce coverage_report.txt
#   make clean                - remove build artifacts
#
# IMPORTANT:
# - Questa runs in batch mode only
# - compile and run are separated
# - DUT_SRCS can be overridden by the grader
# - DUT_SRC can be overridden by the grader as a single-file fallback
# =============================================================================

# ---- toolchain --------------------------------------------------------------
SIMULATOR ?= questa
SEED      ?= 0
TEST      ?= r2_reset_test
WAVES     ?= 0

# ---- Questa path ------------------------------------------------------------
QUESTA_BIN ?= /c/questasim64_2021.1/win64

VLIB   ?= $(QUESTA_BIN)/vlib.exe
VLOG   ?= $(QUESTA_BIN)/vlog.exe
VSIM   ?= $(QUESTA_BIN)/vsim.exe
VCOVER ?= $(QUESTA_BIN)/vcover.exe

# ---- paths ------------------------------------------------------------------
STUDENT_TB ?= .


HARNESS ?= $(STUDENT_TB)/harness


RTL_DIR ?= ../TA/golden_rtl


TEST_DIR := $(if $(wildcard $(STUDENT_TB)/tests),$(STUDENT_TB)/tests,$(STUDENT_TB)/test)

# ---- DUT sources ------------------------------------------------------------

DUT_SRCS ?= \
  $(RTL_DIR)/spi_core.sv \
  $(RTL_DIR)/apb_regfile.sv \
  $(RTL_DIR)/spi_master.sv


DUT_SRC ?=

EFF_DUT_SRCS = $(if $(strip $(DUT_SRC)),$(DUT_SRC),$(DUT_SRCS))

# ---- source files -----------------------------------------------------------
TB_SRCS = \
  $(STUDENT_TB)/tb/apb_master_bfm.sv \
  $(STUDENT_TB)/tb/spi_slave_bfm.sv \
  $(STUDENT_TB)/tb/tb_top.sv

ENV_SRCS = \
  $(STUDENT_TB)/env/ref_model.sv \
  $(STUDENT_TB)/env/scoreboard.sv \
  $(STUDENT_TB)/env/coverage.sv

SEQ_SRCS = \
  $(STUDENT_TB)/sequences/stim_lib.sv

ASSERT_SRCS = \
  $(STUDENT_TB)/assertions/spi_sva.sv

TEST_SRCS = \
  $(TEST_DIR)/R1_RW_test.sv \
  $(TEST_DIR)/R2_reset_n_test.sv \
  $(TEST_DIR)/R3_en_disable_test.sv \
  $(TEST_DIR)/R4_sclk_idle_polarity_test.sv \
  $(TEST_DIR)/R5_mosi_stability_test.sv \
  $(TEST_DIR)/R6_bit_order_test.sv \
  $(TEST_DIR)/R7_timing_test.sv \
  $(TEST_DIR)/R8_sclk_freq_test.sv \
  $(TEST_DIR)/R9_tx_fifo_order_test.sv \
  $(TEST_DIR)/R10_rx_fifo_order_test.sv \
  $(TEST_DIR)/R11_tx_fifo_depth_test.sv \
  $(TEST_DIR)/R12_rx_fifo_depth_test.sv \
  $(TEST_DIR)/R13_tx_overflow_test.sv \
  $(TEST_DIR)/R14_rx_overflow_test.sv \
  $(TEST_DIR)/R15_rx_empty_read_test.sv \
  $(TEST_DIR)/R16_irq_equation_test.sv \
  $(TEST_DIR)/R17_int_stat_w1c_test.sv \
  $(TEST_DIR)/R18_w1c_race_test.sv \
  $(TEST_DIR)/R19_loopback_test.sv \
  $(TEST_DIR)/R20_ss_ctrl_test.sv \
  $(TEST_DIR)/R21_delay_between_transfers_test.sv \
  $(TEST_DIR)/R22_apb_protocol_test.sv \
  $(TEST_DIR)/R23_reserved_offset_test.sv \
  $(TEST_DIR)/R24_clk_div_zero_test.sv \
  $(TEST_DIR)/R25_config_latch_test.sv \
  $(TEST_DIR)/coverage_closure_test.sv

# ---- include directories ----------------------------------------------------
INC_DIRS = \
  +incdir+$(HARNESS) \
  +incdir+$(STUDENT_TB)/tb \
  +incdir+$(STUDENT_TB)/env \
  +incdir+$(TEST_DIR) \
  +incdir+$(STUDENT_TB)/sequences \
  +incdir+$(STUDENT_TB)/assertions

# ---- regression list --------------------------------------------------------

REGRESSION_TESTS = \
  coverage_closure_test \
  r1_rw_test \
  r2_reset_test \
  r3_en_disable_test \
  r4_sclk_idle_polarity_test \
  r5_mosi_stability_test \
  r6_bit_order_test \
  r7_timing_test \
  r8_sclk_freq_test \
  r9_tx_fifo_order_test \
  r10_rx_fifo_order_test \
  r11_tx_fifo_depth_test \
  r12_rx_fifo_depth_test \
  r13_tx_overflow_test \
  r14_rx_overflow_test \
  r15_rx_empty_read_test \
  r16_irq_equation_test \
  r17_int_stat_w1c_test \
  r18_w1c_race_test \
  r19_loopback_test \
  r20_ss_ctrl_test \
  r21_delay_between_transfers_test \
  r22_apb_protocol_test \
  r23_reserved_offset_test \
  r24_clk_div_zero_test \
  r25_config_latch_test

REGRESSION_SEEDS ?= 3

BONUS_TEST ?= ral_hw_reset_test

# ============================================================================
# Questa flow
# ============================================================================
ifeq ($(SIMULATOR),questa)

VLOG_FLAGS = -sv -mfcu -timescale=1ns/1ps +acc=rn +define+SIM $(INC_DIRS)
COV_FLAGS  = +cover=bcestf

check_files:
	@if [ ! -f "$(HARNESS)/apb_if.sv" ]; then echo "ERROR: Missing $(HARNESS)/apb_if.sv"; exit 1; fi
	@if [ ! -f "$(HARNESS)/spi_if.sv" ]; then echo "ERROR: Missing $(HARNESS)/spi_if.sv"; exit 1; fi
	@if [ ! -f "$(HARNESS)/dut_wrapper.sv" ]; then echo "ERROR: Missing $(HARNESS)/dut_wrapper.sv"; exit 1; fi
	@if [ -z "$(DUT_SRC)" ] && [ ! -f "$(RTL_DIR)/spi_core.sv" ]; then echo "ERROR: Missing $(RTL_DIR)/spi_core.sv"; exit 1; fi
	@if [ -z "$(DUT_SRC)" ] && [ ! -f "$(RTL_DIR)/apb_regfile.sv" ]; then echo "ERROR: Missing $(RTL_DIR)/apb_regfile.sv"; exit 1; fi
	@if [ -z "$(DUT_SRC)" ] && [ ! -f "$(RTL_DIR)/spi_master.sv" ]; then echo "ERROR: Missing $(RTL_DIR)/spi_master.sv"; exit 1; fi

compile: check_files
	@mkdir -p build
	@rm -rf work
	$(VLIB) work
	$(VLOG) $(VLOG_FLAGS) $(COV_FLAGS) \
	  $(HARNESS)/apb_if.sv \
	  $(HARNESS)/spi_if.sv \
	  $(EFF_DUT_SRCS) \
	  $(HARNESS)/dut_wrapper.sv \
	  $(SEQ_SRCS) \
	  $(ENV_SRCS) \
	  $(ASSERT_SRCS) \
	  $(TEST_SRCS) \
	  $(TB_SRCS)

run:
	@mkdir -p build
	$(VSIM) -c work.tb_top \
	  -voptargs=+acc \
	  -coverage \
	  $(if $(filter 1,$(WAVES)),-wlf build/waves_$(TEST)_$(SEED).wlf,) \
	  -do "coverage save -onexit build/cov_$(TEST)_$(SEED).ucdb; run -all; quit -f" \
	  +UVM_TESTNAME=$(TEST) +TEST=$(TEST) +TESTNAME=$(TEST) +SEED=$(SEED)

run_bonus:
	@mkdir -p build
	$(VSIM) -c work.tb_top \
	  -voptargs=+acc \
	  -coverage \
	  -do "coverage save -onexit build/cov_$(BONUS_TEST)_$(SEED).ucdb; run -all; quit -f" \
	  +UVM_TESTNAME=$(BONUS_TEST) +TEST=$(BONUS_TEST) +TESTNAME=$(BONUS_TEST) +SEED=$(SEED)

regress: compile
	@mkdir -p build
	@rm -f build/log_*.log build/cov_*.ucdb build/merged.ucdb
	@for t in $(REGRESSION_TESTS) ; do \
		echo "=== Running $$t ==="; \
		for s in `seq 1 $(REGRESSION_SEEDS)` ; do \
			echo "Running $$t seed $$s"; \
			$(MAKE) -s run TEST=$$t SEED=$$s WAVES=0 > build/log_$${t}_$${s}.log 2>&1; \
			run_status=$$?; \
			if [ $$run_status -ne 0 ]; then \
				echo "SIMULATION ERROR: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit $$run_status; \
			fi; \
			if grep -q "\[TEST_FAILED\]" build/log_$${t}_$${s}.log ; then \
				echo "FAILED: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			if grep -q "\[SCOREBOARD_ERROR\]" build/log_$${t}_$${s}.log ; then \
				echo "SCOREBOARD ERROR: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			if grep -q "\*\* Error" build/log_$${t}_$${s}.log ; then \
				echo "QUESTA ERROR / ASSERTION ERROR: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			if grep -q "\[ASSERTION_ERROR\]" build/log_$${t}_$${s}.log ; then \
				echo "ASSERTION ERROR: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			if grep -q "\[TB_TOP_ERROR\]" build/log_$${t}_$${s}.log ; then \
				echo "TB TOP ERROR: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			if ! grep -q "\[TEST_PASSED\]" build/log_$${t}_$${s}.log ; then \
				echo "NO PASS MESSAGE: $$t seed $$s"; \
				cat build/log_$${t}_$${s}.log; \
				exit 1; \
			fi; \
			echo "PASSED: $$t seed $$s"; \
		done; \
	done
	@if ls build/cov_*.ucdb > /dev/null 2>&1; then \
		$(VCOVER) merge -out build/merged.ucdb build/cov_*.ucdb; \
	else \
		echo "ERROR: No UCDB files were created in build"; \
		exit 1; \
	fi
	@echo "Regression completed successfully"

cov:
	@if [ -f build/merged.ucdb ]; then \
		$(VCOVER) report -details build/merged.ucdb > coverage_report.txt ; \
		echo "" >> coverage_report.txt ; \
		echo "============================================================" >> coverage_report.txt ; \
		echo "FINAL COVERAGE SUMMARY" >> coverage_report.txt ; \
		echo "============================================================" >> coverage_report.txt ; \
		FUNC_COV=$$(grep "Covergroup Bins" coverage_report.txt | head -1 | awk '{print $$NF}') ; \
		if [ -z "$$FUNC_COV" ]; then FUNC_COV="N/A"; fi ; \
		echo "Functional Coverage: $$FUNC_COV" >> coverage_report.txt ; \
		echo "Functional Coverage: $$FUNC_COV" ; \
	else \
		echo "No build/merged.ucdb found. Run 'make regress' first." ; \
		exit 1 ; \
	fi
	
check_logs:
	@echo "Checking regression logs for failures/errors..."
	@if ls build/log_*.log > /dev/null 2>&1; then \
		grep -Rni -E "\[TEST_FAILED\]|\[SCOREBOARD_ERROR\]|\*\* Error|\[ASSERTION_ERROR\]|\[TB_TOP_ERROR\]" build/log_*.log || true; \
	else \
		echo "No logs found in build"; \
	fi

clean:
	rm -rf work build transcript *.wlf *.vstf *.ucdb coverage_report.txt

endif

# ============================================================================
# Other simulators
# ============================================================================
ifeq ($(SIMULATOR),verilator)
$(error Verilator flow is not provided for this project)
endif

.PHONY: compile run run_bonus regress cov clean check_files check_logs