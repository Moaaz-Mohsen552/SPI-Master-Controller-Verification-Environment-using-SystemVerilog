# SPI Master Verification Environment

This repository contains a plain SystemVerilog verification environment for an APB-controlled SPI Master Controller.

The environment verifies the required SPI master behavior from R1 to R25 using directed tests, constrained-random stimulus, a reference model, scoreboard checks, functional coverage, and SystemVerilog assertions.

This project is SV-only and does not use UVM.

This is a team project by Team 6 (six students) for CSE313: Digital Systems Testing and Verification, Ain Shams University, Spring 2026. The team members are listed in [`docs/final_report.pdf`](docs/final_report.pdf).

---

## Repository Structure

```text
repo/
  Makefile
  README.md
  coverage_report.txt

  harness/
    apb_if.sv
    spi_if.sv
    dut_wrapper.sv

  tb/
    tb_top.sv
    apb_master_bfm.sv
    spi_slave_bfm.sv

  env/
    ref_model.sv
    scoreboard.sv
    coverage.sv

  sequences/
    stim_lib.sv

  assertions/
    spi_sva.sv

  tests/
    coverage_closure_test.sv
    R1_RW_test.sv
    R2_reset_n_test.sv
    R3_en_disable_test.sv
    R4_sclk_idle_polarity_test.sv
    R5_mosi_stability_test.sv
    R6_bit_order_test.sv
    R7_timing_test.sv
    R8_sclk_freq_test.sv
    R9_tx_fifo_order_test.sv
    R10_rx_fifo_order_test.sv
    R11_tx_fifo_depth_test.sv
    R12_rx_fifo_depth_test.sv
    R13_tx_overflow_test.sv
    R14_rx_overflow_test.sv
    R15_rx_empty_read_test.sv
    R16_irq_equation_test.sv
    R17_int_stat_w1c_test.sv
    R18_w1c_race_test.sv
    R19_loopback_test.sv
    R20_ss_ctrl_test.sv
    R21_delay_between_transfers_test.sv
    R22_apb_protocol_test.sv
    R23_reserved_offset_test.sv
    R24_clk_div_zero_test.sv
    R25_config_latch_test.sv
```

Generated simulator folders and files such as `work/`, `build/`, `transcript`, waveform files, and UCDB files are not part of the source code.

---

## Main Testbench Components

### `tb/tb_top.sv`

`tb_top.sv` is the top-level simulation module. It instantiates the DUT wrapper, APB interface, SPI interface, APB BFM, SPI BFM, reference model, scoreboard, and coverage model.

The selected test is controlled using plusargs:

```text
+TESTNAME=<test_name>
+TEST=<test_name>
+UVM_TESTNAME=<test_name>
```

The Makefile passes these plusargs automatically.

### `tb/apb_master_bfm.sv`

The APB master BFM provides task-based register access to the DUT. The tests use it to write control/configuration registers, push TX data, read RX data, read status, clear interrupt status, and wait for transfer completion.

### `tb/spi_slave_bfm.sv`

The SPI slave BFM drives and monitors the SPI interface during normal SPI transfers. It is used for external MISO behavior and SPI-side observation.

### `env/ref_model.sv`

The reference model predicts the expected behavior of the SPI controller at the register/transaction level. The tests update the reference model in parallel with DUT APB accesses.

### `env/scoreboard.sv`

The scoreboard compares DUT behavior against the reference model or against direct requirement equations. Any mismatch is reported as:

```text
[SCOREBOARD_ERROR]
```

A test passes only when the scoreboard error count is zero.

### `env/coverage.sv`

The coverage model contains the functional covergroups used by the project. Coverage is sampled during APB accesses, SPI configuration changes, FIFO cases, interrupt cases, SPI mode/width combinations, loopback cases, delay cases, and other important requirement scenarios.

### `assertions/spi_sva.sv`

The assertion module contains SVA checks for important protocol and requirement behavior, including reset values, APB behavior, SCLK idle polarity, MOSI stability, interrupt equation, FIFO status, SS control, and timing-related checks.

The regression treats Questa `** Error` messages as failures, so assertion failures are not ignored.

---

## Requirement Tests

Each requirement has a dedicated test:

| Requirement | Test name |
|---|---|
| R1 | `r1_rw_test` |
| R2 | `r2_reset_test` |
| R3 | `r3_en_disable_test` |
| R4 | `r4_sclk_idle_polarity_test` |
| R5 | `r5_mosi_stability_test` |
| R6 | `r6_bit_order_test` |
| R7 | `r7_timing_test` |
| R8 | `r8_sclk_freq_test` |
| R9 | `r9_tx_fifo_order_test` |
| R10 | `r10_rx_fifo_order_test` |
| R11 | `r11_tx_fifo_depth_test` |
| R12 | `r12_rx_fifo_depth_test` |
| R13 | `r13_tx_overflow_test` |
| R14 | `r14_rx_overflow_test` |
| R15 | `r15_rx_empty_read_test` |
| R16 | `r16_irq_equation_test` |
| R17 | `r17_int_stat_w1c_test` |
| R18 | `r18_w1c_race_test` |
| R19 | `r19_loopback_test` |
| R20 | `r20_ss_ctrl_test` |
| R21 | `r21_delay_between_transfers_test` |
| R22 | `r22_apb_protocol_test` |
| R23 | `r23_reserved_offset_test` |
| R24 | `r24_clk_div_zero_test` |
| R25 | `r25_config_latch_test` |

The regression also includes:

```text
coverage_closure_test
```

This test is used only to close remaining functional coverage bins. It is not intended to replace the requirement-specific tests.

---

## Makefile Targets

The Makefile supports the required batch-mode flow:

```bash
make clean
make compile
make run TEST=<test_name> SEED=<seed>
make regress REGRESSION_SEEDS=<number>
make cov
```

Compile and simulation are separated. This allows the testbench to be compiled once and then reused for multiple test runs.

---

## Tool Setup

The Makefile is set up for QuestaSim on Windows/MSYS using this default path:

```makefile
QUESTA_BIN ?= /c/questasim64_2021.1/win64
```

If QuestaSim is installed somewhere else, override it from the command line:

```bash
make compile QUESTA_BIN=/path/to/questasim/win64
```

---

## Running a Single Test

Example:

```bash
make clean
make compile
make run TEST=r2_reset_test SEED=1
```

Another example:

```bash
make run TEST=r24_clk_div_zero_test SEED=1
```

Do not run `make clean` between single test runs unless you plan to compile again.

---

## Running Full Regression

Quick regression:

```bash
make clean
make regress REGRESSION_SEEDS=1
```

Final regression used for the submitted coverage report:

```bash
make clean
make regress REGRESSION_SEEDS=3
make cov
```

The regression stops if any of the following appears in a test log:

```text
[TEST_FAILED]
[SCOREBOARD_ERROR]
[ASSERTION_ERROR]
[TB_TOP_ERROR]
** Error
```

This makes scoreboard failures, assertion failures, and simulation errors visible during the Makefile flow.

---

## Coverage

After running regression, generate the coverage report using:

```bash
make cov
```

This produces:

```text
coverage_report.txt
```

The final coverage summary is printed at the end of the report:

```text
============================================================
FINAL COVERAGE SUMMARY
============================================================
Functional Coverage: 97.63%
```

The submitted `coverage_report.txt` was generated using:

```bash
make clean
make regress REGRESSION_SEEDS=3
make cov
```

---

## DUT Source Override

The Makefile supports replacing the DUT RTL using `DUT_SRCS`.

By default, the Makefile uses the golden RTL from:

```text
../TA/golden_rtl/spi_core.sv
../TA/golden_rtl/apb_regfile.sv
../TA/golden_rtl/spi_master.sv
```

A different DUT can be used by passing all three RTL files:

```bash
make clean
make compile DUT_SRCS="<spi_core.sv> <apb_regfile.sv> <spi_master.sv>"
make regress DUT_SRCS="<spi_core.sv> <apb_regfile.sv> <spi_master.sv>" REGRESSION_SEEDS=1
```

This was used to verify the environment against the provided buggy RTL versions.

---

## Buggy RTL Validation

The verification environment was tested against seven buggy RTL versions. All provided bugs were detected by directed tests, scoreboard checks, or SVA assertions.

The expected behavior is:

```text
Golden RTL regression  -> passes
Buggy RTL regression   -> fails
```

The following bugs were detected:

| Bug | Description | Expected catching test/assertion |
|---|---|---|
| Bug 1 | RX status bits swapped/wrong reset behavior | `r2_reset_test`, `r12_rx_fifo_depth_test` |
| Bug 2 | INT_STAT W1C broken | `r17_int_stat_w1c_test`, `a_r17` |
| Bug 3 | TX FIFO depth accepts an extra entry | `r11_tx_fifo_depth_test`, `r13_tx_overflow_test`, `a_r11` |
| Bug 4 | IRQ equation incorrect | `r16_irq_equation_test`, `a_r16`, `a_irq_combinational` |
| Bug 5 | LSB/MSB bit ordering swapped | `r6_bit_order_test` |
| Bug 6 | BUSY stuck and never deasserts | `r7_timing_test` |
| Bug 7 | SCLK idle polarity ignores CPOL | `r4_sclk_idle_polarity_test`, `a_r4`, `a_sclk_idle_matches_cpol` |

---

## Final Sanity Check

Before submission, the golden RTL should be checked using:

```bash
make clean
make regress REGRESSION_SEEDS=1
make cov
```

Then check the logs:

```bash
grep -Rni -E "\[TEST_FAILED\]|\[SCOREBOARD_ERROR\]|\*\* Error|\[ASSERTION_ERROR\]|\[TB_TOP_ERROR\]" build/log_*.log
```

No output means the golden regression is clean.

---

## Files Not Required for Submission

The following files/folders are generated or used only for local debugging and should not be submitted unless explicitly requested:

```text
work/
build/
transcript
vsim.wlf
*.wlf
*.ucdb
*.vstf
buggy_rtl/
TA/
```

The source submission should include the SystemVerilog environment files, Makefile, README, and the generated `coverage_report.txt`.
