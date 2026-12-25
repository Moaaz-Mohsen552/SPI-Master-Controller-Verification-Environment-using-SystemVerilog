`timescale 1ns/1ps
`include "apb_if.sv"
`include "spi_if.sv"
`include "dut_wrapper.sv"
`include "apb_master_bfm.sv"
`include "spi_slave_bfm.sv"
`include "ref_model.sv"
`include "scoreboard.sv"
`include "coverage.sv"
`include "spi_sva.sv"
`include "coverage_closure_test.sv"
`include "R1_RW_test.sv"
`include "R2_reset_n_test.sv"
`include "R3_en_disable_test.sv"
`include "R4_sclk_idle_polarity_test.sv"
`include "R5_mosi_stability_test.sv"
`include "R6_bit_order_test.sv"
`include "R7_timing_test.sv"
`include "R8_sclk_freq_test.sv"
`include "R9_tx_fifo_order_test.sv"
`include "R10_rx_fifo_order_test.sv"
`include "R11_tx_fifo_depth_test.sv"
`include "R12_rx_fifo_depth_test.sv"
`include "R13_tx_overflow_test.sv"
`include "R14_rx_overflow_test.sv"
`include "R15_rx_empty_read_test.sv"
`include "R16_irq_equation_test.sv"
`include "R17_int_stat_w1c_test.sv"
`include "R18_w1c_race_test.sv"
`include "R19_loopback_test.sv"
`include "R20_ss_ctrl_test.sv"
`include "R21_delay_between_transfers_test.sv"
`include "R22_apb_protocol_test.sv"
`include "R23_reserved_offset_test.sv"
`include "R24_clk_div_zero_test.sv"
`include "R25_config_latch_test.sv"



module tb_top;

    // CLOCK AND RESET GENERATION 
    bit PCLK;
    bit PRESETn;

    initial begin
        PCLK = 0;
        forever #5 PCLK = ~PCLK; // 100 MHz System Clock
    end

    // INTERFACE INST
    apb_if apb (.pclk(PCLK), .presetn(PRESETn));
    spi_if spi (.pclk(PCLK)); // PRESETn connected so the BFM can observe reset

    // DUT WRAPPER INST
    dut_wrapper u_wrap (
        .apb(apb),
        .spi(spi)
    );

    // SVA BIND
    bind u_wrap.u_dut spi_sva u_sva (
        .PCLK               (u_wrap.u_dut.PCLK),
        .PRESETn            (u_wrap.u_dut.PRESETn),

        .PSEL               (u_wrap.u_dut.PSEL),
        .PENABLE            (u_wrap.u_dut.PENABLE),
        .PWRITE             (u_wrap.u_dut.PWRITE),
        .PREADY             (u_wrap.u_dut.PREADY),
        .PSLVERR            (u_wrap.u_dut.PSLVERR),
        .PADDR              (u_wrap.u_dut.PADDR),
        .PWDATA             (u_wrap.u_dut.PWDATA),
        .PRDATA             (u_wrap.u_dut.PRDATA),

        .ctrl_en            (u_wrap.u_dut.cfg_en),
        .ctrl_mstr          (u_wrap.u_dut.cfg_mstr),
        .ctrl_lsb_first     (u_wrap.u_dut.cfg_lsb_first),
        .ctrl_loopback      (u_wrap.u_dut.cfg_loopback),
        .ctrl_mode          (u_wrap.u_dut.cfg_mode),
        .ctrl_width         (u_wrap.u_dut.cfg_width),

        .BUSY               (u_wrap.u_dut.busy),
        .tx_full            (u_wrap.u_dut.u_regfile.tx_full_w),
        .tx_empty           (u_wrap.u_dut.u_regfile.tx_empty_w),
        .rx_full            (u_wrap.u_dut.u_regfile.rx_full_w),
        .rx_empty           (u_wrap.u_dut.u_regfile.rx_empty_w),
        .tx_ovf             (u_wrap.u_dut.u_regfile.int_stat[2]),
        .rx_ovf             (u_wrap.u_dut.u_regfile.int_stat[3]),

        .clk_div            (u_wrap.u_dut.cfg_clk_div),
        .ss_en              (u_wrap.u_dut.u_regfile.ss_en),
        .ss_val             (u_wrap.u_dut.u_regfile.ss_val),
        .int_en             (u_wrap.u_dut.u_regfile.int_en),
        .int_stat           (u_wrap.u_dut.u_regfile.int_stat),
        .delay_val          (u_wrap.u_dut.cfg_delay),

        .SCLK               (u_wrap.u_dut.SCLK),
        .MOSI               (u_wrap.u_dut.MOSI),
        .MISO               (u_wrap.u_dut.MISO),
        .IRQ                (u_wrap.u_dut.IRQ),
        .SS_n               (u_wrap.u_dut.SS_n),

        .tx_fifo_count      (u_wrap.u_dut.u_regfile.tx_count),
        .rx_fifo_count      (u_wrap.u_dut.u_regfile.rx_count),

        .transfer_start     (u_wrap.u_dut.tx_pop),
        .tx_shift_reg       (u_wrap.u_dut.u_core.sh_tx),
        .rx_shift_reg       (u_wrap.u_dut.u_core.sh_rx)
    );


    logic [1:0]  bfm_mode;      
    logic        bfm_lsb_first; 
    logic [1:0]  bfm_width;     
    logic [31:0] bfm_pattern;   

    // MAILBOX
    mailbox #(logic [31:0]) mbox_to_scoreboard;

    // BFMs 
    apb_master_bfm u_apb_bfm (apb.master);
    spi_slave_bfm  u_spi_bfm (
        .spi               (spi.slave),
        .PRESETn           (PRESETn),
        .mode              (bfm_mode),
        .lsb_first         (bfm_lsb_first),
        .width             (bfm_width),
        .mbox_to_scoreboard(mbox_to_scoreboard)
    );

    // OBJECTS
    golden_model   gm;
    spi_scoreboard sb;
    spi_coverage   cov;

    string test_name;

    
    initial begin
    
        gm                  = new();
        sb                  = new();
        cov                 = new();
        mbox_to_scoreboard  = new(); // create the mailbox so the BFM can deliver MOSI words

        bfm_mode      = 2'b00; // mode 0 by default
        bfm_lsb_first = 1'b0;  // MSB first by default
        bfm_width     = 2'b00; // 8-bit by default
        bfm_pattern   = 32'h0000_0000; // MISO = 0 by default

        fork
            gm.spi_core(); 
        join_none

        PRESETn = 1'b0;
        repeat (5) @(posedge PCLK);
        PRESETn = 1'b1;
        repeat (2) @(posedge PCLK);

        if ($value$plusargs("TESTNAME=%s", test_name) || $value$plusargs("UVM_TESTNAME=%s", test_name)) begin
            $display("[TB_TOP] Found Test Argument Choice: %s", test_name);
            case (test_name)

                "coverage_closure_test": begin
                    coverage_closure_test::run(gm, sb, cov);
                end

                "r1_rw_test": begin
                    r1_rw_test::run(gm, sb, cov);
                end

                "r2_reset_test": begin
                    r2_reset_test::run(gm, sb, cov);
                end

                "r3_en_disable_test": begin
                    r3_en_disable_test::run(gm, sb, cov);
                end

                "r4_sclk_idle_polarity_test": begin
                    r4_sclk_idle_polarity_test::run(gm, sb, cov);
                end

                "r5_mosi_stability_test": begin
                    r5_mosi_stability_test::run(gm, sb, cov);
                end

                "r6_bit_order_test": begin
                    r6_bit_order_test::run(gm, sb, cov);
                end

                "r7_timing_test": begin
                    r7_timing_test::run(gm, sb, cov);
                end

                "r8_sclk_freq_test": begin
                    r8_sclk_freq_test::run(gm, sb, cov);
                end

                "r9_tx_fifo_order_test": begin
                    r9_tx_fifo_order_test::run(gm, sb, cov);
                end

                "r10_rx_fifo_order_test": begin
                    r10_rx_fifo_order_test::run(gm, sb, cov);
                end

                "r11_tx_fifo_depth_test": begin
                    r11_tx_fifo_depth_test::run(gm, sb, cov);
                end

                "r12_rx_fifo_depth_test": begin
                    r12_rx_fifo_depth_test::run(gm, sb, cov);
                end

                "r13_tx_overflow_test": begin
                    r13_tx_overflow_test::run(gm, sb, cov);
                end

                "r14_rx_overflow_test": begin
                    r14_rx_overflow_test::run(gm, sb, cov);
                end

                "r15_rx_empty_read_test": begin
                    r15_rx_empty_read_test::run(gm, sb, cov);
                end

                "r16_irq_equation_test": begin
                    r16_irq_equation_test::run(gm, sb, cov);
                end

                "r17_int_stat_w1c_test": begin
                    r17_int_stat_w1c_test::run(gm, sb, cov);
                end

                "r18_w1c_race_test": begin
                    r18_w1c_race_test::run(gm, sb, cov);
                end

                "r19_loopback_test": begin
                    r19_loopback_test::run(gm, sb, cov);
                end

                "r20_ss_ctrl_test": begin
                    r20_ss_ctrl_test::run(gm, sb, cov);
                end

                "r21_delay_between_transfers_test": begin
                    r21_delay_between_transfers_test::run(gm, sb, cov);
                end

                "r22_apb_protocol_test": begin
                    r22_apb_protocol_test::run(gm, sb, cov);
                end

                "r23_reserved_offset_test": begin
                    r23_reserved_offset_test::run(gm, sb, cov);
                end

                "r24_clk_div_zero_test": begin
                    r24_clk_div_zero_test::run(gm, sb, cov);
                end

                "r25_config_latch_test": begin
                    r25_config_latch_test::run(gm, sb, cov);
                end

                default: begin
                    $display("[TB_TOP_ERROR] Unknown Testcase String Name: '%s'", test_name);
                end

            endcase
        end else begin
            $display("[TB_TOP_WARNING] No +TESTNAME argument passed! Running default safe evaluation loop.");
            repeat (1000) @(posedge PCLK); 
        end

        
        repeat (10) @(posedge PCLK); 
        $display("\n==================================================");
        $display("         SPI CONTROLLER FINAL TEST REPORT         ");
        $display("==================================================");
        $display("[STATUS] Total Logged Scoreboard Errors: %0d", sb.error_count);
        $display("==================================================\n");
        
        $finish;
    end

endmodule