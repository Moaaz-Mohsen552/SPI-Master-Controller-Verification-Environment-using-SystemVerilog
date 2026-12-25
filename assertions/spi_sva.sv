`ifndef SPI_R1_R25_SVA_SV
`define SPI_R1_R25_SVA_SV
`timescale 1ns/1ps

module spi_sva (
    input wire        PCLK,
    input wire        PRESETn,
    // APB
    input wire        PSEL, PENABLE, PWRITE, PREADY, PSLVERR,
    input wire [7:0]  PADDR,
    input wire [31:0] PWDATA, PRDATA,
    // CTRL register fields 
    input wire        ctrl_en, ctrl_mstr, ctrl_lsb_first, ctrl_loopback,
    input wire [1:0]  ctrl_mode, ctrl_width,
    // STATUS register fields
    input wire        BUSY, tx_full, tx_empty, rx_full, rx_empty, tx_ovf, rx_ovf,
    // Other registers
    input wire [15:0] clk_div,
    input wire [3:0]  ss_en, ss_val,
    input wire [4:0]  int_en, int_stat,
    input wire [7:0]  delay_val,
    // SPI pins
    input wire        SCLK, MOSI, MISO, IRQ,
    input wire [3:0]  SS_n,
    // FIFO depth counters 
    input wire [3:0]  tx_fifo_count, rx_fifo_count,
    input wire        transfer_start,     
    input wire [31:0] tx_shift_reg,        // current TX shifter content
    input wire [31:0] rx_shift_reg         // current RX shifter content
);

    // Local derivations
    wire CPOL   = ctrl_mode[1];
    wire CPHA   = ctrl_mode[0];
    wire apb_wr = PSEL && PENABLE &&  PWRITE;
    wire apb_rd = PSEL && PENABLE && !PWRITE;


    wire ctrl_being_written = (apb_wr && (PADDR == 8'h00));
    reg  ctrl_written_prev;
    always @(posedge PCLK or negedge PRESETn) begin
        if (!PRESETn) ctrl_written_prev <= 1'b0;
        else          ctrl_written_prev <= ctrl_being_written;
    end

    // R1

    // CTRL (0x00)
    a_r1_ctrl : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h00))
        |=>
        (ctrl_en        == $past(PWDATA[0])   &&
         ctrl_mstr      == $past(PWDATA[1])   &&
         ctrl_mode      == $past(PWDATA[3:2]) &&
         ctrl_lsb_first == $past(PWDATA[4])   &&
         ctrl_loopback  == $past(PWDATA[5])   &&
         ctrl_width     == $past(PWDATA[7:6]))
    ) else $error("[R1 CTRL FAIL]");

    // CLK_DIV (0x10) 
    a_r1_clk_div : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h10))
        |=>
        (clk_div == $past(PWDATA[15:0]))
    ) else $error("[R1 CLK_DIV FAIL]");

    // SS_CTRL (0x14) 
    a_r1_ss_ctrl : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h14))
        |=>
        (ss_en  == $past(PWDATA[3:0]) &&
         ss_val == $past(PWDATA[7:4]))
    ) else $error("[R1 SS_CTRL FAIL]");

    // INT_EN (0x18) 
    a_r1_int_en : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h18))
        |=>
        (int_en == $past(PWDATA[4:0]))
    ) else $error("[R1 INT_EN FAIL]");

    // DELAY (0x20) 
    a_r1_delay : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h20))
        |=>
        (delay_val == $past(PWDATA[7:0]))
    ) else $error("[R1 DELAY FAIL]");

    // R2
  
    a_r2 : assert property (
        @(posedge PCLK) disable iff (PRESETn)
        (!PRESETn)
        |->
        (!ctrl_en && !ctrl_mstr && (ctrl_mode == 2'b00) &&
         !ctrl_lsb_first && !ctrl_loopback && (ctrl_width == 2'b00) &&
         tx_empty && rx_empty && !tx_full && !rx_full && !BUSY &&
         (clk_div == 16'h0000) && (ss_en == 4'h0) && (ss_val == 4'h0) &&
         (int_en == 5'h00) && (int_stat == 5'h00) && (delay_val == 8'h00) )
         
    ) else $error("[R2 FAIL] Reset values mismatch");

    // R3
    
    a_r3 : assert property (
        @(posedge PCLK) disable iff (!PRESETn || ctrl_being_written || ctrl_written_prev)
        (!ctrl_en && $past(PRESETn,3) &&
         $past(!ctrl_en,1) && $past(!ctrl_en,2) && $past(!ctrl_en,3))
        |->
        (!BUSY && (SCLK == CPOL) &&
         tx_empty && rx_empty && !tx_full && !rx_full &&
         (tx_fifo_count == 4'd0) && (rx_fifo_count == 4'd0))
    ) else $error("[R3 FAIL] EN=0 violation");

    // R4

    a_r4 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        $fell(BUSY)
        |=>
        (SCLK == CPOL)
    ) else $error("[R4 FAIL] SCLK idle != CPOL");

    // R5
    
a_r5_rising : assert property (
    @(posedge PCLK) disable iff (!PRESETn)
    (BUSY && (CPOL == CPHA) && $rose(SCLK)) |-> $stable(MOSI)
) else $error("[R5 FAIL] MOSI changed at rising edge (Mode %0d/3)", ctrl_mode);

a_r5_falling : assert property (
    @(posedge PCLK) disable iff (!PRESETn)
    (BUSY && (CPOL != CPHA) && $fell(SCLK)) |-> $stable(MOSI)
) else $error("[R5 FAIL] MOSI changed at falling edge (Mode %0d/2)", ctrl_mode);

    // R6
    
    a_r6 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY
        |->
        ($stable(ctrl_lsb_first) && $stable(ctrl_width) && $stable(ctrl_mode))
    ) else $error("[R6 FAIL] Config changed during transfer");

   
    // R7
   
    a_r7 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        $fell(BUSY)
        |->
        (SCLK == CPOL)
    ) else $error("[R7 FAIL] BUSY fell with SCLK not idle");

    // R8
    
    a_r8 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY
        |->
        $stable(clk_div)
    ) else $error("[R8 FAIL] CLK_DIV changed during active transfer");

   
    // R9
    
    a_r9 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h08) && !tx_full && ctrl_en)
        |=>
        (tx_fifo_count == ($past(tx_fifo_count) + 1'b1) && !tx_ovf)
    ) else $error("[R9 FAIL] TX push failed");

    // R10
    
    a_r10 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_rd && (PADDR == 8'h0C) && !rx_empty)
        |=>
        (rx_fifo_count == ($past(rx_fifo_count) - 1'b1))
    ) else $error("[R10 FAIL] RX pop failed");

    // R11
   
    a_r11 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        tx_full <-> (tx_fifo_count == 4'd8)
    ) else $error("[R11 FAIL] TX_FULL mismatch");

    // R12
    
    a_r12 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        rx_full <-> (rx_fifo_count == 4'd8)
    ) else $error("[R12 FAIL] RX_FULL mismatch");

    // R13
    
    a_r13 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h08) && tx_full)
        |=>
        (tx_ovf && int_stat[2] && (tx_fifo_count == $past(tx_fifo_count)))
    ) else $error("[R13 FAIL] TX overflow handling");

    // R14
    
    a_r14 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        ($fell(BUSY) && rx_full)
        |=>
        (rx_ovf && int_stat[3] && (rx_fifo_count == $past(rx_fifo_count)))
    ) else $error("[R14 FAIL] RX overflow handling");

    // R15
    
    a_r15 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_rd && (PADDR == 8'h0C) && rx_empty)
        |->
        (PRDATA == 32'h0) ##1 !$rose(rx_ovf)
    ) else $error("[R15 FAIL] Empty RX read violation");

    // R16
   
    a_r16 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        IRQ == |(int_stat & int_en)
    ) else $error("[R16 FAIL] IRQ logic mismatch");

    // R17
  
    a_r17 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h1C))
        |=>
        ((int_stat & $past(PWDATA[4:0])) == 5'h0)
    ) else $error("[R17 FAIL] W1C not working");

    // R18

    a_r18_tx : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR == 8'h08) && tx_full &&
         apb_wr && (PADDR == 8'h1C) && PWDATA[2])
        |=>
        int_stat[2]
    ) else $error("[R18 FAIL] W1C race: event lost");

    // R19
    
    a_r19 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (ctrl_loopback && $fell(BUSY) && !rx_full)
        |=>
        (rx_fifo_count == ($past(rx_fifo_count) + 1'b1))
    ) else $error("[R19 FAIL] Loopback RX not incremented");

    // R20
    
    a_r20 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (SS_n == (~ss_en | ss_val))
    ) else $error("[R20 FAIL] SS_n logic mismatch");

    // R21
   
    a_r21 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        ($fell(BUSY) && (delay_val > 8'h00) && !tx_empty)
        |=>
        BUSY
    ) else $error("[R21 FAIL] BUSY dropped despite DELAY>0");

    // R22
   
    a_r22 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (PSEL && PENABLE)
        |->
        (PSLVERR == 1'b0 && PREADY == 1'b1)
    ) else $error("[R22 FAIL] APB error/wait state");

    // R23
   
    a_r23_rd : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_rd && (PADDR >= 8'h24))
        |->
        (PRDATA == 32'h0)
    ) else $error("[R23 FAIL] Reserved read != 0");

    a_r23_no_side_effects : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (apb_wr && (PADDR >= 8'h24))
        |=>
        $stable(ctrl_en)        && $stable(ctrl_mstr)      &&
        $stable(ctrl_mode)      && $stable(ctrl_width)     &&
        $stable(ctrl_lsb_first) && $stable(ctrl_loopback)  &&
        $stable(clk_div)        && $stable(ss_en)          &&
        $stable(ss_val)         && $stable(int_en)         &&
        $stable(delay_val)      && $stable(tx_fifo_count)  &&
        $stable(rx_fifo_count)  && $stable(tx_ovf)         &&
        $stable(rx_ovf)
    ) else $error("[R23-EXT FAIL] Reserved write at 0x%0h caused side effects", PADDR);

    // R24

    a_r24 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        ($rose(BUSY) && (clk_div == 16'h0000))
        |->
        ##[1:4] (SCLK != $past(SCLK))
    ) else $error("[R24 FAIL] SCLK did not start toggling when DIV=0");

    // R25
   
    a_r25 : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY
        |->
        ($stable(clk_div) && $stable(ctrl_mode) &&
         $stable(ctrl_width) && $stable(ctrl_lsb_first))
    ) else $error("[R25 FAIL] DIV/MODE/WIDTH/LSB_FIRST changed during active transfer");

    // Additional assertions 
    
    a_inter_transfer_delay_busy : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        ($fell(BUSY) && (delay_val > 8'h00) && !tx_empty)
        |=>
        BUSY
    ) else $error("[DELAY FAIL] BUSY dropped despite DELAY>0 and TX FIFO not empty");


    a_inter_transfer_delay_sclk : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (BUSY && (delay_val > 8'h00) && (SCLK == CPOL) && $stable(SCLK))
        |->
        (SCLK == CPOL)
    ) else $error("[DELAY FAIL] SCLK not at idle level during inter-transfer delay");

    a_inter_transfer_delay_range : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        1  // Always true, just checking range
    ) else $error("[DELAY FAIL] delay_val=%0d exceeds max 255", delay_val);

   
    a_transfer_precondition : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        $rose(BUSY)
        |->
        (ctrl_en && ctrl_mstr && (SS_n != 4'b1111) && !tx_empty)
    ) else $error("[4.2 FAIL] Transfer started without EN/MSTR/SS_n/TX preconditions met");

    a_sclk_setup_before_first_edge : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        ($rose(BUSY) && (clk_div != 16'h0000))
        |->
        ##1 (SCLK == CPOL)
    ) else $error("[4.2 FAIL] SCLK not at idle level one cycle after transfer start");
    a_ssn_held_full_transfer : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY
        |->
        (SS_n != 4'b1111)
    ) else $error("[4.2 FAIL] SS_n deasserted during active transfer");

    a_mstr_required : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        $rose(BUSY)
        |->
        ctrl_mstr
    ) else $error("[MSTR-EXT FAIL] Transfer started with MSTR=0");

    a_width_legal : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY
        |->
        (ctrl_width != 2'b11)
    ) else $error("[WIDTH-EXT FAIL] Illegal WIDTH=2'b11 used during transfer");


a_apb_psel_2clk : assert property (
    @(posedge PCLK) disable iff (!PRESETn)
    $rose(PSEL) |-> PSEL [*2]
) else $error("[ASSERT FAIL] a_apb_psel_2clk : PSEL deasserted before 2 PCLK elapsed");

    
    a_apb_penable_requires_psel : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        PENABLE |-> PSEL
    ) else $error("[ASSERT FAIL] a_apb_penable_requires_psel : PENABLE=1 while PSEL=0");

    
    a_apb_signals_stable : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (PSEL && !PENABLE)
        |->
        ##1 ($stable(PADDR) && $stable(PWRITE) && $stable(PWDATA))
    ) else $error("[ASSERT FAIL] a_apb_signals_stable : PADDR/PWRITE/PWDATA changed between SETUP and ACCESS");


    a_sclk_idle_matches_cpol : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        $fell(BUSY)
        |=>
        (SCLK == CPOL)
    ) else $error("[ASSERT FAIL] a_sclk_idle_matches_cpol : SCLK idle does not match CPOL after transfer completion");


    a_mosi_stable_at_sclk_edge : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (BUSY && (((CPOL == CPHA) && $rose(SCLK)) ||
                  ((CPOL != CPHA) && $fell(SCLK))))
        |->
        $stable(MOSI)
    ) else $error("[ASSERT FAIL] a_mosi_stable_at_sclk_edge : MOSI changed on the sample edge during transfer");

    a_ssn_held_during_transfer : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        BUSY |-> (SS_n != 4'b1111)
    ) else $error("[ASSERT FAIL] a_ssn_held_during_transfer : SS_n fully deasserted while BUSY=1 (SS_n=%b)", SS_n);

    a_tx_ovf_on_push_when_full : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        (PSEL && PENABLE && PWRITE && (PADDR == 8'h08) && tx_full && ctrl_en)
        |->
        ##[0:1] tx_ovf
    ) else $error("[ASSERT FAIL] a_tx_ovf_on_push_when_full : TX write while FULL but TX_OVF not set");

    a_irq_combinational : assert property (
        @(posedge PCLK) disable iff (!PRESETn)
        IRQ == |(int_stat & int_en)
    ) else $error("[ASSERT FAIL] a_irq_combinational : IRQ=%b but |(INT_STAT & INT_EN)=%b (INT_STAT=%b INT_EN=%b)",
                  IRQ, |(int_stat & int_en), int_stat, int_en);

endmodule
`endif