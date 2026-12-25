`ifndef R22_APB_PROTOCOL_TEST_SV
`define R22_APB_PROTOCOL_TEST_SV

//this test checks that the APB signals are always correct >> PREADY must be 1 (zero wait states) and PSLVERR must be 0 (no slave errors) for every register access
//we will write and read from every register and check PREADY and PSLVERR directly after each access
//the SVA handles the cycle accurate check during the ACCESS phase >> but I decided to make a a double check so if the SVA misses something we still catch it
//no transfer will happen in this test >> only register accesses to verify the APB protocol behavior

//creating a class for the test
class r22_apb_protocol_test;

    static task run(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first thing we need 2 local variables to hold the expected data from the golden and the output data from the DUT
        bit [31:0] rd; //the variable that will be holding the data from dut / we will use it to read from it
        bit [31:0] expected; //the variable that will be used to store the golden model expected output

        //printing a massage that indicates that this is test R22
        $display("[INFO] r22_apb_protocol_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1

        //first we check PREADY and PSLVERR right after reset before doing any access >> they must already be correct
        //PREADY must always be 1
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 before any access, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end

        //PSLVERR must always be 0 >> the spec says it is reserved and tied to 0
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 before any access, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //CTRL reg 0x00 >> EN=1 MSTR=1 mode=0 width=8b no loopback msb first
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0003);
        gm.apb_write(8'h00, 32'h0000_0003);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after CTRL write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after CTRL write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after CTRL write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_ctrl_reg(rd);
        expected = gm.apb_read(8'h00);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b0));
        sb.check_apb_read(8'h00, expected, rd);
        //checking PREADY and PSLVERR after CTRL read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after CTRL read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after CTRL read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //STATUS reg 0x04 >> read only so we only read it
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));
        //checking PREADY and PSLVERR after STATUS read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after STATUS read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after STATUS read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.tx_data_reg(32'h0000_00A5); // pushing 0xA5 into the TX FIFO
        gm.apb_write(8'h08, 32'h0000_00A5);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after TX_DATA write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after TX_DATA write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after TX_DATA write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //RX_DATA reg 0x0C >> read only so we only read it
        tb_top.u_apb_bfm.rx_data_reg(rd); // reading from an empty RX FIFO >> should return 0
        expected = gm.apb_read(8'h0C); // golden model also returns 0 as RX FIFO is empty
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);
        //checking PREADY and PSLVERR after RX_DATA read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after RX_DATA read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after RX_DATA read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //CLK_DIV reg 0x10
        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0003);
        gm.apb_write(8'h10, 32'h0000_0003);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after CLK_DIV write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after CLK_DIV write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after CLK_DIV write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);
        //checking PREADY and PSLVERR after CLK_DIV read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after CLK_DIV read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after CLK_DIV read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //SS_CTRL reg 0x14 >> ss_val=1111 ss_en=0000 so SS_n stays deasserted and no transfer will start
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_00F0); // [7:4]=ss_val=1111 [3:0]=ss_en=0000
        gm.apb_write(8'h14, 32'h0000_00F0);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after SS_CTRL write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after SS_CTRL write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after SS_CTRL write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_ss_ctrl_reg(rd);
        expected = gm.apb_read(8'h14);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b0));
        sb.check_apb_read(8'h14, expected, rd);
        //checking PREADY and PSLVERR after SS_CTRL read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after SS_CTRL read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after SS_CTRL read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end
        //also verify SS_n is correct after the SS_CTRL write >> R20
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); // strategy 2

        //INT_EN reg 0x18
        tb_top.u_apb_bfm.write_int_enable_reg(32'h0000_001F);
        gm.apb_write(8'h18, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after INT_EN write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after INT_EN write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after INT_EN write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_int_enable_reg(rd);
        expected = gm.apb_read(8'h18);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        sb.check_apb_read(8'h18, expected, rd);
        //checking PREADY and PSLVERR after INT_EN read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after INT_EN read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after INT_EN read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //INT_STAT reg 0x1C >> W1C register >> no events fired so INT_STAT is still 0
        //writing 0x1F tries to clear all bits >> they are already 0 so they stay 0
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after INT_STAT write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after INT_STAT write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after INT_STAT write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C); // should be 0x00 >> no events fired throughout this test
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);
        //checking PREADY and PSLVERR after INT_STAT read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after INT_STAT read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after INT_STAT read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //DELAY reg 0x20
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_00A5);
        gm.apb_write(8'h20, 32'h0000_00A5);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after DELAY write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after DELAY write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after DELAY write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        tb_top.u_apb_bfm.read_delay_reg(rd);
        expected = gm.apb_read(8'h20);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b0));
        sb.check_apb_read(8'h20, expected, rd);
        //checking PREADY and PSLVERR after DELAY read
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PREADY != 1 after DELAY read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r22_apb_protocol_test: PSLVERR != 0 after DELAY read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //final IRQ check >> INT_STAT is 0 throughout this test so IRQ must be 0
        sb.check_irq(gm.IRQ, tb_top.spi.irq); //strategy 2

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r22_apb_protocol_test");
        else
            $display("[TEST_FAILED] r22_apb_protocol_test errors=%0d", sb.get_error_count());
    
    endtask

endclass

`endif //R22_APB_PROTOCOL_TEST_SV