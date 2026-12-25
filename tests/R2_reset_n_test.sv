`ifndef R2_RESET_TEST_SV
`define R2_RESET_TEST_SV

//creating a class for the test
class r2_reset_test;

    static task run(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first thing we need 2 local variables to hold the expected data from the golden and the output data from the DUT
        bit [31:0] rd; //the variable that will be holding the data from dut / we will use it to read from it
        bit [31:0] expected; //the variable that will be used to store the golden model expected output

        //printing a massage that indicates that this is test 2
        $display("[INFO] r2_reset_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1
        //now we need to check that every register returned to its value >> we will read each register and then get the expected output and then send them to the scoreboard
    
        //reading the CTRL reg 0x00 address
        tb_top.u_apb_bfm.read_ctrl_reg(rd); // read from the dut
        expected = gm.apb_read(8'h00); // the predection is 0x00 / the reading and writing from or to the dut must be sync with the golden
        //we must sample the reg access as we read from the dut
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b0));
        //then we check using the scoreboard
        sb.check_apb_read(8'h00, expected, rd); // this task takes the 2 outputs and the address and it checks them

        //reading the STATUS reg its address is 0x04 and its value should be 0x0000_0012 and the meaning of 0x12 is the the TX_EMPTY and the RX_EMPTY should be equal to 1
        tb_top.u_apb_bfm.status_reg(rd); // as this task is read only so the rd will hold the actual value from the dut
        expected = gm.apb_read(8'h04);
        //sample the reg access as have to 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //CLK_DIV reg its address is 0x10 and reset value is 0
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);

        //SS_CTRL its address is 0x14 and reset value is 00
        tb_top.u_apb_bfm.read_ss_ctrl_reg(rd);
        expected = gm.apb_read(8'h14);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b0));
        sb.check_apb_read(8'h14, expected, rd);

        //INT_EN reg and its address is 0x18 and hte value is 00
        tb_top.u_apb_bfm.read_int_enable_reg(rd);
        expected = gm.apb_read(8'h18);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        sb.check_apb_read(8'h18, expected, rd);

        //INT_STAT and its address is 0x1C and its reset value is 00
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //DELAY reg its address is 0x20 and its reset value is 00
        tb_top.u_apb_bfm.read_delay_reg(rd);
        expected = gm.apb_read(8'h20);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b0));
        sb.check_apb_read(8'h20, expected, rd);

        //when the chip is in the reset mode all the ss_n is deasserted "equal 1" regardless of the SS_CTRL >> R3
        //SS_n pins must be = 4'hF
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); // This is strategy 2 we compare the dut's signal directly with the golden model
        
        //the IQR must be zero in the reset mode as like in R16 >> IRQ = |(INT_STAT & INT_EN) = |(0 & 0) = 0
        sb.check_irq(gm.IRQ, tb_top.spi.irq); //strategy 2

        //the SCLK stays at the idle state as when CTRL = 000000 so the CPOL = 0 and the CPHA = 0 so SCLK must be = 0
        if(tb_top.spi.sclk !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r2_reset_test: SCLK != 0 after reset, observed=%b", tb_top.spi.sclk);
            sb.error_count = sb.error_count + 1;
        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r2_reset_test");
        else
            $display("[TEST_FAILED] r2_reset_test errors=%0d", sb.get_error_count());
    
    endtask

endclass

`endif //R2_RESET_TEST_SV