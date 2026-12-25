`ifndef R23_RESERVED_OFFSET_TEST_SV
`define R23_RESERVED_OFFSET_TEST_SV

//this test checks that all reserved offsets >= 0x24 behave correctly
//reads from any reserved address must return 0 and writes must be completely ignored >> no side effects on any actual register
//we first configure all actual R/W registers with known values so we can compare them after the reserved writes to make sure nothing changed
//we also check PREADY=1 and PSLVERR=0 for every reserved access >> reserved access is still a valid APB transaction that must complete normally
//no transfer will happen in this test >> only register accesses

//creating a class for the test
class r23_reserved_offset_test;

    static task run(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first thing we need 2 local variables to hold the expected data from the golden and the output data from the DUT
        bit [31:0] rd; //the variable that will be holding the data from dut / we will use it to read from it
        bit [31:0] expected; //the variable that will be used to store the golden model expected output

        //printing a massage that indicates that this is test R23
        $display("[INFO] r23_reserved_offset_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1

        //first we configure all actual R/W registers with known values so we can detect later if any thing wrong happened to them
        //we keep ss_en = 0000 so SS_n stays deasserted and no transfer starts even with EN=1

        //writing in the CTRL reg 0x00 >> EN=1 MSTR=1 mode=0 width=8b
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0003);
        gm.apb_write(8'h00, 32'h0000_0003);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //writing in the CLK_DIV reg 0x10
        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0005);
        gm.apb_write(8'h10, 32'h0000_0005);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        //writing in the SS_CTRL reg 0x14 >> ss_val=1111 ss_en=0000 so SS_n stays deasserted
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_00F0);
        gm.apb_write(8'h14, 32'h0000_00F0);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //writing in the INT_EN reg 0x18
        tb_top.u_apb_bfm.write_int_enable_reg(32'h0000_000F);
        gm.apb_write(8'h18, 32'h0000_000F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));

        //writing in the DELAY reg 0x20
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0055);
        gm.apb_write(8'h20, 32'h0000_0055);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));


        //reading from reserved address 0x24 >> must return 0
        tb_top.u_apb_bfm.apb_read(8'h24, rd); // reading from a reserved address
        expected = gm.apb_read(8'h24); // golden model returns 0 for any reserved address >> default case
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h24), .PWRITE(1'b0));
        sb.check_apb_read(8'h24, expected, rd); // scoreboard checks that rd == 0
        //also checking PREADY and PSLVERR >> reserved access is still a valid APB transaction
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x24 read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x24 read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //reading from reserved address 0x28 >> must return 0
        tb_top.u_apb_bfm.apb_read(8'h28, rd); // reading from a reserved address
        expected = gm.apb_read(8'h28); // golden model returns 0
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h28), .PWRITE(1'b0));
        sb.check_apb_read(8'h28, expected, rd);
        //also checking PREADY and PSLVERR
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x28 read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x28 read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //reading from reserved address 0x2C >> must return 0
        tb_top.u_apb_bfm.apb_read(8'h2C, rd); // reading from a reserved address
        expected = gm.apb_read(8'h2C); // golden model returns 0
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h2C), .PWRITE(1'b0));
        sb.check_apb_read(8'h2C, expected, rd);
        //also checking PREADY and PSLVERR
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x2C read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x2C read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //reading from reserved address 0x30 >> must return 0
        tb_top.u_apb_bfm.apb_read(8'h30, rd); // reading from a reserved address
        expected = gm.apb_read(8'h30); // golden model returns 0
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h30), .PWRITE(1'b0));
        sb.check_apb_read(8'h30, expected, rd);
        //also checking PREADY and PSLVERR
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x30 read, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x30 read, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //part 2 >> writes to reserved addresses must be completely ignored
        //we write a very obvious non-zero pattern so if it leaks into any actual register we will catch it very easily

        //writing to reserved address 0x24 with an obvious non-zero pattern
        tb_top.u_apb_bfm.apb_write(8'h24, 32'hDEAD_BEEF); // writing obvious pattern to reserved address
        gm.apb_write(8'h24, 32'hDEAD_BEEF); // golden model also ignores this >> default case does nothing
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h24), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after reserved write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x24 write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x24 write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //writing to reserved address 0x28 with an obvious non-zero pattern
        tb_top.u_apb_bfm.apb_write(8'h28, 32'hBEEF_CAFE); // writing obvious pattern to reserved address
        gm.apb_write(8'h28, 32'hBEEF_CAFE); // golden model ignores this
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h28), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after reserved write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x28 write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x28 write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //writing to reserved address 0x2C with all ones >> a very aggressive pattern
        tb_top.u_apb_bfm.apb_write(8'h2C, 32'hFFFF_FFFF); // writing all 1s to reserved address
        gm.apb_write(8'h2C, 32'hFFFF_FFFF); // golden model ignores this
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h2C), .PWRITE(1'b1));
        //checking PREADY and PSLVERR after reserved write
        if(tb_top.apb.pready !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PREADY != 1 after reserved 0x2C write, observed=%b", tb_top.apb.pready);
            sb.error_count = sb.error_count + 1;
        end
        if(tb_top.apb.pslverr !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r23_reserved_offset_test: PSLVERR != 0 after reserved 0x2C write, observed=%b", tb_top.apb.pslverr);
            sb.error_count = sb.error_count + 1;
        end

        //now we read the reserved addresses again after writing to them >> they must still return 0
        //this confirms that even the reserved space itself was not damged by the writing

        //reading reserved 0x24 again after writing to it >> must still be 0
        tb_top.u_apb_bfm.apb_read(8'h24, rd);
        expected = gm.apb_read(8'h24);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h24), .PWRITE(1'b0));
        sb.check_apb_read(8'h24, expected, rd);

        //reading reserved 0x28 again after writing to it >> must still be 0
        tb_top.u_apb_bfm.apb_read(8'h28, rd);
        expected = gm.apb_read(8'h28);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h28), .PWRITE(1'b0));
        sb.check_apb_read(8'h28, expected, rd);

        //reading reserved 0x2C again after writing to it >> must still be 0
        tb_top.u_apb_bfm.apb_read(8'h2C, rd);
        expected = gm.apb_read(8'h2C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h2C), .PWRITE(1'b0));
        sb.check_apb_read(8'h2C, expected, rd);

        //now we read all actual R/W registers and compare with the golden model
        //the golden model was not affected by the reserved writes so if the DUT registers changed we will catch it

        //reading CTRL and checking it still has the original value >> 0x03
        tb_top.u_apb_bfm.read_ctrl_reg(rd);
        expected = gm.apb_read(8'h00);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b0));
        sb.check_apb_read(8'h00, expected, rd);

        //reading STATUS and checking it is still correct
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //reading CLK_DIV and checking it still has the original value >> 0x0005
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);

        //reading SS_CTRL and checking it still has the original value >> 0xF0
        tb_top.u_apb_bfm.read_ss_ctrl_reg(rd);
        expected = gm.apb_read(8'h14);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b0));
        sb.check_apb_read(8'h14, expected, rd);

        //reading INT_EN and checking it still has the original value >> 0x0F
        tb_top.u_apb_bfm.read_int_enable_reg(rd);
        expected = gm.apb_read(8'h18);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        sb.check_apb_read(8'h18, expected, rd);

        //reading INT_STAT and checking it is still 0 >> no events fired throughout this test
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //reading DELAY and checking it still has the original value >> 0x55
        tb_top.u_apb_bfm.read_delay_reg(rd);
        expected = gm.apb_read(8'h20);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b0));
        sb.check_apb_read(8'h20, expected, rd);

        //also verify SS_n is still correct >> reserved writes must not affect the SS_n pins
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); // strategy 2

        //the IRQ must still be 0 >> no events fired throughout this test
        sb.check_irq(gm.IRQ, tb_top.spi.irq); //strategy 2

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r23_reserved_offset_test");
        else
            $display("[TEST_FAILED] r23_reserved_offset_test errors=%0d", sb.get_error_count());
    
    endtask

endclass

`endif //R23_RESERVED_OFFSET_TEST_SV