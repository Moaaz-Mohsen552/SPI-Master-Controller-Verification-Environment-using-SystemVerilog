`ifndef R20_SS_CTRL_TEST_SV
`define R20_SS_CTRL_TEST_SV

//this test checks the SS_n behavior >> R20
//SS_n[i] must be equal to !SS_EN[i] | SS_VAL[i]
//SS_n must change combinationally after writing SS_CTRL
//the IP must never drive SS_n autonomously during the transfer
//we first write different SS_CTRL values while the chip is enabled and idle and check the SS_n equation
//then we run a transfer while SS_n is asserted and keep checking that SS_n does not change by itself
//then we deassert SS_CTRL manually after the transfer and check that SS_n follows the software write only
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r20_ss_ctrl_test;

    //helper task that calculates the expected SS_n value from SS_CTRL
    static task check_ss_equation(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [7:0]     ss_ctrl_val  // [7:4]=ss_val [3:0]=ss_en
    );

        bit [3:0] expected_ss;
        bit [3:0] ss_en;
        bit [3:0] ss_val;

        ss_en       = ss_ctrl_val[3:0];
        ss_val      = ss_ctrl_val[7:4];
        expected_ss = (~ss_en) | ss_val;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        if(tb_top.spi.ss_n !== expected_ss) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n equation failed. ss_ctrl=0x%02h Expected=0x%0h Observed=0x%0h", ss_ctrl_val, expected_ss, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that runs one transfer and checks that SS_n is not changed autonomously by the IP
    static task check_ss_no_autonomous_drive(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data      // data used for the loopback transfer
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss;
        bit [3:0]  ss_en;
        bit [3:0]  ss_val;
        int        i;

        ss_en       = ss_ctrl_val[3:0];
        ss_val      = ss_ctrl_val[7:4];
        expected_ss = (~ss_en) | ss_val;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning INT_STAT before starting this transfer
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing in the clk_div reg
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div}); 
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay so the test stays fast
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> this is the only thing that should control SS_n
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        if(tb_top.spi.ss_n !== expected_ss) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n equation failed before transfer. Expected=0x%0h Observed=0x%0h", expected_ss, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=1, lsb_first, mode, MSTR=1, EN=1
        ctrl_val = {width, 1'b1, lsb_first, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        for(i = 0; i < 20; i++) begin
            @(posedge tb_top.PCLK);

            if(tb_top.spi.ss_n !== expected_ss) begin
                $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n changed autonomously during transfer at cycle=%0d Expected=0x%0h Observed=0x%0h", i, expected_ss, tb_top.spi.ss_n);
                sb.error_count = sb.error_count + 1;
            end
        end

        //wait for the transfer to complete
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        if(tb_top.spi.ss_n !== expected_ss) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n changed autonomously after transfer done. Expected=0x%0h Observed=0x%0h", expected_ss, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> SS_n must still equal the formula after the transfer is done
        if(tb_top.spi.ss_n !== expected_ss) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n equation failed after transfer done. Expected=0x%0h Observed=0x%0h", expected_ss, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after the transfer >> TX_EMPTY must be 1 and BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> BUSY must be 0 after wait_transfer_done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: BUSY should be 0 after transfer done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after the transfer
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: TX_EMPTY should be 1 after transfer done but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop the loopback data to keep RX FIFO clean
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd); 
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //expected after ss_ctrl=0 >> SS_EN=0 so all SS_n must be 1
        if(tb_top.spi.ss_n !== 4'hF) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n should be 4'hF after software deasserts SS_CTRL but observed=0x%0h", tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> after software deasserts SS_CTRL, equation gives 4'hF
        if(tb_top.spi.ss_n !== 4'hF) begin
            $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: SS_n equation failed after software deasserts SS_CTRL. Expected=0x%0h Observed=0x%0h", 4'hF, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to clear any interrupt bits from transfer done or tx empty
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //cleaning first >> EN=0 flushes TX and RX FIFOs before the next directed/random iteration
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //idle the bus explicitly
        tb_top.u_apb_bfm.idle_bus();
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that writes different SS_CTRL values while idle and checks the combinational equation
    static task check_directed_ss_values(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 first then enable the chip with no transfer running
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //enable the chip but no TX data is written so the chip is idle
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0003);
        gm.apb_write(8'h00, 32'h0000_0003);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        //ss_en=0000 >> all SS_n must be 1111 regardless of ss_val
        check_ss_equation(gm, sb, cov, 8'b0000_0000);
        check_ss_equation(gm, sb, cov, 8'b1111_0000);

        //single slave selection with ss_val=0 >> selected slave goes low
        check_ss_equation(gm, sb, cov, 8'b0000_0001);
        check_ss_equation(gm, sb, cov, 8'b0000_0010);
        check_ss_equation(gm, sb, cov, 8'b0000_0100);
        check_ss_equation(gm, sb, cov, 8'b0000_1000);

        //ss_val=1 overrides the enabled slave and drives it high
        check_ss_equation(gm, sb, cov, 8'b0001_0001);
        check_ss_equation(gm, sb, cov, 8'b0010_0010);
        check_ss_equation(gm, sb, cov, 8'b0100_0100);
        check_ss_equation(gm, sb, cov, 8'b1000_1000);

        //mixed enable and value patterns
        check_ss_equation(gm, sb, cov, 8'b0101_1111);
        check_ss_equation(gm, sb, cov, 8'b1010_1111);
        check_ss_equation(gm, sb, cov, 8'b0011_1100);
        check_ss_equation(gm, sb, cov, 8'b1100_0011);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> deassert SS_CTRL and disable the chip
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        tb_top.u_apb_bfm.idle_bus();
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //the main task that we will run and use the helper task
    static task run(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first we declare a handle from the transaction class in order to use randomization
        spi_txn t;
        int     seed;
        int     i;

        //printing a massage that indicates that this is test R20
        $display("[INFO] r20_ss_ctrl_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking the combinational SS_n equation while idle

        $display("[INFO] r20_ss_ctrl_test: directed test_1 >> SS_n combinational equation for many SS_CTRL values");
        check_directed_ss_values(
            gm,
            sb,
            cov
        );


        //part 2 >> directed transfer tests checking that IP never changes SS_n autonomously

        $display("[INFO] r20_ss_ctrl_test: directed test_2 >> slave 0 stays asserted during and after transfer");
        check_ss_no_autonomous_drive(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00A5)
        );

        $display("[INFO] r20_ss_ctrl_test: directed test_3 >> slave 1 stays asserted during and after transfer");
        check_ss_no_autonomous_drive(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'h0000_BEEF)
        );

        $display("[INFO] r20_ss_ctrl_test: directed test_4 >> slave 2 stays asserted during and after transfer");
        check_ss_no_autonomous_drive(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'h0002),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data    (32'hCAFE_BABE)
        );


        //part 3 randomization >> 12 iterations to cover more random modes and SS_CTRL values
        $display("[INFO] r20_ss_ctrl_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 12; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b1;
                // make the clk_div reasonable to keep simulation fast and avoid DIV=0 which belongs to R24
                clk_div inside {[1:7]};
            }) begin
                $display("[SCOREBOARD_ERROR] r20_ss_ctrl_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r20_ss_ctrl_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_ss_no_autonomous_drive(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data    (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r20_ss_ctrl_test");
        else
            $display("[TEST_FAILED] r20_ss_ctrl_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R20_SS_CTRL_TEST_SV