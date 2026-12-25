`ifndef R15_RX_EMPTY_READ_TEST_SV
`define R15_RX_EMPTY_READ_TEST_SV

//this test checks the RX empty read behavior >> R15
//RX_DATA read while RX_EMPTY=1 must return 0
//RX_DATA read while RX_EMPTY=1 must NOT set STATUS.RX_OVF bit[6]
//RX_DATA read while RX_EMPTY=1 must NOT set INT_STAT[RX_OVF] bit[3]
//we first check the reset empty case, then we do loopback transfer and pop the only RX entry
//after the FIFO becomes empty again we read RX_DATA one more time and check that it returns 0 and no RX_OVF is set
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r15_rx_empty_read_test;

    //helper task that checks RX_DATA read while RX_EMPTY=1 does not cause RX_OVF
    static task check_rx_empty_read(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data      // data used for the one loopback transfer
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //first read STATUS before doing any RX_DATA read >> RX_EMPTY must be 1 and RX_OVF must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 before the empty read
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_EMPTY should be 1 before empty RX_DATA read but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must be 0 before the empty read
        if(rd[6] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_OVF should be 0 before empty RX_DATA read but observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //reading while RX FIFO is empty >> must return 0 and must not set RX_OVF
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);

        //explicit check >> empty RX_DATA read must return 0
        if(rd !== 32'h0000_0000) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_DATA read while RX_EMPTY should return 0 but observed=0x%08h", rd);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after empty RX_DATA read >> RX_OVF must still be 0 and RX_EMPTY must still be 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must stay 1 after empty read
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_EMPTY should stay 1 after empty RX_DATA read but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must not be set by empty read
        if(rd[6] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_OVF was set by empty RX_DATA read but observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT after empty RX_DATA read >> RX_OVF interrupt bit[3] must still be 0
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> INT_STAT[3] must not be set by empty read
        if(rd[3] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: INT_STAT[RX_OVF] bit[3] was set by empty RX_DATA read, observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> RX_OVF masked/no effect because empty read is not an error
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_MASKED),
            .rx_full       (spi_coverage::IQR_MASKED),
            .tx_ovf        (spi_coverage::IQR_MASKED),
            .rx_ovf        (spi_coverage::IQR_MASKED),
            .transfer_done (spi_coverage::IQR_MASKED)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now configure one real loopback transfer then pop it, so we also check the empty read after normal RX activity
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
        //Writing >> ss_en must be non-zero and ss_val must be 0 so a slave is selected and the transfer can start
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we check the direct equation here because SS_n is controlled only by SS_CTRL
        //SS_n[i] = !SS_EN[i] | SS_VAL[i]
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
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
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> because loopback=1 the same word should be received
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        //wait for the transfer to complete so the RX FIFO gets exactly one entry
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after the transfer >> RX_EMPTY must be 0 now because one entry is received
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 0 after the loopback transfer
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_EMPTY should be 0 after one loopback transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample config coverage with one RX entry
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h1),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //first pop the valid received data
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the only entry, RX_EMPTY must be 1 again
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must return to 1 after popping the only entry
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_EMPTY should be 1 after popping the only RX entry but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must still be 0 before the second empty read
        if(rd[6] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_OVF should still be 0 before second empty read but observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //read again while RX_EMPTY=1 >> must return 0 and must not set RX_OVF
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);

        //explicit check >> the second empty RX_DATA read must also return 0
        if(rd !== 32'h0000_0000) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: second RX_DATA read while RX_EMPTY should return 0 but observed=0x%08h", rd);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after second empty RX_DATA read >> RX_OVF must still be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must stay 1 after the second empty read
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_EMPTY should stay 1 after second empty RX_DATA read but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must not be set by the second empty read
        if(rd[6] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: RX_OVF was set by second empty RX_DATA read but observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT after second empty RX_DATA read >> RX_OVF interrupt bit[3] must still be 0
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> INT_STAT[3] must still not be set by empty read
        if(rd[3] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: INT_STAT[RX_OVF] bit[3] was set by second empty RX_DATA read, observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to clear any interrupt bits from the transfer done or tx empty events
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //deassert SS_CTRL before the next iteration
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //cleaning first >> EN=0 flushes TX and RX FIFOs before the next directed/random iteration
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //idle the bus explicitly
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

        //printing a massage that indicates that this is test R15
        $display("[INFO] r15_rx_empty_read_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking empty RX read before and after real RX activity

        $display("[INFO] r15_rx_empty_read_test: directed test_1 >> 8-bit empty read check");
        check_rx_empty_read(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0000),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00A5)
        );

        $display("[INFO] r15_rx_empty_read_test: directed test_2 >> 16-bit empty read check");
        check_rx_empty_read(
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

        $display("[INFO] r15_rx_empty_read_test: directed test_3 >> 32-bit empty read check");
        check_rx_empty_read(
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


        //part 2 randomization >> 10 iterations to cover more random modes and widths while checking the same empty read behavior
        $display("[INFO] r15_rx_empty_read_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 10; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because we do one loopback transfer after the first empty read
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[0:7]};
            }) begin
                $display("[SCOREBOARD_ERROR] r15_rx_empty_read_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r15_rx_empty_read_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_rx_empty_read(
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
            $display("[TEST_PASSED] r15_rx_empty_read_test");
        else
            $display("[TEST_FAILED] r15_rx_empty_read_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R15_RX_EMPTY_READ_TEST_SV