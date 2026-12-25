`ifndef R3_EN_DISABLE_TEST_SV
`define R3_EN_DISABLE_TEST_SV

//this test checks the behavior when EN=0
//when EN goes to 0 >> the shifter must be held in reset, both TX and RX FIFOs must be empty, and SCLK must stay at the CPOL idle level
//we first configure the chip with EN=1 and push data into the TX FIFO without asserting SS_n so no transfer starts
//then we flip EN to 0 and check all the conditions above
//we test all 4 SPI modes to cover both CPOL=0 and CPOL=1 idle levels for SCLK
//we will have 2 parts >> part 1 : directed corner cases covering all 4 modes, part 2 : randomizing

//creating a class for the test
class r3_en_disable_test;

    //helper task that configures EN=1 pushes TX data then flips EN=0 and checks all EN=0 conditions
    static task check_en_zero_behavior(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode >> CPOL = mode[1] >> determines the SCLK idle level
        input bit [31:0]    tx_data,     // data to push into TX FIFO before disabling EN
        input bit [7:0]     ss_ctrl_val  // ss_ctrl value to write while EN=0 >> SS_n must follow R20 equation
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit        cpol; // CPOL = mode[1] >> this is the expected SCLK idle level when EN=0
        bit [3:0]  expected_ss_n;

        cpol = mode[1]; // CPOL is bit[1] of the mode field
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4]; // R20 equation

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //first configure the chip with EN=1 and MSTR=1 and the given mode >> width=00 loopback=0 lsb_first=0
        //we keep ss_en=0000 in this step so SS_n stays deasserted and no transfer starts even after we push TX data
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, 2'b00, 1'b0, 1'b0, mode, 1'b1, 1'b1}); // EN=1 MSTR=1 with the given mode
        gm.apb_write(8'h00, {24'b0, 2'b00, 1'b0, 1'b0, mode, 1'b1, 1'b1}); //sending the same data to the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //pushing tx_data into the TX FIFO >> SS_n is not asserted so no transfer will start
        tb_top.u_apb_bfm.tx_data_reg(tx_data); // pushing some data into the TX FIFO
        gm.apb_write(8'h08, tx_data); //mirroring to the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        //reading STATUS to confirm that the TX FIFO actually has data >> TX_EMPTY bit[2] must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> TX_EMPTY must be 0 to confirm the data actually went into the FIFO
        if(rd[2] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: TX_EMPTY should be 0 after pushing TX data but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now flip EN to 0 >> this must flush both FIFOs immediately and hold the FSM in reset
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, 2'b00, 1'b0, 1'b0, mode, 1'b1, 1'b0}); // EN=0 MSTR=1 with the same mode
        gm.apb_write(8'h00, {24'b0, 2'b00, 1'b0, 1'b0, mode, 1'b1, 1'b0}); //mirroring to the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after EN=0 and checking that the FIFOs are flushed and BUSY is cleared
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //TX_EMPTY bit[2] must be 1 >> EN=0 must flush the TX FIFO
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: TX_EMPTY should be 1 after EN=0 but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //RX_EMPTY bit[4] must be 1 >> EN=0 must flush the RX FIFO
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: RX_EMPTY should be 1 after EN=0 but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //BUSY bit[0] must be 0 >> no transfer can be active when EN=0
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: BUSY should be 0 after EN=0 but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now write SS_CTRL with ss_ctrl_val while EN=0
        //SS_n must follow SS_CTRL equation >> R20 >> SS_n[i] = !SS_EN[i] | SS_VAL[i]
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'b0, ss_ctrl_val}); // writing SS_CTRL while EN=0
        gm.apb_write(8'h14, {24'b0, ss_ctrl_val}); //mirroring to the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //explicit check as a backup >> SS_n must follow the R20 equation even when EN=0
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: SS_n equation mismatch when EN=0. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //checking SCLK >> when EN=0 SCLK must stay at the CPOL idle level
        //CPOL = mode[1] >> CPOL=0 means SCLK idles low, CPOL=1 means SCLK idles high
        if(tb_top.spi.sclk !== cpol) begin
            $display("[SCOREBOARD_ERROR] r3_en_disable_test: SCLK should be CPOL=%b when EN=0 but observed=%b", cpol, tb_top.spi.sclk);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //sample config coverage after EN=0 check
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(1'b0), 
            .width(2'b00), 
            .clk_div(16'h0000), 
            .loopback(1'b0), 
            .en(1'b0), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> deassert SS_CTRL before the next iteration so we always start from a clean state
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); // deassert all slaves
        gm.apb_write(8'h14, 32'h0000_0000); //mirroring to the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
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

        //printing a massage that indicates that this is test R3
        $display("[INFO] r3_en_disable_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1

        //part 1 >> directed tests

        //directed test_1 >> mode=00 CPOL=0 >> SCLK must be 0 when EN=0
        $display("[INFO] r3_en_disable_test: directed test_1 >> mode=00 CPOL=0 SCLK must be 0 when EN=0");
        check_en_zero_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b00),         // CPOL=0 CPHA=0
            .tx_data    (32'h0000_00A5), // known pattern to confirm FIFO has data
            .ss_ctrl_val(8'b0000_1111)   // [7:4]=ss_val=0000 [3:0]=ss_en=1111 >> expecting SS_n=0000 by R20
        );

        //directed test_2 >> mode=01 CPOL=0 >> SCLK must still be 0 when EN=0
        $display("[INFO] r3_en_disable_test: directed test_2 >> mode=01 CPOL=0 SCLK must be 0 when EN=0");
        check_en_zero_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b01),         // CPOL=0 CPHA=1
            .tx_data    (32'h0000_005A), // different known pattern
            .ss_ctrl_val(8'b0000_0001)   // [7:4]=ss_val=0000 [3:0]=ss_en=0001 >> expecting SS_n=1110 by R20
        );

        //directed test_3 >> mode=10 CPOL=1 >> SCLK must be 1 when EN=0
        $display("[INFO] r3_en_disable_test: directed test_3 >> mode=10 CPOL=1 SCLK must be 1 when EN=0");
        check_en_zero_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b10),         // CPOL=1 CPHA=0
            .tx_data    (32'h0000_00FF), // all ones
            .ss_ctrl_val(8'b0000_0100)   // [7:4]=ss_val=0000 [3:0]=ss_en=0100 >> expecting SS_n=1011 by R20
        );

        //directed test_4 >> mode=11 CPOL=1 >> SCLK must still be 1 when EN=0
        $display("[INFO] r3_en_disable_test: directed test_4 >> mode=11 CPOL=1 SCLK must be 1 when EN=0");
        check_en_zero_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b11),         // CPOL=1 CPHA=1
            .tx_data    (32'h0000_00AA), // alternating pattern
            .ss_ctrl_val(8'b0000_1010)   // [7:4]=ss_val=0000 [3:0]=ss_en=1010 >> expecting SS_n=0101 by R20
        );

        //part 2 randomization >> 20 iterations to cover more random combinations of mode and TX data and SS_CTRL
        $display("[INFO] r3_en_disable_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 20; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero so we are actually changing SS_n while EN=0
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8}; // one slave at a time
                ss_val == 4'h0;                        // drive selected SS_n low according to R20
                // cap clk_div to keep simulation fast
                clk_div inside {[0:15]};
            }) begin
                $display("[SCOREBOARD_ERROR] r3_en_disable_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r3_en_disable_test: iter=%0d %s", i, t.sprint());

            //calling our helper with randomized values
            check_en_zero_behavior(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .tx_data    (t.tx_data),
                .ss_ctrl_val({t.ss_val, t.ss_en}) // [7:4]=ss_val [3:0]=ss_en
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r3_en_disable_test");
        else
            $display("[TEST_FAILED] r3_en_disable_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R3_EN_DISABLE_TEST_SV