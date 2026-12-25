`ifndef R21_DELAY_BETWEEN_TRANSFERS_TEST_SV
`define R21_DELAY_BETWEEN_TRANSFERS_TEST_SV

//this test checks the DELAY behavior between consecutive transfers >> R21
//when DELAY > 0 and another TX word is queued, the master must insert DELAY SCLK half-cycles of idle between the transfers
//during the delay time SCLK must stay at the CPOL idle level
//BUSY must stay 1 until the queued transfer sequence is fully done
//we queue 2 TX words back to back and then monitor the SCLK gap between the first transfer and the second transfer
//we also read 2 RX words to make sure both queued transfers really completed
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r21_delay_between_transfers_test;

    //helper task that monitors SCLK and checks that an idle gap exists between two consecutive transfers
    static task check_sclk_delay_gap(
        spi_scoreboard  sb,
        ref bit             monitor_done,
        input bit [1:0]     mode,       // SPI mode >> CPOL = mode[1]
        input bit [1:0]     width,      // transfer width
        input bit [15:0]    clk_div,    // clk_div value
        input bit [7:0]     delay_val   // DELAY value in SCLK half-cycles
    );

        bit        cpol;
        bit        prev_sclk;
        int        width_bits;
        int        edge_count;
        int        idle_count;
        int        min_idle_cycles;
        int        timeout_count;
        int        settle_count;

        cpol = mode[1];

        if(width == 2'b00)
            width_bits = 8;
        else if(width == 2'b01)
            width_bits = 16;
        else
            width_bits = 32;

        min_idle_cycles = delay_val * (clk_div + 1);
        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        prev_sclk = tb_top.spi.sclk;
        edge_count = 0;
        timeout_count = 0;

        while(edge_count == 0 && timeout_count < 10000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk !== prev_sclk) begin
                edge_count++;
                prev_sclk = tb_top.spi.sclk;
            end
        end

        //explicit check >> the first transfer must really start
        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TIMEOUT waiting for first transfer SCLK edge");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now count the rest of the SCLK edges of the first transfer
        //each bit has 2 SCLK half-cycles so the first transfer has width_bits*2 SCLK edges
        timeout_count = 0;

        while(edge_count < (width_bits * 2) && timeout_count < 100000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk !== prev_sclk) begin
                edge_count++;
                prev_sclk = tb_top.spi.sclk;
            end
        end

        //explicit check >> the first transfer must complete its expected SCLK edges
        if(timeout_count >= 100000) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TIMEOUT while counting the first transfer SCLK edges");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        settle_count = 0;

        while(tb_top.spi.sclk !== cpol && settle_count < 10000) begin
            @(posedge tb_top.PCLK);
            #1;
            settle_count++;
        end

        //explicit check >> SCLK must return to CPOL after the first transfer
        if(settle_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TIMEOUT waiting for SCLK to return to CPOL after first transfer");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now SCLK is at CPOL, so we count the idle PCLK cycles until the next transfer toggles SCLK again
        idle_count = 0;
        timeout_count = 0;

        while(tb_top.spi.sclk === cpol && timeout_count < 100000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk === cpol)
                idle_count++;
        end

        //explicit check >> there must be another SCLK edge for the second queued transfer
        if(timeout_count >= 100000) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TIMEOUT waiting for second transfer SCLK edge");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end

        //explicit check >> idle SCLK time must be at least DELAY half-cycles
        //we allow one PCLK sampling margin because the checker samples after #1 and the DUT changes SCLK on the clock edge
        if((min_idle_cycles > 0) && (idle_count + 1 < min_idle_cycles)) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: DELAY idle gap too short. Expected at least %0d PCLK cycles, Observed=%0d", min_idle_cycles, idle_count);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> SCLK must leave the idle level only after the idle gap
        if(delay_val > 0 && idle_count == 0) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: no idle SCLK gap was inserted when DELAY=%0d", delay_val);
            sb.error_count = sb.error_count + 1;
        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that runs 2 queued transfers and checks the DELAY idle gap between them
    static task check_delay_between_two_transfers(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     delay_val,   // DELAY value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data_1,   // first transfer data
        input bit [31:0]    tx_data_2    // second transfer data
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;
        bit        monitor_done;
        int        timeout_count;

        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4]; // R20 equation

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to flush and return SCLK back to the idle level
        repeat(3) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning INT_STAT before starting this transfer sequence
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
        //writing non-zero delay so it must be inserted between the 2 queued transfers
        tb_top.u_apb_bfm.write_delay_reg({24'h0, delay_val});
        gm.apb_write(8'h20, {24'h0, delay_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> ss_en must be non-zero and ss_val must be 0 so a slave is selected and the transfers can start
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we check the direct equation here instead of gm.SS_n because SS_n is controlled by SS_CTRL
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=0, lsb_first, mode, MSTR=1, EN=1
        //loopback is disabled here because R21 is only about the DELAY gap, not the loopback data path
        ctrl_val = {width, 1'b0, lsb_first, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to latch the CTRL mode and settle SCLK at CPOL before the monitor starts
        repeat(3) @(posedge tb_top.PCLK);
        #1;

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(delay_val)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the SCLK delay monitor before pushing the data
        //the monitor will watch the gap between the first and second transfer
        monitor_done = 1'b0;
        fork
            check_sclk_delay_gap(
                sb,
                monitor_done,
                .mode(mode),
                .width(width),
                .clk_div(clk_div),
                .delay_val(delay_val)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        gm.set_miso_word(32'h0000_0000);
        tb_top.u_apb_bfm.tx_data_reg(tx_data_1);
        gm.apb_write(8'h08, tx_data_1);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        //non-loopback transfer >> second queued transfer also needs its own external MISO word
        gm.set_miso_word(32'h0000_0000);
        tb_top.u_apb_bfm.tx_data_reg(tx_data_2);
        gm.apb_write(8'h08, tx_data_2);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //during the queued transfer sequence, BUSY should go high
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b1));

        //explicit check >> at this point either BUSY is 1 or TX FIFO still has queued data
        if(rd[0] !== 1'b1 && rd[2] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: transfer sequence did not appear active after queuing two TX words. STATUS=0x%08h", rd);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until both transfers are done and TX FIFO is empty
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);

        //wait until the monitor has finished checking the idle gap
        timeout_count = 0;
        while(monitor_done == 1'b0 && timeout_count < 100000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor must finish before timeout
        if(timeout_count >= 100000) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TIMEOUT waiting for delay monitor to finish");
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after both transfers >> TX_EMPTY must be 1, RX should contain 2 entries, BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> BUSY must be 0 after both transfers are done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: BUSY should be 0 after both queued transfers but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after both transfers are done
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: TX_EMPTY should be 1 after both queued transfers but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because two words were received
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: RX_EMPTY should be 0 after receiving two words but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample config coverage with 2 RX entries
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h2),
            .delay(delay_val)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //read the first received word to pop it from RX FIFO
        //we do not compare RX_DATA here because this test is only concerned with the delay gap
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));

        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the two received words, RX_EMPTY must return to 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping both RX words
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: RX_EMPTY should be 1 after popping the two RX words but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to clear any interrupt bits from transfer done or tx empty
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
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov
    );

        //first we declare a handle from the transaction class in order to use randomization
        spi_txn t;
        int     seed;
        int     i;
        bit [7:0] random_delay;

        //printing a massage that indicates that this is test R21
        $display("[INFO] r21_delay_between_transfers_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking DELAY idle gap for different widths and delay values

        $display("[INFO] r21_delay_between_transfers_test: directed test_1 >> 8-bit delay=1");
        check_delay_between_two_transfers(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .delay_val  (8'h01),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data_1  (32'h0000_00A5),
            .tx_data_2  (32'h0000_005A)
        );

        $display("[INFO] r21_delay_between_transfers_test: directed test_2 >> 8-bit delay=4");
        check_delay_between_two_transfers(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b00),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .delay_val  (8'h04),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data_1  (32'h0000_003C),
            .tx_data_2  (32'h0000_00C3)
        );

        $display("[INFO] r21_delay_between_transfers_test: directed test_3 >> 16-bit delay=8");
        check_delay_between_two_transfers(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b01),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .delay_val  (8'h08),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data_1  (32'h0000_BEEF),
            .tx_data_2  (32'h0000_1234)
        );


        //part 2 randomization >> 6 iterations to cover more random modes and delay values
        $display("[INFO] r21_delay_between_transfers_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 6; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // keep width small most of the time to keep this timing test fast
                width inside {2'b00, 2'b01};
                // ss_en must be non-zero because we need the transfers to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b0;
                // make the clk_div reasonable to keep simulation fast and avoid DIV=0 which is tested in R24
                clk_div inside {[1:2]};
            }) begin
                $display("[SCOREBOARD_ERROR] r21_delay_between_transfers_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            //random delay but make sure it is non-zero because R21 is about DELAY > 0
            random_delay = $urandom_range(1, 8);

            $display("[INFO] r21_delay_between_transfers_test: iter=%0d %s delay=0x%02h", i, t.sprint(), random_delay);

            //calling our helper
            check_delay_between_two_transfers(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .delay_val  (random_delay),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data_1  (t.tx_data),
                .tx_data_2  (~t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r21_delay_between_transfers_test");
        else
            $display("[TEST_FAILED] r21_delay_between_transfers_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R21_DELAY_BETWEEN_TRANSFERS_TEST_SV