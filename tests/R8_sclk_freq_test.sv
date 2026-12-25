`ifndef R8_SCLK_FREQ_TEST_SV
`define R8_SCLK_FREQ_TEST_SV

//this test checks the SCLK frequency >> R8
//SCLK frequency must be equal to PCLK / (2 x (DIV+1))
//this means every SCLK half period must take exactly DIV+1 PCLK cycles
//we measure the number of PCLK cycles between consecutive SCLK toggles during an active transfer
//we use one 8-bit transfer only to keep the test fast
//for very large DIV values like 65535 we still wait for the transfer to finish to avoid changing config while BUSY=1
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r8_sclk_freq_test;

    //helper task that waits for SCLK toggles and checks the half-period in PCLK cycles
    static task check_sclk_half_period(
        spi_scoreboard  sb,
        ref bit             monitor_done,
        input bit [15:0]    clk_div,        // clk_div value
        input int           half_cycles_num // number of SCLK half cycles to measure
    );

        bit sclk_prev;
        int expected_half_cycles;
        int measured_half_cycles;
        int checked_count;
        int timeout_count;
        int first_edge_timeout;

        expected_half_cycles = clk_div;
        expected_half_cycles = expected_half_cycles + 1;

        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait for the first real SCLK edge so we start measuring from a real transfer edge
        //the caller waits a few PCLK cycles after writing CTRL before starting the monitor
        //this avoids counting the CPOL idle settling edge as if it was a transfer edge
        sclk_prev = tb_top.spi.sclk;
        timeout_count = 0;
        first_edge_timeout = expected_half_cycles + 200;

        while(timeout_count < first_edge_timeout) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk !== sclk_prev) begin
                sclk_prev = tb_top.spi.sclk;
                break;
            end
        end

        //explicit check >> the first SCLK edge must happen
        if(timeout_count >= first_edge_timeout) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: TIMEOUT waiting for first SCLK edge with clk_div=%0d", clk_div);
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now measure the next SCLK half periods
        //measured_half_cycles is the number of PCLK posedges between two consecutive SCLK changes
        checked_count = 0;

        while(checked_count < half_cycles_num) begin

            measured_half_cycles = 0;
            timeout_count = 0;

            while(timeout_count < (expected_half_cycles + 200)) begin
                @(posedge tb_top.PCLK);
                #1;
                timeout_count++;
                measured_half_cycles++;

                if(tb_top.spi.sclk !== sclk_prev) begin
                    sclk_prev = tb_top.spi.sclk;
                    break;
                end
            end

            //explicit check >> next SCLK edge must happen
            if(timeout_count >= (expected_half_cycles + 200)) begin
                $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: TIMEOUT waiting for SCLK edge number %0d with clk_div=%0d", checked_count + 1, clk_div);
                sb.error_count = sb.error_count + 1;
                monitor_done = 1'b1;
                return;
            end

            //explicit check >> SCLK half period must be DIV+1 PCLK cycles
            if(measured_half_cycles != expected_half_cycles) begin
                $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: SCLK half-period mismatch. clk_div=%0d Expected=%0d PCLK cycles, Observed=%0d",
                         clk_div, expected_half_cycles, measured_half_cycles);
                sb.error_count = sb.error_count + 1;
            end

            checked_count++;

        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that configures one transfer and checks SCLK frequency
    static task check_sclk_freq(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data      // data used to start the transfer
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;
        bit        monitor_done;
        bit [31:0] miso_word;
        int        measure_wait_cycles;
        int        timeout_count;
        int        timeout_polls;

        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4]; // R20 equation

        //normal non-loopback transfer >> the simple SPI slave BFM drives ones on MISO
        //we mirror this in the golden model only to keep it synchronized
        miso_word = 32'h0000_00FF;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to return to the idle state after disabling EN
        repeat(3) @(posedge tb_top.PCLK);
        #1;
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

        //readback clk_div and check it before measuring SCLK
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because this test only checks the SCLK frequency inside one transfer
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
        //we check the direct equation here instead of gm.SS_n because R8 is not the SS_n owner
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width=00, loopback=0, lsb_first, mode, MSTR=1, EN=1
        //loopback is disabled because R8 only checks SCLK frequency and not RX loopback behavior
        ctrl_val = {2'b00, 1'b0, lsb_first, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to see the new CTRL mode and settle SCLK to CPOL before the monitor starts
        //without this, the monitor can count the CPOL idle-settle edge as a real transfer edge in CPOL=1 modes
        repeat(3) @(posedge tb_top.PCLK);
        #1;

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(2'b00), 
            .clk_div(clk_div), 
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        //Setting up MISO for the golden model
        gm.set_miso_word(miso_word);

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the SCLK frequency monitor before pushing TX data
        //the monitor will measure consecutive SCLK half-periods during the transfer
        monitor_done = 1'b0;
        fork
            check_sclk_half_period(
                sb,
                monitor_done,
                .clk_div(clk_div),
                .half_cycles_num(4)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> this starts the transfer and SCLK should begin toggling
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the monitor finishes measuring the required half cycles
        measure_wait_cycles = clk_div;
        measure_wait_cycles = ((measure_wait_cycles + 1) * 8) + 200;
        timeout_count = 0;

        while(monitor_done == 1'b0 && timeout_count < measure_wait_cycles) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //check >> monitor must finish before timeout
        if(timeout_count >= measure_wait_cycles) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: TIMEOUT waiting for SCLK frequency monitor to finish. clk_div=%0d", clk_div);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the transfer is fully done and check the final status
        timeout_polls = clk_div;
        timeout_polls = ((timeout_polls + 1) * 20) + 5000;
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count, timeout_polls);

        //reading STATUS after the transfer >> TX_EMPTY must be 1 and BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));

        //check >> BUSY must be 0 after wait_transfer_done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: BUSY should be 0 after transfer done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //check >> TX_EMPTY must be 1 after the transfer
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: TX_EMPTY should be 1 after transfer done but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //check >> RX_EMPTY must be 0 because one word was received
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: RX_EMPTY should be 0 after transfer done but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the received word, RX_EMPTY must return to 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));

        //check >> RX_EMPTY must be 1 after popping the RX word
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: RX_EMPTY should be 1 after popping RX_DATA but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample config coverage after transfer completion
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(2'b00), 
            .clk_div(clk_div), 
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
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

        repeat(3) @(posedge tb_top.PCLK);
        #1;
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

        //printing a massage that indicates that this is test R8
        $display("[INFO] r8_sclk_freq_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking important CLK_DIV corner cases

        $display("[INFO] r8_sclk_freq_test: directed test_1 >> clk_div=0 fastest SCLK");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0000),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00A5)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_2 >> clk_div=1");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'h0000_005A)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_3 >> clk_div=2");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'h0002),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data    (32'h0000_003C)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_4 >> clk_div=3");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b11),
            .lsb_first  (1'b1),
            .clk_div    (16'h0003),
            .ss_ctrl_val(8'b0000_1000),
            .tx_data    (32'h0000_00C3)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_5 >> clk_div=255");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h00FF),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00F0)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_6 >> clk_div=1024");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0400),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'h0000_000F)
        );

        $display("[INFO] r8_sclk_freq_test: directed test_7 >> clk_div=65535 max divider");
        check_sclk_freq(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'hFFFF),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data    (32'h0000_00AA)
        );


        //part 2 randomization >> 10 iterations to cover more random div values in the legal range
        $display("[INFO] r8_sclk_freq_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 10; i++) begin

            if (!t.randomize() with {
                // width is forced to 8-bit in this test to keep the SCLK measurement short
                width == 2'b00;
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                // loopback is disabled because R8 only checks SCLK frequency
                loopback == 1'b0;
                // random div values but capped to keep random regression fast
                clk_div inside {[0:255]};
            }) begin
                $display("[SCOREBOARD_ERROR] r8_sclk_freq_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r8_sclk_freq_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_sclk_freq(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data    (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r8_sclk_freq_test");
        else
            $display("[TEST_FAILED] r8_sclk_freq_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R8_SCLK_FREQ_TEST_SV
