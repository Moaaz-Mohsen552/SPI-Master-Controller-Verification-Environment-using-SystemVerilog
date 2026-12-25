`ifndef R24_CLK_DIV_ZERO_TEST_SV
`define R24_CLK_DIV_ZERO_TEST_SV

//this test checks the CLK_DIV zero behavior >> R24
//CLK_DIV=0 must give SCLK = PCLK/2
//this means SCLK must toggle every 1 PCLK cycle
//DIV=0 must not be treated as divide-by-zero and the transfer must finish normally
//we measure consecutive SCLK half-periods and make sure each one is exactly 1 PCLK cycle
//we also check that the transfer completes, RX_DATA is received in loopback mode, and BUSY returns to 0
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r24_clk_div_zero_test;

    //helper task that checks SCLK toggles every 1 PCLK cycle when CLK_DIV=0
    static task check_div_zero_sclk_toggle(
        spi_scoreboard  sb,
        ref bit             monitor_start,  // this bit becomes 1 only after TX_DATA write so we don't count the CPOL setup edge
        ref bit             monitor_done,   // this bit becomes 1 when the monitor finishes
        input int           half_cycles_num // number of SCLK half cycles to measure
    );

        bit sclk_prev;
        int measured_half_cycles;
        int checked_count;
        int timeout_count;

        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until TX_DATA is pushed
        //this is very important because in CPOL=1 modes, SCLK may change from 0 to CPOL before the real transfer starts
        //that edge is only the idle polarity setup edge and must not be counted as a real CLK_DIV=0 transfer edge
        while(monitor_start == 1'b0) begin
            @(posedge tb_top.PCLK);
            #1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait for the first real SCLK edge after TX_DATA write so we know that the transfer really started
        sclk_prev = tb_top.spi.sclk;
        timeout_count = 0;

        while(timeout_count < 20) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk !== sclk_prev) begin
                sclk_prev = tb_top.spi.sclk;
                break;
            end
        end

        //explicit check >> SCLK must start toggling and must not hang when CLK_DIV=0
        if(timeout_count >= 20) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: TIMEOUT waiting for first SCLK edge when CLK_DIV=0");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now measure the next SCLK half periods
        //when CLK_DIV=0, every active half-period must be exactly 1 PCLK cycle
        //we already ignored the pre-transfer CPOL setup edge above, so all measured edges here belong to the active transfer
        checked_count = 0;

        while(checked_count < half_cycles_num) begin

            measured_half_cycles = 0;
            timeout_count = 0;

            while(timeout_count < 20) begin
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
            if(timeout_count >= 20) begin
                $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: TIMEOUT waiting for SCLK edge number %0d when CLK_DIV=0", checked_count + 1);
                sb.error_count = sb.error_count + 1;
                monitor_done = 1'b1;
                return;
            end

            //explicit check >> half-period must be 1 PCLK cycle because DIV+1 = 1
            if(measured_half_cycles != 1) begin
                $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: CLK_DIV=0 half-period mismatch. Expected=1 PCLK cycle, Observed=%0d",
                         measured_half_cycles);
                sb.error_count = sb.error_count + 1;
            end

            checked_count++;

        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask
    //helper task that configures CLK_DIV=0 and checks that SCLK = PCLK/2
    static task check_clk_div_zero_transfer(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data      // data used for the loopback transfer
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit        monitor_start;
        bit        monitor_done;
        bit [3:0]  expected_ss_n;
        int        monitor_timeout;
        int        half_cycles_to_check;

        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4]; // R20 equation

        //check a bounded number of active half cycles.
        //we do not need to check the whole 32-bit transfer here because the purpose is to prove
        //DIV=0 is not divide-by-zero and active SCLK half-periods are 1 PCLK.
        //keeping it bounded also avoids sampling transfer boundary cycles as active frequency cycles.
        if(width == 2'b00)
            half_cycles_to_check = 8;
        else if(width == 2'b01)
            half_cycles_to_check = 12;
        else
            half_cycles_to_check = 16;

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
        //writing 0 to check that DIV=0 means divide by 2 and not divide by zero
        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0000); 
        gm.apb_write(8'h10, 32'h0000_0000); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        //readback clk_div and check that it is really 0 before measuring SCLK
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);

        //explicit check >> CLK_DIV must readback 0
        if(rd[15:0] !== 16'h0000) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: CLK_DIV should readback 0 but observed=0x%04h", rd[15:0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because this test only checks div zero frequency inside one transfer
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
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: SS_n equation mismatch. Expected=%b Observed=%b",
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
            .clk_div(16'h0000), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the SCLK monitor before pushing TX data
        //the monitor will check that SCLK toggles every 1 PCLK cycle
        //monitor_start stays 0 until after TX_DATA write so the monitor does not count CPOL setup edges
        monitor_start = 1'b0;
        monitor_done  = 1'b0;

        fork
            check_div_zero_sclk_toggle(
                .sb(sb),
                .monitor_start(monitor_start),
                .monitor_done(monitor_done),
                .half_cycles_num(half_cycles_to_check)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> this starts the transfer and SCLK should begin toggling at PCLK/2
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        //now allow the SCLK monitor to start looking for the first real transfer edge
        monitor_start = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the SCLK monitor finishes checking enough half cycles
        monitor_timeout = 0;

        while(monitor_done == 1'b0 && monitor_timeout < 200) begin
            @(posedge tb_top.PCLK);
            monitor_timeout++;
        end

        //explicit check >> monitor must finish before the transfer gets stuck
        if(monitor_timeout >= 200) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: TIMEOUT waiting for CLK_DIV=0 SCLK monitor to finish");
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        //wait until the transfer is fully done
        //if DIV=0 is treated as divide-by-zero, this wait will timeout and increment the error counter
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count, 200);

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after the transfer >> TX_EMPTY must be 1 and BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> BUSY must be 0 after wait_transfer_done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: BUSY should be 0 after CLK_DIV=0 transfer but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after the transfer
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: TX_EMPTY should be 1 after CLK_DIV=0 transfer but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because loopback received one word
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: RX_EMPTY should be 0 after CLK_DIV=0 loopback transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop the loopback data to make sure the transfer really completed correctly
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd); 
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the loopback word, RX_EMPTY must return to 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping the received word
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: RX_EMPTY should be 1 after popping RX_DATA but observed=%b", rd[4]);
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

        //printing a massage that indicates that this is test R24
        $display("[INFO] r24_clk_div_zero_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking CLK_DIV=0 with different modes and widths

        $display("[INFO] r24_clk_div_zero_test: directed test_1 >> mode 0 width 8 CLK_DIV=0");
        check_clk_div_zero_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00A5)
        );

        $display("[INFO] r24_clk_div_zero_test: directed test_2 >> mode 1 width 16 CLK_DIV=0");
        check_clk_div_zero_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'h0000_BEEF)
        );

        $display("[INFO] r24_clk_div_zero_test: directed test_3 >> mode 2 width 32 CLK_DIV=0");
        check_clk_div_zero_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),
            .lsb_first  (1'b0),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data    (32'hCAFE_BABE)
        );

        $display("[INFO] r24_clk_div_zero_test: directed test_4 >> mode 3 width 8 CLK_DIV=0");
        check_clk_div_zero_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b11),
            .width      (2'b00),
            .lsb_first  (1'b1),
            .ss_ctrl_val(8'b0000_1000),
            .tx_data    (32'h0000_005A)
        );


        //part 2 randomization >> 12 iterations to cover more random modes, widths and bit ordering with CLK_DIV forced to 0
        $display("[INFO] r24_clk_div_zero_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 12; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // force clk_div to 0 because this test is specifically checking DIV=0
                clk_div == 16'h0000;
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b1;
            }) begin
                $display("[SCOREBOARD_ERROR] r24_clk_div_zero_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r24_clk_div_zero_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_clk_div_zero_transfer(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data    (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r24_clk_div_zero_test");
        else
            $display("[TEST_FAILED] r24_clk_div_zero_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R24_CLK_DIV_ZERO_TEST_SV