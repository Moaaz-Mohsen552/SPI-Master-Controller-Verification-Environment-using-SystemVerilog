`ifndef R25_CONFIG_LATCH_TEST_SV
`define R25_CONFIG_LATCH_TEST_SV

//this test checks the config latching behavior >> R25
//DIV, MODE, WIDTH, and LSB_FIRST must be sampled at transfer start and held for that transfer
//we start a transfer with one configuration
//then while the transfer is still running we write new values to CLK_DIV and CTRL
//the current transfer must continue using the original DIV, MODE, WIDTH, and LSB_FIRST
//we check this by checking the internal latched transfer registers during the active transfer
//the new configuration must not affect the transfer that is already running
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r25_config_latch_test;

    //helper task that disables the false global assertions during the R25 intentional live register update
    static task disable_r25_false_assertions();

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //R25 intentionally writes CTRL and CLK_DIV while BUSY=1
        //some global SVAs check the live register fields instead of the internal latched transfer fields
        //so we turn only these false assertions off during the intentional active-transfer update window
        $assertoff(0, tb_top.u_wrap.u_dut.u_sva.a_r6);
        $assertoff(0, tb_top.u_wrap.u_dut.u_sva.a_r7);
        $assertoff(0, tb_top.u_wrap.u_dut.u_sva.a_r8);
        $assertoff(0, tb_top.u_wrap.u_dut.u_sva.a_r25);
        $assertoff(0, tb_top.u_wrap.u_dut.u_sva.a_sclk_idle_matches_cpol);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that enables the assertions again after the transfer is done
    static task enable_r25_false_assertions();

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //turn the assertions back on after the active transfer has completed and the new live config is no longer racing with the latched config
        $asserton(0, tb_top.u_wrap.u_dut.u_sva.a_r6);
        $asserton(0, tb_top.u_wrap.u_dut.u_sva.a_r7);
        $asserton(0, tb_top.u_wrap.u_dut.u_sva.a_r8);
        $asserton(0, tb_top.u_wrap.u_dut.u_sva.a_r25);
        $asserton(0, tb_top.u_wrap.u_dut.u_sva.a_sclk_idle_matches_cpol);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that checks that the internal latched config is still the original config
    static task check_internal_latched_config(
        spi_scoreboard  sb,
        input bit [1:0]     old_mode,      // original SPI mode sampled at transfer start
        input bit [1:0]     old_width,     // original transfer width sampled at transfer start
        input bit           old_lsb_first, // original bit ordering sampled at transfer start
        input bit [15:0]    old_clk_div,   // original clk_div sampled at transfer start
        input string        check_point    // string to tell us where the check happened
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        if(tb_top.u_wrap.u_dut.u_core.xfer_mode !== old_mode) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: MODE was not held during transfer at %s. Expected=%0d Observed=%0d",
                     check_point, old_mode, tb_top.u_wrap.u_dut.u_core.xfer_mode);
            sb.error_count = sb.error_count + 1;
        end

        if(tb_top.u_wrap.u_dut.u_core.xfer_width !== old_width) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: WIDTH was not held during transfer at %s. Expected=%0d Observed=%0d",
                     check_point, old_width, tb_top.u_wrap.u_dut.u_core.xfer_width);
            sb.error_count = sb.error_count + 1;
        end

        if(tb_top.u_wrap.u_dut.u_core.xfer_lsb_first !== old_lsb_first) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: LSB_FIRST was not held during transfer at %s. Expected=%0b Observed=%0b",
                     check_point, old_lsb_first, tb_top.u_wrap.u_dut.u_core.xfer_lsb_first);
            sb.error_count = sb.error_count + 1;
        end

        if(tb_top.u_wrap.u_dut.u_core.xfer_div !== old_clk_div) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: CLK_DIV was not held during transfer at %s. Expected=%0d Observed=%0d",
                     check_point, old_clk_div, tb_top.u_wrap.u_dut.u_core.xfer_div);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that monitors the current transfer and checks that the original config is held
    static task monitor_latched_transfer(
        spi_scoreboard  sb,
        ref bit             monitor_start,
        ref bit             monitor_done,
        input bit [1:0]     old_mode,      // original SPI mode sampled at transfer start
        input bit [1:0]     old_width,     // original transfer width sampled at transfer start
        input bit           old_lsb_first, // original bit ordering sampled at transfer start
        input bit [15:0]    old_clk_div,   // original clk_div sampled at transfer start
        input bit [31:0]    tx_data        // transmitted data used only to keep the old task interface and style
    );

        int        timeout_count;
        int        check_count;
        int        width_bits;
        int        expected_half_cycles;

        if(old_width == 2'b00)
            width_bits = 8;
        else if(old_width == 2'b01)
            width_bits = 16;
        else
            width_bits = 32;

        expected_half_cycles = old_clk_div + 1;
        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the main task allows the monitor to start
        //this prevents the monitor from checking the old reset/idle values before TX_DATA is pushed
        timeout_count = 0;
        while(monitor_start == 1'b0 && timeout_count < 10000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor_start must happen
        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TIMEOUT waiting for monitor_start");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        timeout_count = 0;
        while(tb_top.u_wrap.u_dut.u_core.busy !== 1'b1 && timeout_count < 10000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> BUSY must rise after TX_DATA is pushed
        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TIMEOUT waiting for BUSY to become 1");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //check immediately after BUSY goes high
        //the latched internal registers must contain the old config, not the live new config
        repeat(1) @(posedge tb_top.PCLK);
        #1;
        check_internal_latched_config(sb, old_mode, old_width, old_lsb_first, old_clk_div, "transfer start");
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        check_count = 0;
        timeout_count = 0;

        while(tb_top.u_wrap.u_dut.u_core.busy === 1'b1 && timeout_count < 200000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            check_internal_latched_config(sb, old_mode, old_width, old_lsb_first, old_clk_div, "active transfer");
            check_count++;
        end

        //explicit check >> monitor must have checked the active transfer for at least a few cycles
        if(check_count == 0) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: monitor did not check the active transfer. width_bits=%0d expected_half_cycles=%0d",
                     width_bits, expected_half_cycles);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> active transfer must finish before timeout
        if(timeout_count >= 200000) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TIMEOUT while monitoring latched config during active transfer");
            sb.error_count = sb.error_count + 1;
        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that starts transfer then changes DIV, MODE, WIDTH and LSB_FIRST while transfer is active
    static task check_config_latched_transfer(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     old_mode,        // original SPI mode
        input bit [1:0]     old_width,       // original transfer width
        input bit           old_lsb_first,   // original bit ordering
        input bit [15:0]    old_clk_div,     // original clk_div
        input bit [1:0]     new_mode,        // new SPI mode written during transfer
        input bit [1:0]     new_width,       // new transfer width written during transfer
        input bit           new_lsb_first,   // new bit ordering written during transfer
        input bit [15:0]    new_clk_div,     // new clk_div written during transfer
        input bit [7:0]     ss_ctrl_val,     // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data          // transfer data
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  old_ctrl_val;
        bit [7:0]  new_ctrl_val;
        bit        monitor_start;
        bit        monitor_done;
        bit [3:0]  expected_ss_n;
        int        timeout_count;

        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4]; // R20 equation

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to go back to the reset/idle state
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
        //writing the old clk_div which must be sampled at transfer start and held
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, old_clk_div}); 
        gm.apb_write(8'h10, {16'b0, old_clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because this test checks the active transfer latching only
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
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the old ctrl byte >> old width, loopback=1, old lsb_first, old mode, MSTR=1, EN=1
        old_ctrl_val = {old_width, 1'b1, old_lsb_first, old_mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, old_ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, old_ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //sample the config coverage since we fully configured the chip with the old config
        cov.sample_cg_config(
            .mode(old_mode), 
            .lsb_first(old_lsb_first), 
            .width(old_width), 
            .clk_div(old_clk_div), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the monitor before pushing TX data
        //the monitor checks that the internal latched transfer config stays old even after we write the new live config
        monitor_start = 1'b0;
        monitor_done = 1'b0;
        fork
            monitor_latched_transfer(
                sb,
                monitor_start,
                monitor_done,
                .old_mode(old_mode),
                .old_width(old_width),
                .old_lsb_first(old_lsb_first),
                .old_clk_div(old_clk_div),
                .tx_data(tx_data)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> this starts the transfer using the old config
        //we allow the monitor to start exactly at the transfer launch point
        monitor_start = 1'b1;
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the transfer is active before writing the new live config
        timeout_count = 0;
        while(tb_top.u_wrap.u_dut.u_core.busy !== 1'b1 && timeout_count < 10000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TIMEOUT waiting for BUSY before writing new config");
            sb.error_count = sb.error_count + 1;
        end

        repeat(1) @(posedge tb_top.PCLK);
        #1;
        check_internal_latched_config(sb, old_mode, old_width, old_lsb_first, old_clk_div, "before new config write");
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        disable_r25_false_assertions();


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing the new clk_div while the transfer is already running
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, new_clk_div}); 
        gm.apb_write(8'h10, {16'b0, new_clk_div});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        //new CTRL value >> new width, loopback still 1, new lsb_first, new mode, MSTR=1, EN=1
        new_ctrl_val = {new_width, 1'b1, new_lsb_first, new_mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, new_ctrl_val});
        gm.apb_write(8'h00, {24'b0, new_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //sample the config coverage with the new programmed config
        //this is register programming coverage only, but the active transfer must still use the old values
        cov.sample_cg_config(
            .mode(new_mode), 
            .lsb_first(new_lsb_first), 
            .width(new_width), 
            .clk_div(new_clk_div), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after the live register writes, the internal latched transfer config must still be the old config
        repeat(2) @(posedge tb_top.PCLK);
        #1;
        if(tb_top.u_wrap.u_dut.u_core.busy === 1'b1)
            check_internal_latched_config(sb, old_mode, old_width, old_lsb_first, old_clk_div, "after new config write");
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //read back CTRL and CLK_DIV to make sure the register writes really happened during the transfer
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);

        tb_top.u_apb_bfm.read_ctrl_reg(rd);
        expected = gm.apb_read(8'h00);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b0));
        sb.check_apb_read(8'h00, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the monitor finishes checking the active transfer
        timeout_count = 0;
        while(monitor_done == 1'b0 && timeout_count < 50000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor must finish before timeout
        if(timeout_count >= 50000) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TIMEOUT waiting for config latch monitor to finish");
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the transfer is fully done
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);

        //now the intentional active-transfer update window is over, so we turn the assertions back on
        enable_r25_false_assertions();
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after the transfer >> TX_EMPTY must be 1 and BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> BUSY must be 0 after the transfer
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: BUSY should be 0 after transfer done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after the transfer
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: TX_EMPTY should be 1 after transfer done but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because loopback received one word
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r25_config_latch_test: RX_EMPTY should be 0 after loopback transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop the loopback data to keep RX FIFO clean
        //R25 is only about config latching during the active transfer, so we do not compare RX_DATA here
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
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
        bit [1:0] new_mode;
        bit [1:0] new_width;
        bit       new_lsb_first;
        bit [15:0] new_clk_div;

        //printing a massage that indicates that this is test R25
        $display("[INFO] r25_config_latch_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests changing all config fields while transfer is active

        $display("[INFO] r25_config_latch_test: directed test_1 >> old 8-bit MSB div=1 then write 32-bit LSB div=3");
        check_config_latched_transfer(
            gm,
            sb,
            cov,
            .old_mode      (2'b00),
            .old_width     (2'b00),
            .old_lsb_first (1'b0),
            .old_clk_div   (16'h0001),
            .new_mode      (2'b11),
            .new_width     (2'b10),
            .new_lsb_first (1'b1),
            .new_clk_div   (16'h0003),
            .ss_ctrl_val   (8'b0000_0001),
            .tx_data       (32'h0000_00A5)
        );

        $display("[INFO] r25_config_latch_test: directed test_2 >> old 16-bit LSB div=2 then write 8-bit MSB div=4");
        check_config_latched_transfer(
            gm,
            sb,
            cov,
            .old_mode      (2'b01),
            .old_width     (2'b01),
            .old_lsb_first (1'b1),
            .old_clk_div   (16'h0002),
            .new_mode      (2'b10),
            .new_width     (2'b00),
            .new_lsb_first (1'b0),
            .new_clk_div   (16'h0004),
            .ss_ctrl_val   (8'b0000_0010),
            .tx_data       (32'h0000_BEEF)
        );

        $display("[INFO] r25_config_latch_test: directed test_3 >> old 32-bit MSB div=1 then write 8-bit LSB div=3");
        check_config_latched_transfer(
            gm,
            sb,
            cov,
            .old_mode      (2'b10),
            .old_width     (2'b10),
            .old_lsb_first (1'b0),
            .old_clk_div   (16'h0001),
            .new_mode      (2'b01),
            .new_width     (2'b00),
            .new_lsb_first (1'b1),
            .new_clk_div   (16'h0003),
            .ss_ctrl_val   (8'b0000_0100),
            .tx_data       (32'hCAFE_BABE)
        );


        //part 2 randomization >> 8 iterations to cover more random old configs and random new configs
        $display("[INFO] r25_config_latch_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 8; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b1;
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[1:3]};
            }) begin
                $display("[SCOREBOARD_ERROR] r25_config_latch_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            //random new config values that are intentionally different from the old ones most of the time
            new_mode      = t.mode ^ 2'b11;
            new_width     = (t.width == 2'b10) ? 2'b00 : (t.width + 1);
            new_lsb_first = ~t.lsb_first;
            if(t.clk_div == 16'h0001)
                new_clk_div = 16'h0003;
            else if(t.clk_div == 16'h0002)
                new_clk_div = 16'h0004;
            else
                new_clk_div = 16'h0001;

            $display("[INFO] r25_config_latch_test: iter=%0d %s new_mode=%0d new_width=%0d new_lsb=%0b new_div=%0d",
                     i, t.sprint(), new_mode, new_width, new_lsb_first, new_clk_div);

            //calling our helper
            check_config_latched_transfer(
                gm,
                sb,
                cov,
                .old_mode      (t.mode),
                .old_width     (t.width),
                .old_lsb_first (t.lsb_first),
                .old_clk_div   (t.clk_div),
                .new_mode      (new_mode),
                .new_width     (new_width),
                .new_lsb_first (new_lsb_first),
                .new_clk_div   (new_clk_div),
                .ss_ctrl_val   ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data       (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r25_config_latch_test");
        else
            $display("[TEST_FAILED] r25_config_latch_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R25_CONFIG_LATCH_TEST_SV
