`ifndef R4_SCLK_IDLE_POLARITY_TEST_SV
`define R4_SCLK_IDLE_POLARITY_TEST_SV

//this test checks the SCLK idle polarity >> R4
//for each SPI mode, SCLK idle polarity must match CPOL
//CPOL is mode[1]
//SCLK must be equal to CPOL before transfers
//SCLK must return to CPOL between consecutive transfers
//SCLK must stay at CPOL after transfers are done
//we run two transfers with an idle gap between them so we can check the SCLK idle level between the transfers
//we don't use loopback or CLK_DIV=0 here because R19 and R24 have their own tests
//we will have 2 parts >> part 1 : directed corner cases covering all 4 modes, part 2 : randomizing

//creating a class for the test
class r4_sclk_idle_polarity_test;

    //helper task that monitors the idle gap between two transfers and checks SCLK = CPOL
    static task check_sclk_idle_between_transfers(
        spi_scoreboard  sb,
        ref bit             monitor_done,
        input bit [1:0]     mode,       // SPI mode >> CPOL = mode[1]
        input bit [1:0]     width,      // transfer width
        input bit [15:0]    clk_div,    // clk_div value
        input bit [7:0]     delay_val   // number of PCLK cycles to keep checking the idle gap
    );

        bit        cpol;
        bit        prev_sclk;
        int        width_bits;
        int        edge_count;
        int        idle_count;
        int        timeout_count;

        cpol = mode[1];

        if(width == 2'b00)
            width_bits = 8;
        else if(width == 2'b01)
            width_bits = 16;
        else
            width_bits = 32;

        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait for the first SCLK edge so we know that the first transfer really started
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

        //explicit check >> first SCLK edge must happen
        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: TIMEOUT waiting for first SCLK edge");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //count the remaining SCLK edges of the first transfer
        //each bit has 2 SCLK half-cycles so one transfer has width_bits*2 SCLK edges
        timeout_count = 0;

        while(edge_count < (width_bits * 2) && timeout_count < 50000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            if(tb_top.spi.sclk !== prev_sclk) begin
                edge_count++;
                prev_sclk = tb_top.spi.sclk;
            end
        end

        //explicit check >> first transfer edges must complete
        if(timeout_count >= 50000) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: TIMEOUT while counting first transfer SCLK edges");
            sb.error_count = sb.error_count + 1;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after the first transfer is done, give the core one small chance to settle back to the idle state
        //then SCLK must stay at CPOL during the manual idle time before we push the second word
        repeat(2) @(posedge tb_top.PCLK);
        #1;

        idle_count = 0;

        repeat(delay_val) begin
            @(posedge tb_top.PCLK);
            #1;

            if(tb_top.spi.sclk !== cpol) begin
                $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: SCLK did not stay idle between transfers for mode=%0d. Expected CPOL=%b Observed=%b",
                         mode, cpol, tb_top.spi.sclk);
                sb.error_count = sb.error_count + 1;
            end
            else begin
                idle_count++;
            end
        end

        //explicit check >> we must see some idle time because delay_val > 0
        if(idle_count == 0) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: SCLK did not stay idle between transfers for mode=%0d", mode);
            sb.error_count = sb.error_count + 1;
        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that runs two transfers and checks SCLK idle before, between, and after transfers
    static task check_sclk_idle_polarity(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     delay_val,   // manual idle time between transfers
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data_1,   // first transfer data
        input bit [31:0]    tx_data_2    // second transfer data
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit        cpol;
        bit        monitor_done;
        bit [3:0]  expected_ss_n;
        int        timeout_count;

        cpol = mode[1];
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
        //cleaning INT_STAT before starting this transfer sequence
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing in the clk_div reg
        //we don't use CLK_DIV=0 in this test because R24 has its own test
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div}); 
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //we keep the DELAY register = 0 here because R21 has its own test
        //the delay_val input is used only as a manual idle checking time between the two transfers
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> ss_en must be non-zero and ss_val must be 0 so a slave is selected and the transfers can start
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we do not compare with gm.SS_n here because R20 equation is the direct expected behavior
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=0, lsb_first, mode, MSTR=1, EN=1
        //loopback is disabled here because R19 has its own test and R4 only checks SCLK idle polarity
        ctrl_val = {width, 1'b0, lsb_first, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core enough time to see the new CTRL mode and return SCLK to CPOL while idle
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
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //before any transfer starts, SCLK must be at the CPOL idle level
        if(tb_top.spi.sclk !== cpol) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: SCLK idle before transfer is wrong for mode=%0d. Expected CPOL=%b Observed=%b", mode, cpol, tb_top.spi.sclk);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the SCLK idle monitor before pushing TX data
        //the monitor will check the idle polarity after the first transfer and before the second transfer
        monitor_done = 1'b0;
        fork
            check_sclk_idle_between_transfers(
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
        //pushing the first word only, then we wait for the idle monitor before pushing the second word
        //we use the provided data but it is forced to 0 in this R4 test calls to avoid MOSI stability noise
        gm.set_miso_word(32'h0000_0000); // non-loopback transfer >> golden model expects an external MISO word
        tb_top.u_apb_bfm.tx_data_reg(tx_data_1);
        gm.apb_write(8'h08, tx_data_1);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the monitor finishes checking the idle gap after the first transfer
        timeout_count = 0;
        while(monitor_done == 1'b0 && timeout_count < 60000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor must finish before timeout
        if(timeout_count >= 60000) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: TIMEOUT waiting for SCLK idle monitor to finish");
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now pushing the second word after we already checked the idle gap between the transfers
        gm.set_miso_word(32'h0000_0000); // non-loopback transfer >> golden model expects an external MISO word
        tb_top.u_apb_bfm.tx_data_reg(tx_data_2);
        gm.apb_write(8'h08, tx_data_2);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until both transfers are done and TX FIFO is empty
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after the transfers are done, SCLK must return to the CPOL idle level
        repeat(2) @(posedge tb_top.PCLK);
        #1;

        if(tb_top.spi.sclk !== cpol) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: SCLK idle after transfers is wrong for mode=%0d. Expected CPOL=%b Observed=%b", mode, cpol, tb_top.spi.sclk);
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
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: BUSY should be 0 after both transfers but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after both transfers are done
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: TX_EMPTY should be 1 after both transfers but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because two words were received
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: RX_EMPTY should be 0 after two transfers but observed=%b", rd[4]);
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
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //read the first received word to pop it from RX FIFO
        //we do not check the data value here because this test is only concerned with SCLK idle polarity
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));

        //RX_DATA reg its address is 0x0C
        //read the second received word to pop it from RX FIFO
        //we do not check the data value here because this test is only concerned with SCLK idle polarity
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
            $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: RX_EMPTY should be 1 after popping both RX words but observed=%b", rd[4]);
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
        bit [7:0] random_delay;

        //printing a massage that indicates that this is test R4
        $display("[INFO] r4_sclk_idle_polarity_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests covering all 4 SPI modes

        $display("[INFO] r4_sclk_idle_polarity_test: directed test_1 >> mode 0 CPOL=0");
        check_sclk_idle_polarity(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .delay_val  (8'h04),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data_1  (32'h0000_0000),
            .tx_data_2  (32'h0000_0000)
        );

        $display("[INFO] r4_sclk_idle_polarity_test: directed test_2 >> mode 1 CPOL=0");
        check_sclk_idle_polarity(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b00),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .delay_val  (8'h04),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data_1  (32'h0000_0000),
            .tx_data_2  (32'h0000_0000)
        );

        $display("[INFO] r4_sclk_idle_polarity_test: directed test_3 >> mode 2 CPOL=1");
        check_sclk_idle_polarity(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b01),
            .lsb_first  (1'b0),
            .clk_div    (16'h0002),
            .delay_val  (8'h04),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data_1  (32'h0000_0000),
            .tx_data_2  (32'h0000_0000)
        );

        $display("[INFO] r4_sclk_idle_polarity_test: directed test_4 >> mode 3 CPOL=1");
        check_sclk_idle_polarity(
            gm,
            sb,
            cov,
            .mode       (2'b11),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0002),
            .delay_val  (8'h04),
            .ss_ctrl_val(8'b0000_1000),
            .tx_data_1  (32'h0000_0000),
            .tx_data_2  (32'h0000_0000)
        );


        //part 2 randomization >> 8 iterations to cover more random modes, widths and delays
        $display("[INFO] r4_sclk_idle_polarity_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 8; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // keep width small most of the time to keep this timing test fast
                width inside {2'b00, 2'b01};
                // ss_en must be non-zero because we need the transfers to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b0;
                // make the clk_div reasonable to keep simulation fast and avoid DIV=0 which is tested in R24
                clk_div inside {[1:3]};
            }) begin
                $display("[SCOREBOARD_ERROR] r4_sclk_idle_polarity_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            //random delay but make sure it is non-zero because we need an idle gap between transfers
            random_delay = $urandom_range(3, 6);

            $display("[INFO] r4_sclk_idle_polarity_test: iter=%0d %s delay=0x%02h", i, t.sprint(), random_delay);

            //calling our helper
            check_sclk_idle_polarity(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .delay_val  (random_delay),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data_1  (32'h0000_0000),
                .tx_data_2  (32'h0000_0000)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r4_sclk_idle_polarity_test");
        else
            $display("[TEST_FAILED] r4_sclk_idle_polarity_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R4_SCLK_IDLE_POLARITY_TEST_SV