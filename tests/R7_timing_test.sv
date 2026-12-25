`ifndef R7_TIMING_TEST_SV
`define R7_TIMING_TEST_SV

//this test checks the exact duration of a transfer and the BUSY flag behavior >> R7
//a transfer must last exactly WIDTH SCLK cycles, and BUSY must equal 1 throughout
//we will start a transfer and immediately read STATUS to confirm BUSY=1
//then we will fork a concurrent monitor that physically counts the SCLK edges on the bus
//the expected behavior is exactly 8, 16, or 32 SCLK pulses, and then BUSY must return to 0
//this test is not responsible for checking RX data values, so RX_DATA is only popped to keep the RX FIFO clean
//we will have 2 parts >> part 1 : directed corner cases for all 3 widths, part 2 : randomizing

//creating a class for the test
class r7_timing_test;

    //helper task that configures a transfer, counts SCLK edges, and verifies BUSY
    static task check_transfer_timing(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // 00=8b, 01=16b, 10=32b
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data      // data to transmit
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [31:0] miso_word;
        bit [3:0]  expected_ss_n;
        int        expected_sclk_edges;
        int        actual_sclk_edges;

        //determine how many SCLK edges we expect based on the width
        if(width == 2'b00)      expected_sclk_edges = 8;
        else if(width == 2'b01) expected_sclk_edges = 16;
        else                    expected_sclk_edges = 32;

        //expected SS_n from the R20 equation
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        if(width == 2'b00)      miso_word = 32'h0000_00FF;
        else if(width == 2'b01) miso_word = 32'h0000_FFFF;
        else                    miso_word = 32'hFFFF_FFFF;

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
        //DELAY reg and its address is 0x20
        //writing zero delay because R7 checks the timing of only one transfer
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div}); 
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we check the direct equation here instead of gm.SS_n because R7 is not the SS_n owner
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r7_timing_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=0, lsb_first=0, mode, MSTR=1, EN=1
        ctrl_val = {width, 1'b0, 1'b0, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //make the SPI slave BFM observe the same transfer config as the DUT
        tb_top.bfm_mode      = mode;
        tb_top.bfm_lsb_first = 1'b0;
        tb_top.bfm_width     = width;

        //give the core enough time to see the new CTRL mode and return SCLK to CPOL while idle
        repeat(3) @(posedge tb_top.PCLK);
        #1;

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(1'b0), 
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

        gm.set_miso_word(miso_word);

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing tx_data into the TX FIFO >> this starts the transfer instantly
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Check 1: BUSY must be 1 immediately after the transfer begins
        tb_top.u_apb_bfm.status_reg(rd); 
        if(rd[0] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r7_timing_test: BUSY should be 1 immediately after pushing TX data, observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Check 2: Count the exact number of SCLK pulses while waiting for transfer done
        actual_sclk_edges = 0;

        fork
            begin
                // this thread physically monitors the SCLK line on the bus
                forever begin
                    @(posedge tb_top.spi.sclk);
                    actual_sclk_edges++;
                end
            end
            begin
                // this thread polls the APB until the transfer finishes
                tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
            end
        join_any
        disable fork; // instantly kill the edge counter once the transfer finishes

        // verify that the number of SCLK cycles exactly matches the WIDTH requirement
        if(actual_sclk_edges !== expected_sclk_edges) begin
            $display("[SCOREBOARD_ERROR] r7_timing_test: SCLK pulsed %0d times. Expected exactly %0d times (WIDTH=%0d)", actual_sclk_edges, expected_sclk_edges, expected_sclk_edges);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Check 3: BUSY must be 0 exactly after the transfer finishes
        tb_top.u_apb_bfm.status_reg(rd); 
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r7_timing_test: BUSY should be 0 after transfer completion, observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        repeat(5) @(posedge tb_top.PCLK);
        #1;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to clear any interrupt bits from transfer done or tx empty
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //deassert SS_CTRL before the next iteration so we always start from a clean state
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //EN=0 flushes TX and RX FIFOs before the next directed/random iteration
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

        //printing a massage that indicates that this is test R7
        $display("[INFO] r7_timing_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests to explicitly cover exactly 8, 16, and 32 bits

        //directed test_1 >> width=8 bits >> expect 8 SCLK edges
        $display("[INFO] r7_timing_test: directed test_1 >> width=8 bits");
        check_transfer_timing(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),         // 8 bits
            .clk_div    (16'h000A),      // large enough to catch BUSY=1 immediately
            .ss_ctrl_val(8'b0000_0001),  // ss_val=0000 ss_en=0001
            .tx_data    (32'h0000_00A5)  
        );

        //directed test_2 >> width=16 bits >> expect 16 SCLK edges
        $display("[INFO] r7_timing_test: directed test_2 >> width=16 bits");
        check_transfer_timing(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b01),         // 16 bits
            .clk_div    (16'h000A),
            .ss_ctrl_val(8'b0000_0010),  // ss_val=0000 ss_en=0010
            .tx_data    (32'h0000_BEEF)  
        );

        //directed test_3 >> width=32 bits >> expect 32 SCLK edges
        $display("[INFO] r7_timing_test: directed test_3 >> width=32 bits");
        check_transfer_timing(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),         // 32 bits
            .clk_div    (16'h000A),
            .ss_ctrl_val(8'b0000_0100),  // ss_val=0000 ss_en=0100
            .tx_data    (32'h1234_5678)  
        );


        //part 2 randomization >> 20 iterations to cover many other cases
        $display("[INFO] r7_timing_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 20; i++) begin

            if (!t.randomize() with {
                // ss_en must be non-zero to enable a transfer
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                clk_div inside {[4:15]};
            }) begin
                $display("[SCOREBOARD_ERROR] r7_timing_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r7_timing_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_transfer_timing(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .clk_div    (t.clk_div),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data    (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r7_timing_test");
        else
            $display("[TEST_FAILED] r7_timing_test errors=%0d", sb.get_error_count());        

    endtask

endclass

`endif //R7_TIMING_TEST_SV
