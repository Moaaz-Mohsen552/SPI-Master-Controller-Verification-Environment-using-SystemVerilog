`ifndef R12_RX_FIFO_DEPTH_TEST_SV
`define R12_RX_FIFO_DEPTH_TEST_SV

//this test checks the RX FIFO depth >> R12
//RX FIFO depth must be exactly 8 entries
//RX_FULL must stay 0 from entry 1 to entry 7
//RX_FULL must assert when the 8th received entry is pushed into the RX FIFO
//we use loopback mode so every TX word will come back into the RX FIFO without needing an external MISO pattern
//we do not read RX_DATA until all 8 transfers are completed so the RX FIFO entries stay pending
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r12_rx_fifo_depth_test;

    //helper task that receives exactly 8 entries into the RX FIFO and checks RX_FULL timing
    static task check_rx_fifo_depth(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    base_data    // base data used to generate the 8 pushed words
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;
        int        i;

        //expected SS_n from the R20 equation
        //SS_n[i] = !SS_EN[i] | SS_VAL[i]
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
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
        //writing zero delay so the test stays fast and every transfer finishes directly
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
        //we check the direct equation here instead of gm.SS_n because R12 is not the SS_n owner
        //R20 says SS_n[i] = !SS_EN[i] | SS_VAL[i], so selecting a slave means SS_n is not 4'hF
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: SS_n equation mismatch. Expected=%b Observed=%b",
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
        //first read STATUS before doing any transfer >> RX_EMPTY must be 1 and RX_FULL must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX FIFO is empty before starting the fill
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_EMPTY should be 1 before any transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX FIFO must not be full before starting the fill
        if(rd[3] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_FULL should be 0 before any transfer but observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now do exactly 8 loopback transfers
        //each completed transfer pushes one entry into the RX FIFO
        //RX_FULL must stay 0 for entries 1 to 7 and then assert on the 8th received entry
        for(i = 0; i < 8; i++) begin

            //TX_DATA reg its address is 0x08
            //pushing a known data word into the TX FIFO >> because loopback=1 the same word should be received
            tb_top.u_apb_bfm.tx_data_reg(base_data + i);
            gm.apb_write(8'h08, base_data + i);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

            //wait for this transfer to complete so the RX FIFO gets exactly one new entry
            tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);

            //reading STATUS after each transfer to check the RX FIFO flags
            tb_top.u_apb_bfm.status_reg(rd);
            expected = gm.apb_read(8'h04);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
            sb.check_status(expected, rd, .ignore_busy(1'b0));

            //sample config coverage with the current RX FIFO status
            cov.sample_cg_config(
                .mode(mode), 
                .lsb_first(lsb_first), 
                .width(width), 
                .clk_div(clk_div), 
                .loopback(1'b1), 
                .en(1'b1), 
                .ss_sel(ss_ctrl_val), 
                .tx_fifo_status(4'h0),
                .rx_fifo_status(i + 1),
                .delay(8'h00)
            );

            //RX_EMPTY must be 0 after the first transfer and until the FIFO is full
            if(rd[4] !== 1'b0) begin
                $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_EMPTY should be 0 after received entry number %0d but observed=%b", i + 1, rd[4]);
                sb.error_count = sb.error_count + 1;
            end

            //BUSY must be 0 after wait_transfer_done
            if(rd[0] !== 1'b0) begin
                $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: BUSY should be 0 after wait_transfer_done but observed=%b", rd[0]);
                sb.error_count = sb.error_count + 1;
            end

            //TX_EMPTY must be 1 after wait_transfer_done because we only push one word at a time
            if(rd[2] !== 1'b1) begin
                $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: TX_EMPTY should be 1 after transfer number %0d but observed=%b", i + 1, rd[2]);
                sb.error_count = sb.error_count + 1;
            end

            //for received entries 1 to 7 RX_FULL must still be 0
            if(i < 7) begin
                if(rd[3] !== 1'b0) begin
                    $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_FULL asserted early at received entry number %0d", i + 1);
                    sb.error_count = sb.error_count + 1;
                end
            end

            //on the 8th received entry RX_FULL must assert
            else begin
                if(rd[3] !== 1'b1) begin
                    $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_FULL did not assert on the 8th received entry, observed=%b", rd[3]);
                    sb.error_count = sb.error_count + 1;
                end
            end

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //final read STATUS after exactly 8 received entries >> RX FIFO must be full and not empty
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit final check >> RX_FULL must be 1 after exactly 8 received entries
        if(rd[3] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: final RX_FULL should be 1 after exactly 8 entries but observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit final check >> RX_EMPTY must be 0 after exactly 8 received entries
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: final RX_EMPTY should be 0 after exactly 8 entries but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit final check >> BUSY must be 0 after all transfers are done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: final BUSY should be 0 after all transfers are done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now pop the 8 RX entries and compare them with the golden model
        //this is an extra explicit check that the 8 received entries were really stored and not dropped
        for(i = 0; i < 8; i++) begin

            //RX_DATA reg its address is 0x0C
            //reading and checking the received loopback data
            tb_top.u_apb_bfm.rx_data_reg(rd);
            expected = gm.apb_read(8'h0C);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
            sb.check_apb_read(8'h0C, expected, rd);

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping all 8 entries RX_EMPTY must return to 1 and RX_FULL must return to 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping all entries
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_EMPTY should be 1 after popping all 8 entries but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_FULL must be 0 after popping all entries
        if(rd[3] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: RX_FULL should be 0 after popping all 8 entries but observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> EN=0 flushes the FIFO before the next directed/random iteration
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //deassert SS_CTRL before the next iteration
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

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

        //printing a massage that indicates that this is test R12
        $display("[INFO] r12_rx_fifo_depth_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests testing the exact 8 received entry boundary

        $display("[INFO] r12_rx_fifo_depth_test: directed test_1 >> 8-bit mode 0 fill RX FIFO to exactly 8 entries");
        check_rx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0000),
            .ss_ctrl_val(8'b0000_0001),
            .base_data  (32'h0000_00A0)
        );

        $display("[INFO] r12_rx_fifo_depth_test: directed test_2 >> 16-bit mode 1 fill RX FIFO to exactly 8 entries");
        check_rx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0002),
            .ss_ctrl_val(8'b0000_0010),
            .base_data  (32'h0000_B000)
        );

        $display("[INFO] r12_rx_fifo_depth_test: directed test_3 >> 32-bit mode 2 fill RX FIFO to exactly 8 entries");
        check_rx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'h0004),
            .ss_ctrl_val(8'b0000_0100),
            .base_data  (32'hCAFE_0000)
        );


        //part 2 randomization >> 10 iterations to cover more random modes and widths while checking the same FIFO boundary
        $display("[INFO] r12_rx_fifo_depth_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 10; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero to enable the transfer
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[0:7]};
            }) begin
                $display("[SCOREBOARD_ERROR] r12_rx_fifo_depth_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r12_rx_fifo_depth_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_rx_fifo_depth(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .base_data  (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r12_rx_fifo_depth_test");
        else
            $display("[TEST_FAILED] r12_rx_fifo_depth_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R12_RX_FIFO_DEPTH_TEST_SV