`ifndef R11_TX_FIFO_DEPTH_TEST_SV
`define R11_TX_FIFO_DEPTH_TEST_SV

//this test checks the TX FIFO depth >> R11
//TX FIFO depth must be exactly 8 entries
//TX_FULL must stay 0 from entry 1 to entry 7
//TX_FULL must assert when the 8th pending entry is pushed
//we keep SS_n deasserted by keeping SS_CTRL = 0 so no transfer starts and the TX FIFO entries stay pending
//we also check that BUSY stays 0 because no slave is selected
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r11_tx_fifo_depth_test;

    //helper task that fills the TX FIFO with exactly 8 entries and checks TX_FULL timing
    static task check_tx_fifo_depth(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,      // SPI mode
        input bit [1:0]     width,     // transfer width
        input bit           lsb_first, // bit ordering
        input bit [15:0]    clk_div,   // clk_div value
        input bit [31:0]    base_data  // base data used to generate the 8 pushed words
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        int        i;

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
        //SS_CTRL reg its address is 0x14 
        //Writing 0 to keep all slaves deasserted >> no transfer will start so TX FIFO entries will stay pending
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n must be 4'hF because ss_en=0
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); //strategy 2
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=0, lsb_first, mode, MSTR=1, EN=1
        ctrl_val = {width, 1'b0, lsb_first, mode, 1'b1, 1'b1};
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
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(8'h00), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //first read STATUS before pushing any data >> TX_EMPTY must be 1 and TX_FULL must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> FIFO is empty before starting the fill
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: TX_EMPTY should be 1 before pushing data but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> FIFO must not be full before pushing data
        if(rd[1] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: TX_FULL should be 0 before pushing data but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now push exactly 8 entries into the TX FIFO
        //TX_FULL must stay 0 for entries 1 to 7 and then assert on the 8th pending entry
        for(i = 0; i < 8; i++) begin

            //TX_DATA reg its address is 0x08
            //pushing a known data word into the TX FIFO
            tb_top.u_apb_bfm.tx_data_reg(base_data + i);
            gm.apb_write(8'h08, base_data + i);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

            //reading STATUS after each push to check the fifo flags
            tb_top.u_apb_bfm.status_reg(rd);
            expected = gm.apb_read(8'h04);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
            sb.check_status(expected, rd, .ignore_busy(1'b0));

            //sample config coverage with the current TX FIFO status
            cov.sample_cg_config(
                .mode(mode), 
                .lsb_first(lsb_first), 
                .width(width), 
                .clk_div(clk_div), 
                .loopback(1'b0), 
                .en(1'b1), 
                .ss_sel(8'h00), 
                .tx_fifo_status(i + 1),
                .rx_fifo_status(4'h0),
                .delay(8'h00)
            );

            //TX_EMPTY must be 0 after the first push and until the FIFO is full
            if(rd[2] !== 1'b0) begin
                $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: TX_EMPTY should be 0 after push number %0d but observed=%b", i + 1, rd[2]);
                sb.error_count = sb.error_count + 1;
            end

            //BUSY must stay 0 because SS_CTRL=0 and no transfer can start
            if(rd[0] !== 1'b0) begin
                $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: BUSY should be 0 while filling TX FIFO with SS_CTRL=0 but observed=%b", rd[0]);
                sb.error_count = sb.error_count + 1;
            end

            //for pushes 1 to 7 TX_FULL must still be 0
            if(i < 7) begin
                if(rd[1] !== 1'b0) begin
                    $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: TX_FULL asserted early at pending entry number %0d", i + 1);
                    sb.error_count = sb.error_count + 1;
                end
            end

            //on the 8th push TX_FULL must assert
            else begin
                if(rd[1] !== 1'b1) begin
                    $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: TX_FULL did not assert on the 8th pending entry, observed=%b", rd[1]);
                    sb.error_count = sb.error_count + 1;
                end
            end

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //final read STATUS after exactly 8 pushes >> FIFO must be full and not empty
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit final check >> TX_FULL must be 1 after exactly 8 pending entries
        if(rd[1] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: final TX_FULL should be 1 after exactly 8 entries but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit final check >> TX_EMPTY must be 0 after exactly 8 pending entries
        if(rd[2] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: final TX_EMPTY should be 0 after exactly 8 entries but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit final check >> BUSY must still be 0 because no transfer happened
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: final BUSY should be 0 because SS_CTRL=0 but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> EN=0 flushes the FIFO before the next directed/random iteration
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

        //printing a massage that indicates that this is test R11
        $display("[INFO] r11_tx_fifo_depth_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests testing the exact 8 entry boundary

        $display("[INFO] r11_tx_fifo_depth_test: directed test_1 >> 8-bit mode 0 fill TX FIFO to exactly 8 entries");
        check_tx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0000),
            .base_data  (32'h0000_00A0)
        );

        $display("[INFO] r11_tx_fifo_depth_test: directed test_2 >> 16-bit mode 1 fill TX FIFO to exactly 8 entries");
        check_tx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0002),
            .base_data  (32'h0000_B000)
        );

        $display("[INFO] r11_tx_fifo_depth_test: directed test_3 >> 32-bit mode 2 fill TX FIFO to exactly 8 entries");
        check_tx_fifo_depth(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'h0004),
            .base_data  (32'hCAFE_0000)
        );


        //part 2 randomization >> 25 iterations to cover more random modes and widths while checking the same FIFO boundary
        $display("[INFO] r11_tx_fifo_depth_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 25; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // keep ss_en = 0 so no transfer starts and all entries stay pending
                ss_en == 4'h0;
                ss_val == 4'h0;
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[0:15]};
            }) begin
                $display("[SCOREBOARD_ERROR] r11_tx_fifo_depth_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r11_tx_fifo_depth_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_tx_fifo_depth(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .base_data  (t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r11_tx_fifo_depth_test");
        else
            $display("[TEST_FAILED] r11_tx_fifo_depth_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R11_TX_FIFO_DEPTH_TEST_SV