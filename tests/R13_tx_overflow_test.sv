`ifndef R13_TX_OVERFLOW_TEST_SV
`define R13_TX_OVERFLOW_TEST_SV

//this test checks the TX overflow behavior >> R13
//A TX_DATA write while TX_FULL=1 must be discarded
//STATUS.TX_OVF bit[5] must be set
//INT_STAT[TX_OVF] bit[2] must be set
//we first fill the TX FIFO with exactly 8 pending entries while SS_CTRL=0 so no transfer starts
//then we write one extra TX_DATA word and check that the overflow flags are set
//then we enable loopback transfer and make sure only the original 8 words are received and the extra word was discarded
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r13_tx_overflow_test;

    //helper task that fills TX FIFO, writes one extra word, checks TX_OVF and then checks the extra word was discarded
    static task check_tx_overflow(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,          // SPI mode
        input bit [1:0]     width,         // transfer width
        input bit           lsb_first,     // bit ordering
        input bit [15:0]    clk_div,       // clk_div value
        input bit [7:0]     ss_ctrl_val,   // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    base_data,     // base data used to fill the TX FIFO
        input bit [31:0]    overflow_data  // this word must be discarded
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
        //DELAY reg and its address is 0x20
        //writing zero delay so the test stays fast
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing 0 first to keep all slaves deasserted >> no transfer will start so TX FIFO entries will stay pending
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n must be 4'hF because ss_en=0
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); //strategy 2
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=1, lsb_first, mode, MSTR=1, EN=1
        //loopback is enabled so later we can prove that only the first 8 words were accepted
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
            .ss_sel(8'h00), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //first fill the TX FIFO with exactly 8 entries
        //TX_FULL must assert on the 8th pending entry before we try the overflow write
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
                .loopback(1'b1), 
                .en(1'b1), 
                .ss_sel(8'h00), 
                .tx_fifo_status(i + 1),
                .rx_fifo_status(4'h0),
                .delay(8'h00)
            );

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //check that TX_FULL is really 1 before doing the overflow write
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> TX_FULL must be 1 before overflow write
        if(rd[1] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: TX_FULL should be 1 before overflow write but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_OVF must still be 0 before overflow write
        if(rd[5] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: TX_OVF should be 0 before overflow write but observed=%b", rd[5]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now write one extra TX_DATA word while TX_FULL=1
        //this write must be discarded and TX_OVF must be set in STATUS and INT_STAT[2]
        tb_top.u_apb_bfm.tx_data_reg(overflow_data);
        gm.apb_write(8'h08, overflow_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after overflow write >> TX_OVF bit[5] must be 1 and TX_FULL should still be 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> TX_OVF bit[5] must be set
        if(rd[5] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: STATUS.TX_OVF did not assert after TX_DATA write while TX_FULL=1, observed=%b", rd[5]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_FULL should still be 1 after the discarded write
        if(rd[1] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: TX_FULL should stay 1 after overflow write but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> BUSY must still be 0 because SS_CTRL=0 and no transfer started yet
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: BUSY should be 0 while SS_CTRL=0 but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT >> bit[2] TX_OVF must be set
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> INT_STAT[2] must be 1 after TX overflow
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: INT_STAT[TX_OVF] bit[2] did not assert after TX overflow, observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> TX_OVF asserted
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_MASKED),
            .rx_full       (spi_coverage::IQR_MASKED),
            .tx_ovf        (spi_coverage::IQR_ASSERTED),
            .rx_ovf        (spi_coverage::IQR_MASKED),
            .transfer_done (spi_coverage::IQR_MASKED)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now assert SS_CTRL and allow the 8 accepted words to transfer
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n); //strategy 2

        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //read STATUS after draining the TX FIFO
        //RX should now contain exactly 8 entries, RX_FULL=1, TX_EMPTY=1 and RX_OVF must still be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> TX_EMPTY must be 1 after all 8 accepted words are transfered
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: TX_EMPTY should be 1 after draining the accepted 8 entries but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_FULL must be 1 because exactly 8 loopback words were received
        if(rd[3] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: RX_FULL should be 1 after receiving the 8 accepted entries but observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must stay 0, because the 9th TX write should have been discarded and not transfered
        if(rd[6] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: RX_OVF should stay 0 because the overflow TX word must be discarded, observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now pop the 8 RX entries and compare them with the golden model
        //this proves that the received words are only the original accepted 8 words
        for(i = 0; i < 8; i++) begin

            //RX_DATA reg its address is 0x0C
            //reading and checking the received loopback data
            tb_top.u_apb_bfm.rx_data_reg(rd);
            expected = gm.apb_read(8'h0C);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
            sb.check_apb_read(8'h0C, expected, rd);

            //explicit check >> the overflow_data must not appear in the received RX entries
            if(rd === overflow_data) begin
                $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: overflow_data appeared in RX FIFO which means the TX overflow write was not discarded");
                sb.error_count = sb.error_count + 1;
            end

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the 8 accepted entries RX_EMPTY must be 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping the 8 accepted entries
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: RX_EMPTY should be 1 after popping the accepted 8 entries but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to clear TX_OVF and any other interrupt bits from this iteration
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //sample interrupt coverage >> TX_OVF W1C
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W1C),
            .rx_full       (spi_coverage::IQR_W1C),
            .tx_ovf        (spi_coverage::IQR_W1C),
            .rx_ovf        (spi_coverage::IQR_W1C),
            .transfer_done (spi_coverage::IQR_W1C)
        );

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

        //printing a massage that indicates that this is test R13
        $display("[INFO] r13_tx_overflow_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests testing TX overflow for all widths

        $display("[INFO] r13_tx_overflow_test: directed test_1 >> 8-bit TX overflow");
        check_tx_overflow(
            gm,
            sb,
            cov,
            .mode          (2'b00),
            .width         (2'b00),
            .lsb_first     (1'b0),
            .clk_div       (16'h0000),
            .ss_ctrl_val   (8'b0000_0001),
            .base_data     (32'h0000_00A0),
            .overflow_data (32'h0000_00EE)
        );

        $display("[INFO] r13_tx_overflow_test: directed test_2 >> 16-bit TX overflow");
        check_tx_overflow(
            gm,
            sb,
            cov,
            .mode          (2'b01),
            .width         (2'b01),
            .lsb_first     (1'b1),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0010),
            .base_data     (32'h0000_B000),
            .overflow_data (32'h0000_EEEE)
        );

        $display("[INFO] r13_tx_overflow_test: directed test_3 >> 32-bit TX overflow");
        check_tx_overflow(
            gm,
            sb,
            cov,
            .mode          (2'b10),
            .width         (2'b10),
            .lsb_first     (1'b0),
            .clk_div       (16'h0002),
            .ss_ctrl_val   (8'b0000_0100),
            .base_data     (32'hCAFE_0000),
            .overflow_data (32'hEEEE_EEEE)
        );


        //part 2 randomization >> 8 iterations to cover more random modes and widths while checking the same overflow behavior
        $display("[INFO] r13_tx_overflow_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 8; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because after the overflow check we need to drain the accepted words
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[0:5]};
            }) begin
                $display("[SCOREBOARD_ERROR] r13_tx_overflow_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r13_tx_overflow_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_tx_overflow(
                gm,
                sb,
                cov,
                .mode          (t.mode),
                .width         (t.width),
                .lsb_first     (t.lsb_first),
                .clk_div       (t.clk_div),
                .ss_ctrl_val   ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .base_data     (t.tx_data),
                .overflow_data (~t.tx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r13_tx_overflow_test");
        else
            $display("[TEST_FAILED] r13_tx_overflow_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R13_TX_OVERFLOW_TEST_SV