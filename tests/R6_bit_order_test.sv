`ifndef R6_BIT_ORDER_TEST_SV
`define R6_BIT_ORDER_TEST_SV

//this test checks the shifting order behavior >> R6
//MSB-first must shift bit [WIDTH-1] first
//LSB-first must shift bit [0] first
//this must be correct on TX MOSI and also on RX MISO sampling
//we monitor MOSI on every sample edge and compare it with the expected TX bit order
//we also force MISO bits in the expected order and then check that RX_DATA reconstructs the correct word
//we test 8-bit, 16-bit and 32-bit widths with both MSB-first and LSB-first
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r6_bit_order_test;

    //helper task that gets the number of bits from the width field
    static task get_width_bits(
        input  bit [1:0] width,
        output int       width_bits
    );

        if(width == 2'b00)
            width_bits = 8;
        else if(width == 2'b01)
            width_bits = 16;
        else
            width_bits = 32;

    endtask


    //helper task that returns the expected serial bit according to the bit order
    static task get_serial_bit(
        input  bit [31:0] data,
        input  bit [1:0]  width,
        input  bit        lsb_first,
        input  int        bit_index,
        output bit        serial_bit
    );

        int width_bits;

        get_width_bits(width, width_bits);

        if(lsb_first)
            serial_bit = data[bit_index];
        else
            serial_bit = data[width_bits - 1 - bit_index];

    endtask


    //helper task that monitors MOSI and drives MISO according to the expected bit ordering
    static task monitor_mosi_and_drive_miso(
        spi_scoreboard  sb,
        ref bit             monitor_done,
        input bit [1:0]     mode,        // SPI mode >> CPOL=mode[1], CPHA=mode[0]
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [31:0]    tx_data,     // data expected on MOSI
        input bit [31:0]    rx_data      // data we force on MISO
    );

        bit        cpol;
        bit        cpha;
        bit        prev_sclk;
        bit        curr_sclk;
        bit        is_posedge;
        bit        is_negedge;
        bit        sample_edge;
        bit        launch_edge;
        bit        expected_mosi_bit;
        bit        miso_bit;
        int        width_bits;
        int        sample_count;
        int        launch_count;
        int        timeout_count;

        cpol = mode[1];
        cpha = mode[0];

        get_width_bits(width, width_bits);

        monitor_done  = 1'b0;
        sample_count  = 0;
        timeout_count = 0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //force the first MISO bit before transfer starts for CPHA=0
        //for CPHA=1 it will be forced again on the first launch edge
        get_serial_bit(rx_data, width, lsb_first, 0, miso_bit);
        
        if(miso_bit)
            force tb_top.spi.miso = 1'b1;
        else
            force tb_top.spi.miso = 1'b0;

        if(cpha == 1'b0)
            launch_count = 1; // bit 0 is already driven before the first sample edge
        else
            launch_count = 0; // first bit will be driven on the first launch edge
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the transfer really starts before counting any SCLK edges
        //this prevents the monitor from treating the SCLK CPOL settling edge as a transfer edge
        timeout_count = 0;
        while(tb_top.u_wrap.u_dut.busy !== 1'b1 && timeout_count < 10000) begin
            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;
        end

        //explicit check >> transfer must start after pushing TX_DATA
        if(timeout_count >= 10000) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: TIMEOUT waiting for BUSY before monitoring bit order");
            sb.error_count = sb.error_count + 1;
            release tb_top.spi.miso;
            monitor_done = 1'b1;
            return;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //monitor until all bits of the current transfer are sampled
        //after BUSY is high, start from the current SCLK value which should be CPOL
        prev_sclk = tb_top.spi.sclk;
        timeout_count = 0;

        while(sample_count < width_bits && timeout_count < 100000) begin

            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            curr_sclk = tb_top.spi.sclk;

            is_posedge = (prev_sclk == 1'b0 && curr_sclk == 1'b1);
            is_negedge = (prev_sclk == 1'b1 && curr_sclk == 1'b0);

            //sample edge depends on CPOL/CPHA
            //mode 0 and 3 sample on posedge, mode 1 and 2 sample on negedge
            sample_edge = ((cpol == cpha) && is_posedge) ||
                          ((cpol != cpha) && is_negedge);

            //launch edge is the opposite edge of the sample edge
            launch_edge = ((cpol == cpha) && is_negedge) ||
                          ((cpol != cpha) && is_posedge);

            //drive the next MISO bit on the launch edge
            if(launch_edge && launch_count < width_bits) begin
                get_serial_bit(rx_data, width, lsb_first, launch_count, miso_bit);
                if(miso_bit)
                    force tb_top.spi.miso = 1'b1;
                else
                    force tb_top.spi.miso = 1'b0;
                launch_count++;
            end

            //check the MOSI bit on the sample edge
            if(sample_edge) begin

                get_serial_bit(tx_data, width, lsb_first, sample_count, expected_mosi_bit);

                if(tb_top.spi.mosi !== expected_mosi_bit) begin
                    $display("[SCOREBOARD_ERROR] r6_bit_order_test: MOSI bit order mismatch. mode=%0d width=%0d lsb_first=%0b bit=%0d Expected=%b Observed=%b",
                             mode, width, lsb_first, sample_count, expected_mosi_bit, tb_top.spi.mosi);
                    sb.error_count = sb.error_count + 1;
                end

                sample_count++;

            end

            prev_sclk = curr_sclk;

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //explicit check >> we must see the exact number of sample bits for the selected width
        if(timeout_count >= 100000) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: TIMEOUT while monitoring bit order. samples_seen=%0d expected=%0d", sample_count, width_bits);
            sb.error_count = sb.error_count + 1;
        end

        if(sample_count != width_bits) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: wrong number of sampled bits. Expected=%0d Observed=%0d", width_bits, sample_count);
            sb.error_count = sb.error_count + 1;
        end

        release tb_top.spi.miso;
        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that runs one transfer and checks TX and RX bit ordering
    static task check_bit_order_transfer(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data,     // data to check on MOSI
        input bit [31:0]    rx_data      // data to drive on MISO and check on RX_DATA
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [31:0] masked_rx;
        bit [7:0]  ctrl_val;
        bit        monitor_done;
        bit        cpol;
        bit [3:0]  expected_ss_n;
        bit [3:0]  ss_en;
        bit [3:0]  ss_val;
        int        width_bits;
        int        timeout_count;

        get_width_bits(width, width_bits);

        cpol          = mode[1];
        ss_en         = ss_ctrl_val[3:0];
        ss_val        = ss_ctrl_val[7:4];
        expected_ss_n = (~ss_en) | ss_val; // R20 equation

        if(width == 2'b00)
            masked_rx = rx_data & 32'h0000_00FF;
        else if(width == 2'b01)
            masked_rx = rx_data & 32'h0000_FFFF;
        else
            masked_rx = rx_data;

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
        //writing in the clk_div reg
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div}); 
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because this test checks one transfer bit order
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
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=0, lsb_first, mode, MSTR=1, EN=1
        //loopback must be 0 because we need to check the real RX path from external MISO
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
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );

        //give the core enough time to update SCLK to the CPOL idle level before the transfer starts
        //this avoids counting the CPOL settling edge as a real SPI transfer edge
        repeat(3) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //load the golden model with the same MISO word that we will force on the external MISO pin
        gm.set_miso_word(rx_data);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //fork the bit order monitor before pushing TX data
        //the monitor checks MOSI order and also drives MISO bits in the expected order
        monitor_done = 1'b0;
        fork
            monitor_mosi_and_drive_miso(
                sb,
                monitor_done,
                .mode(mode),
                .width(width),
                .lsb_first(lsb_first),
                .tx_data(tx_data),
                .rx_data(rx_data)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing the TX word into the FIFO >> this starts the transfer
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the monitor finishes checking all bits
        timeout_count = 0;
        while(monitor_done == 1'b0 && timeout_count < 120000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor must finish before timeout
        if(timeout_count >= 120000) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: TIMEOUT waiting for bit order monitor to finish");
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the transfer is fully done
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after transfer >> TX_EMPTY must be 1, RX should contain 1 entry, BUSY must be 0
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> BUSY must be 0 after transfer done
        if(rd[0] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: BUSY should be 0 after transfer done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after transfer done
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: TX_EMPTY should be 1 after transfer done but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because external MISO was received
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: RX_EMPTY should be 0 after external MISO transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample config coverage with one RX entry
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b0), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h1),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //read the received word and check that the RX path reconstructed it according to the selected bit order
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);

        //explicit check >> RX_DATA must equal the driven MISO word after width masking
        if(rd !== masked_rx) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: RX bit order mismatch. Expected RX_DATA=0x%08h Observed=0x%08h", masked_rx, rd);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the received word, RX_EMPTY must return to 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping RX_DATA
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r6_bit_order_test: RX_EMPTY should be 1 after popping RX_DATA but observed=%b", rd[4]);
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
        bit [31:0] random_rx_data;

        //printing a massage that indicates that this is test R6
        $display("[INFO] r6_bit_order_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking MSB-first and LSB-first for every width

        $display("[INFO] r6_bit_order_test: directed test_1 >> 8-bit MSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'h0000_00A5),
            .rx_data    (32'h0000_003C)
        );

        $display("[INFO] r6_bit_order_test: directed test_2 >> 8-bit LSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b00),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'h0000_00A5),
            .rx_data    (32'h0000_003C)
        );

        $display("[INFO] r6_bit_order_test: directed test_3 >> 16-bit MSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b01),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0100),
            .tx_data    (32'h0000_A55A),
            .rx_data    (32'h0000_3CC3)
        );

        $display("[INFO] r6_bit_order_test: directed test_4 >> 16-bit LSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b11),
            .width      (2'b01),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_1000),
            .tx_data    (32'h0000_A55A),
            .rx_data    (32'h0000_3CC3)
        );

        $display("[INFO] r6_bit_order_test: directed test_5 >> 32-bit MSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b10),
            .lsb_first  (1'b0),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0001),
            .tx_data    (32'hA55A_9669),
            .rx_data    (32'h3CC3_5AA5)
        );

        $display("[INFO] r6_bit_order_test: directed test_6 >> 32-bit LSB-first");
        check_bit_order_transfer(
            gm,
            sb,
            cov,
            .mode       (2'b01),
            .width      (2'b10),
            .lsb_first  (1'b1),
            .clk_div    (16'h0001),
            .ss_ctrl_val(8'b0000_0010),
            .tx_data    (32'hA55A_9669),
            .rx_data    (32'h3CC3_5AA5)
        );


        //part 2 randomization >> 12 iterations to cover more random modes, widths and bit ordering
        $display("[INFO] r6_bit_order_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 12; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b0;
                // make the clk_div reasonable to keep simulation fast and avoid DIV=0 which is tested in R24
                clk_div inside {[1:3]};
            }) begin
                $display("[SCOREBOARD_ERROR] r6_bit_order_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            random_rx_data = $urandom();

            $display("[INFO] r6_bit_order_test: iter=%0d %s rx_data=0x%08h", i, t.sprint(), random_rx_data);

            //calling our helper
            check_bit_order_transfer(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .lsb_first  (t.lsb_first),
                .clk_div    (t.clk_div),
                .ss_ctrl_val({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data    (t.tx_data),
                .rx_data    (random_rx_data)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r6_bit_order_test");
        else
            $display("[TEST_FAILED] r6_bit_order_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R6_BIT_ORDER_TEST_SV