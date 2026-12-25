`ifndef R5_MOSI_STABILITY_TEST_SV
`define R5_MOSI_STABILITY_TEST_SV

//this test checks the MOSI stability and launch behavior >> R5
//for each SPI mode, MOSI must be stable across the sample edge defined by CPOL/CPHA
//MOSI is only allowed to change on the launch edge
//we monitor SCLK edges and MOSI during the transfer
//if MOSI changes on a sample edge or between SCLK edges, this is an error
//if MOSI changes, the change must happen only on the launch edge
//we will have 2 parts >> part 1 : directed corner cases covering all 4 modes, part 2 : randomizing

//creating a class for the test
class r5_mosi_stability_test;

    //helper task that monitors MOSI across sample and launch edges
    static task monitor_mosi_edges(
        spi_scoreboard  sb,
        ref bit             monitor_done,
        input bit [1:0]     mode,      
        input bit [1:0]     width,      // transfer width
        input bit           expect_changes 
    );

        bit        cpol;
        bit        cpha;
        bit        prev_sclk;
        bit        curr_sclk;
        bit        prev_mosi;
        bit        curr_mosi;
        bit        is_posedge;
        bit        is_negedge;
        bit        sample_edge;
        bit        launch_edge;
        int        width_bits;
        int        sample_count;
        int        launch_change_count;
        int        timeout_count;
        bit        first_edge_seen;
        bit        first_edge_this_cycle;

        cpol = mode[1];
        cpha = mode[0];

        if(width == 2'b00)
            width_bits = 8;
        else if(width == 2'b01)
            width_bits = 16;
        else
            width_bits = 32;

        monitor_done = 1'b0;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //initial values before the transfer starts
        prev_sclk = tb_top.spi.sclk;
        prev_mosi = tb_top.spi.mosi;
        sample_count = 0;
        launch_change_count = 0;
        timeout_count = 0;
        first_edge_seen = 1'b0;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //monitor until we see all sample edges of the current transfer
        while(sample_count < width_bits && timeout_count < 100000) begin

            @(posedge tb_top.PCLK);
            #1;
            timeout_count++;

            curr_sclk = tb_top.spi.sclk;
            curr_mosi = tb_top.spi.mosi;

            is_posedge = (prev_sclk == 1'b0 && curr_sclk == 1'b1);
            is_negedge = (prev_sclk == 1'b1 && curr_sclk == 1'b0);
            first_edge_this_cycle = (is_posedge || is_negedge);

            //sample edge depends on CPOL/CPHA
            //mode 0 and 3 sample on posedge, mode 1 and 2 sample on negedge
            sample_edge = ((cpol == cpha) && is_posedge) ||
                          ((cpol != cpha) && is_negedge);

            //launch edge is the opposite edge of the sample edge
            launch_edge = ((cpol == cpha) && is_negedge) ||
                          ((cpol != cpha) && is_posedge);

            if(first_edge_seen && sample_count > 0 && sample_edge && (curr_mosi !== prev_mosi)) begin
                $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: MOSI changed on sample edge. mode=%0d sample_count=%0d prev=%b curr=%b", mode, sample_count, prev_mosi, curr_mosi);
                sb.error_count = sb.error_count + 1;
            end

            //explicit check >> MOSI must only change on the launch edge after the first sample edge is already checked
            //sample_count > 0 avoids counting the first setup of MOSI as an illegal away-from-launch change
            if(first_edge_seen && sample_count > 0 && (curr_mosi !== prev_mosi) && !launch_edge) begin
                $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: MOSI changed away from launch edge. mode=%0d sample_count=%0d prev=%b curr=%b", mode, sample_count, prev_mosi, curr_mosi);
                sb.error_count = sb.error_count + 1;
            end

            //count legal MOSI changes on launch edges after the first sample edge
            if(first_edge_seen && sample_count > 0 && launch_edge && (curr_mosi !== prev_mosi))
                launch_change_count++;

            //count sample edges because each transfer width must have this number of sampled bits
            if(sample_edge)
                sample_count++;

            //mark transfer edge activity after doing the first-edge setup exception checks
            if(first_edge_this_cycle)
                first_edge_seen = 1'b1;

            prev_sclk = curr_sclk;
            prev_mosi = curr_mosi;

        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //explicit check >> monitor must finish after seeing the expected number of sample edges
        if(timeout_count >= 100000) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: TIMEOUT while monitoring MOSI stability. mode=%0d samples_seen=%0d expected=%0d", mode, sample_count, width_bits);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> for alternating directed patterns, MOSI should change on launch edges at least once
        if(expect_changes && launch_change_count == 0) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: MOSI did not change on any launch edge although the data pattern should toggle. mode=%0d", mode);
            sb.error_count = sb.error_count + 1;
        end

        monitor_done = 1'b1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that runs one transfer and checks MOSI stability for the selected SPI mode
    static task check_mosi_stability(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov,
        input bit [1:0]     mode,           // SPI mode
        input bit [1:0]     width,          // transfer width
        input bit           lsb_first,      // bit ordering
        input bit [15:0]    clk_div,        // clk_div value
        input bit [7:0]     ss_ctrl_val,    // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data,        // data used for the transfer
        input bit           expect_changes  // set when pattern should toggle MOSI
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit        monitor_done;
        int        timeout_count;
        bit [3:0]  expected_ss_n;
        bit [3:0]  ss_en;
        bit [3:0]  ss_val;

        ss_en          = ss_ctrl_val[3:0];
        ss_val         = ss_ctrl_val[7:4];
        expected_ss_n  = (~ss_en) | ss_val; // R20 equation

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //give the core a few cycles to flush and return to idle before starting a new transfer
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
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because this test checks one transfer MOSI timing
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

        //we check the direct equation here because SS_n is controlled only by SS_CTRL
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: SS_n equation mismatch. Expected=%b Observed=%b",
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
        //fork the MOSI monitor before pushing TX data
        //the monitor will check that MOSI is stable on sample edges and changes only on launch edges
        monitor_done = 1'b0;
        fork
            monitor_mosi_edges(
                sb,
                monitor_done,
                .mode(mode),
                .width(width),
                .expect_changes(expect_changes)
            );
        join_none
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> this starts the transfer
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait until the monitor finishes checking all sample edges
        timeout_count = 0;
        while(monitor_done == 1'b0 && timeout_count < 120000) begin
            @(posedge tb_top.PCLK);
            timeout_count++;
        end

        //explicit check >> monitor must finish before timeout
        if(timeout_count >= 120000) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: TIMEOUT waiting for MOSI monitor to finish");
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
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: BUSY should be 0 after transfer done but observed=%b", rd[0]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_EMPTY must be 1 after transfer done
        if(rd[2] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: TX_EMPTY should be 1 after transfer done but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_EMPTY must be 0 because loopback received one word
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: RX_EMPTY should be 0 after loopback transfer but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample config coverage with one RX entry
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(lsb_first), 
            .width(width), 
            .clk_div(clk_div), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(ss_ctrl_val), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h1),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd); 
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //after popping the received word, RX_EMPTY must return to 1
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_EMPTY must be 1 after popping RX_DATA
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: RX_EMPTY should be 1 after popping RX_DATA but observed=%b", rd[4]);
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

        //printing a massage that indicates that this is test R5
        $display("[INFO] r5_mosi_stability_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests covering all 4 SPI modes with alternating data patterns

        $display("[INFO] r5_mosi_stability_test: directed test_1 >> mode 0 MOSI stable on sample edge");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b00),
            .width         (2'b00),
            .lsb_first     (1'b0),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0001),
            .tx_data       (32'h0000_00AA),
            .expect_changes(1'b1)
        );

        $display("[INFO] r5_mosi_stability_test: directed test_2 >> mode 1 MOSI stable on sample edge");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b01),
            .width         (2'b00),
            .lsb_first     (1'b1),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0010),
            .tx_data       (32'h0000_0055),
            .expect_changes(1'b1)
        );

        $display("[INFO] r5_mosi_stability_test: directed test_3 >> mode 2 MOSI stable on sample edge");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b10),
            .width         (2'b01),
            .lsb_first     (1'b0),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0100),
            .tx_data       (32'h0000_AAAA),
            .expect_changes(1'b1)
        );

        $display("[INFO] r5_mosi_stability_test: directed test_4 >> mode 3 MOSI stable on sample edge");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b11),
            .width         (2'b01),
            .lsb_first     (1'b1),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_1000),
            .tx_data       (32'h0000_5555),
            .expect_changes(1'b1)
        );

        $display("[INFO] r5_mosi_stability_test: directed test_5 >> 32-bit mode 0 MSB first");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b00),
            .width         (2'b10),
            .lsb_first     (1'b0),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0001),
            .tx_data       (32'hAAAA_5555),
            .expect_changes(1'b1)
        );

        $display("[INFO] r5_mosi_stability_test: directed test_6 >> 32-bit mode 3 LSB first");
        check_mosi_stability(
            gm,
            sb,
            cov,
            .mode          (2'b11),
            .width         (2'b10),
            .lsb_first     (1'b1),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_1000),
            .tx_data       (32'h5555_AAAA),
            .expect_changes(1'b1)
        );


        //part 2 randomization >> 12 iterations to cover more random modes, widths and bit ordering
        $display("[INFO] r5_mosi_stability_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 12; i++) begin

            if (!t.randomize() with {
                // width must be legal >> already constrained in spi_txn
                // ss_en must be non-zero because we need the transfer to run
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                loopback == 1'b1;
                // make the clk_div reasonable to keep simulation fast and avoid DIV=0 which is tested in R24
                clk_div inside {[1:3]};
            }) begin
                $display("[SCOREBOARD_ERROR] r5_mosi_stability_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r5_mosi_stability_test: iter=%0d %s", i, t.sprint());

            //calling our helper
            check_mosi_stability(
                gm,
                sb,
                cov,
                .mode          (t.mode),
                .width         (t.width),
                .lsb_first     (t.lsb_first),
                .clk_div       (t.clk_div),
                .ss_ctrl_val   ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data       (t.tx_data),
                .expect_changes(1'b0)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r5_mosi_stability_test");
        else
            $display("[TEST_FAILED] r5_mosi_stability_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R5_MOSI_STABILITY_TEST_SV