`ifndef R9_TX_FIFO_ORDER_TEST_SV
`define R9_TX_FIFO_ORDER_TEST_SV

//this test checks the TX_DATA acceptance and FIFO ordering >> R9
//TX_DATA writes must be accepted while !TX_FULL, and they must be pushed in strict FIFO order
//we will set EN=1 but keep SS_CTRL deasserted to pause transfers while we fill the TX FIFO
//then we will assert SS_CTRL to drain the FIFO in loopback mode
//finally we will read RX_DATA and explicitly verify the exact FIFO order is preserved
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r9_tx_fifo_order_test;

    //helper task that fills the TX FIFO, triggers the transfer, and checks the FIFO order
    static task check_tx_fifo_behavior(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit [15:0]    clk_div,     // clk_div value
        input bit [31:0]    tx_data_q[$] // dynamic queue of data to push (up to 8 items)
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing in the clk_div reg
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div}); 
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> we keep ss_en=0000 so the transfers don't start while we fill the FIFO
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=1, lsb_first=0, mode, MSTR=1, EN=1
        ctrl_val = {width, 1'b1, 1'b0, mode, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(mode), 
            .lsb_first(1'b0), 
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
        //TX_DATA reg its address is 0x08
        //pushing all data into the TX FIFO sequentially
        foreach(tx_data_q[j]) begin
            tb_top.u_apb_bfm.tx_data_reg(tx_data_q[j]);
            gm.apb_write(8'h08, tx_data_q[j]);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //STATUS reg its address is 0x04
        //reading STATUS to verify the writes were accepted
        tb_top.u_apb_bfm.status_reg(rd); 
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit defensive check >> TX_EMPTY must be 0 since we pushed at least 1 item
        if(rd[2] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r9_tx_fifo_order_test: TX_EMPTY should be 0 after pushing data but observed=%b", rd[2]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit defensive check >> if we pushed 8 items, TX_FULL must be 1 indicating the FIFO is perfectly full
        if(tx_data_q.size() == 8 && rd[1] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r9_tx_fifo_order_test: TX_FULL should be 1 after pushing 8 items but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> we assert SS_n now to start the transfers and drain the FIFO
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, 8'b0000_0001}); // ss_val=0000 ss_en=0001
        gm.apb_write(8'h14, {24'h0, 8'b0000_0001});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait for all transfers to complete
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop RX_DATA sequentially and explicitly verify the exact FIFO ordering
        foreach(tx_data_q[j]) begin
            tb_top.u_apb_bfm.rx_data_reg(rd);
            expected = gm.apb_read(8'h0C);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
            sb.check_apb_read(8'h0C, expected, rd); 

            //explicit check to ensure FIFO order is preserved perfectly
            if(rd !== expected) begin
                $display("[SCOREBOARD_ERROR] r9_tx_fifo_order_test: RX_DATA ordering mismatch at index %0d. expected=0x%08h, observed=0x%08h", j, expected, rd);
                sb.error_count = sb.error_count + 1;
            end
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> deassert SS_CTRL before the next iteration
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
        int     num_items;
        
        //queues to hold the data we will push
        bit [31:0] directed_q1[$];
        bit [31:0] directed_q2[$];
        bit [31:0] rand_q[$];

        //printing a massage that indicates that this is test R9
        $display("[INFO] r9_tx_fifo_order_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests pushing exact corner case limits

        //directed test_1 >> full FIFO (exactly 8 items) with clear sequential patterns
        directed_q1 = {32'h1111_1111, 32'h2222_2222, 32'h3333_3333, 32'h4444_4444, 32'h5555_5555, 32'h6666_6666, 32'h7777_7777, 32'h8888_8888};
        $display("[INFO] r9_tx_fifo_order_test: directed test_1 >> full FIFO (8 items) width=8 bits");
        check_tx_fifo_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b00),
            .width      (2'b00),
            .clk_div    (16'h0002),
            .tx_data_q  (directed_q1)
        );

        //directed test_2 >> partial FIFO (4 items) with 32-bit width
        directed_q2 = {32'hDEAD_BEEF, 32'hCAFE_F00D, 32'h1234_5678, 32'h9ABC_DEF0};
        $display("[INFO] r9_tx_fifo_order_test: directed test_2 >> partial FIFO (4 items) width=32 bits");
        check_tx_fifo_behavior(
            gm,
            sb,
            cov,
            .mode       (2'b10),
            .width      (2'b10),
            .clk_div    (16'h0004),
            .tx_data_q  (directed_q2)
        );


        //part 2 randomization >> 25 iterations to cover random fill levels and random data
        $display("[INFO] r9_tx_fifo_order_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 25; i++) begin

            if (!t.randomize() with {
                // make the clk_div reasonable to keep simulation fast
                clk_div inside {[2:15]};
            }) begin
                $display("[SCOREBOARD_ERROR] r9_tx_fifo_order_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            //randomly pick how many items to push into the FIFO (1 to 8)
            num_items = $urandom_range(1, 8);
            
            //fill the queue with random data
            rand_q.delete();
            for(int j = 0; j < num_items; j++) begin
                rand_q.push_back($urandom());
            end

            $display("[INFO] r9_tx_fifo_order_test: iter=%0d %s pushing %0d items", i, t.sprint(), num_items);

            //calling our helper
            check_tx_fifo_behavior(
                gm,
                sb,
                cov,
                .mode       (t.mode),
                .width      (t.width),
                .clk_div    (t.clk_div),
                .tx_data_q  (rand_q)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r9_tx_fifo_order_test");
        else
            $display("[TEST_FAILED] r9_tx_fifo_order_test errors=%0d", sb.get_error_count());        
    
    endtask

endclass

`endif //R9_TX_FIFO_ORDER_TEST_SV