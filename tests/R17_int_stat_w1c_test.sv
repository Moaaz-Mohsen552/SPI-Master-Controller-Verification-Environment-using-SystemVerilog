`ifndef R17_INT_STAT_W1C_TEST_SV
`define R17_INT_STAT_W1C_TEST_SV

//this test checks the INT_STAT W1C behavior >> R17
//INT_STAT is write one to clear
//writing 1 to a bit must clear that bit
//writing 0 to a bit must have no effect
//we first create real interrupt events until INT_STAT[4:0] becomes 11111
//then we write 0 and check that nothing is cleared
//then we clear selected bits and check that only the written 1 bits are cleared
//then we write 0 again and check that the remaining bits stay set
//finally we clear all remaining bits
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r17_int_stat_w1c_test;

    //helper task that creates all interrupt bits in INT_STAT
    static task create_all_interrupts(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,        // SPI mode
        input bit [1:0]     width,       // transfer width
        input bit           lsb_first,   // bit ordering
        input bit [15:0]    clk_div,     // clk_div value
        input bit [7:0]     ss_ctrl_val, // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    base_data    // base data used to generate the words
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;
        int        i;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        //INT_STAT must not be cleared by EN=0 and this is important for this test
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
        //Writing >> ss_en must be non-zero and ss_val must be 0 so a slave is selected and the transfer can start
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we check the direct equation here because SS_n is controlled only by SS_CTRL
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width, loopback=1, lsb_first, mode, MSTR=1, EN=1
        //loopback is enabled so each TX word becomes the received RX word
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
        //first create TX_EMPTY, RX_FULL, TRANSFER_DONE and then RX_OVF
        //we send 8 loopback transfers without reading RX_DATA so RX_FULL will be asserted on the 8th received word
        for(i = 0; i < 8; i++) begin

            //TX_DATA reg its address is 0x08
            //pushing a known data word into the TX FIFO >> because loopback=1 the same word should be received
            tb_top.u_apb_bfm.tx_data_reg(base_data + i);
            gm.apb_write(8'h08, base_data + i);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

            //wait for this transfer to complete
            tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);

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

        end

        //send one extra transfer while RX_FULL=1 to create RX_OVF
        tb_top.u_apb_bfm.tx_data_reg(base_data + 32'h0000_0100);
        gm.apb_write(8'h08, base_data + 32'h0000_0100);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        //wait for the overflow transfer to complete
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after RX overflow >> RX_FULL and RX_OVF must be set
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> RX_FULL must be 1 after filling RX FIFO
        if(rd[3] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: RX_FULL should be 1 after filling RX FIFO but observed=%b", rd[3]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> RX_OVF must be 1 after the extra transfer
        if(rd[6] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: RX_OVF should be 1 after transfer completed while RX_FULL=1 but observed=%b", rd[6]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now deassert SS_CTRL and flush FIFOs using EN=0 so we can create TX_OVF without losing the interrupt bits already captured
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //enable the chip again but keep SS_CTRL=0 so TX FIFO entries stay pending and no transfer starts
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val});
        gm.apb_write(8'h00, {24'b0, ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //fill TX FIFO with 8 entries
        for(i = 0; i < 8; i++) begin

            tb_top.u_apb_bfm.tx_data_reg(base_data + 32'h0000_0200 + i);
            gm.apb_write(8'h08, base_data + 32'h0000_0200 + i);
            cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        end

        //write one extra TX word while TX_FULL=1 to create TX_OVF
        tb_top.u_apb_bfm.tx_data_reg(base_data + 32'h0000_0300);
        gm.apb_write(8'h08, base_data + 32'h0000_0300);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading STATUS after TX overflow >> TX_FULL and TX_OVF must be set
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));

        //explicit check >> TX_FULL must be 1 after filling TX FIFO
        if(rd[1] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: TX_FULL should be 1 after filling TX FIFO but observed=%b", rd[1]);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> TX_OVF must be 1 after the extra TX write
        if(rd[5] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: TX_OVF should be 1 after TX_DATA write while TX_FULL=1 but observed=%b", rd[5]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT >> now all interrupt bits [4:0] should be set
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> all INT_STAT bits must be 11111 before testing W1C
        if(rd[4:0] !== 5'b11111) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: INT_STAT should be 5'b11111 before W1C checks but observed=0x%02h", rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> all interrupts asserted
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_ASSERTED),
            .rx_full       (spi_coverage::IQR_ASSERTED),
            .tx_ovf        (spi_coverage::IQR_ASSERTED),
            .rx_ovf        (spi_coverage::IQR_ASSERTED),
            .transfer_done (spi_coverage::IQR_ASSERTED)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that checks writing 0 has no effect and writing 1 clears only the selected bits
    static task check_w1c_sequence(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [4:0]     clear_mask_1, // first W1C mask
        input bit [4:0]     clear_mask_2  // second W1C mask
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [4:0]  before_val;
        bit [4:0]  after_val;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //read INT_STAT before any W1C write
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        before_val = rd[4:0];
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //write 0 to INT_STAT >> this must have no effect on all bits
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_0000);
        gm.apb_write(8'h1C, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after writing 0
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> writing 0 must not clear any bit
        if(rd[4:0] !== before_val) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: writing 0 to INT_STAT changed the value. Expected=0x%02h, Observed=0x%02h", before_val, rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> writing zero has no effect
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W0_NO_EFF),
            .rx_full       (spi_coverage::IQR_W0_NO_EFF),
            .tx_ovf        (spi_coverage::IQR_W0_NO_EFF),
            .rx_ovf        (spi_coverage::IQR_W0_NO_EFF),
            .transfer_done (spi_coverage::IQR_W0_NO_EFF)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //write clear_mask_1 to INT_STAT >> only the bits written as 1 must clear
        tb_top.u_apb_bfm.write_int_stat_reg({27'h0, clear_mask_1});
        gm.apb_write(8'h1C, {27'h0, clear_mask_1});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after first W1C clear
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        after_val = before_val & (~clear_mask_1);

        //explicit check >> only clear_mask_1 bits must be cleared
        if(rd[4:0] !== after_val) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: first W1C clear failed. Mask=0x%02h Expected=0x%02h Observed=0x%02h", clear_mask_1, after_val, rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        before_val = rd[4:0];

        //sample interrupt coverage >> W1C happened
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W1C),
            .rx_full       (spi_coverage::IQR_W1C),
            .tx_ovf        (spi_coverage::IQR_W1C),
            .rx_ovf        (spi_coverage::IQR_W1C),
            .transfer_done (spi_coverage::IQR_W1C)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //write 0 again after some bits are already cleared >> the remaining bits must stay the same
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_0000);
        gm.apb_write(8'h1C, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after writing 0 again
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> writing 0 must still have no effect
        if(rd[4:0] !== before_val) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: writing 0 after partial clear changed INT_STAT. Expected=0x%02h, Observed=0x%02h", before_val, rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> writing zero has no effect again
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W0_NO_EFF),
            .rx_full       (spi_coverage::IQR_W0_NO_EFF),
            .tx_ovf        (spi_coverage::IQR_W0_NO_EFF),
            .rx_ovf        (spi_coverage::IQR_W0_NO_EFF),
            .transfer_done (spi_coverage::IQR_W0_NO_EFF)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //write clear_mask_2 to INT_STAT >> only the selected remaining bits must clear
        tb_top.u_apb_bfm.write_int_stat_reg({27'h0, clear_mask_2});
        gm.apb_write(8'h1C, {27'h0, clear_mask_2});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after second W1C clear
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        after_val = before_val & (~clear_mask_2);

        //explicit check >> only clear_mask_2 bits must be cleared from the remaining bits
        if(rd[4:0] !== after_val) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: second W1C clear failed. Mask=0x%02h Expected=0x%02h Observed=0x%02h", clear_mask_2, after_val, rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> W1C happened again
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W1C),
            .rx_full       (spi_coverage::IQR_W1C),
            .tx_ovf        (spi_coverage::IQR_W1C),
            .rx_ovf        (spi_coverage::IQR_W1C),
            .transfer_done (spi_coverage::IQR_W1C)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //finally write 1s to all bits to clear everything
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after clearing all bits
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> INT_STAT must be 0 after writing 1s to all bits
        if(rd[4:0] !== 5'b00000) begin
            $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: INT_STAT should be 0 after clearing all bits but observed=0x%02h", rd[4:0]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> final W1C
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_W1C),
            .rx_full       (spi_coverage::IQR_W1C),
            .tx_ovf        (spi_coverage::IQR_W1C),
            .rx_ovf        (spi_coverage::IQR_W1C),
            .transfer_done (spi_coverage::IQR_W1C)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that creates all interrupts and then checks W1C using the given masks
    static task check_int_stat_w1c(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,          // SPI mode
        input bit [1:0]     width,         // transfer width
        input bit           lsb_first,     // bit ordering
        input bit [15:0]    clk_div,       // clk_div value
        input bit [7:0]     ss_ctrl_val,   // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    base_data,     // base data used to generate the words
        input bit [4:0]     clear_mask_1,  // first W1C mask
        input bit [4:0]     clear_mask_2   // second W1C mask
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //first create all interrupt bits in INT_STAT
        create_all_interrupts(
            gm,
            sb,
            cov,
            .mode       (mode),
            .width      (width),
            .lsb_first  (lsb_first),
            .clk_div    (clk_div),
            .ss_ctrl_val(ss_ctrl_val),
            .base_data  (base_data)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now check the W1C behavior
        check_w1c_sequence(
            gm,
            sb,
            cov,
            .clear_mask_1(clear_mask_1),
            .clear_mask_2(clear_mask_2)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> deassert SS_CTRL before the next iteration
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
        bit [4:0] random_mask_1;
        bit [4:0] random_mask_2;

        //printing a massage that indicates that this is test R17
        $display("[INFO] r17_int_stat_w1c_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests checking W1C masks and writing 0 no effect

        $display("[INFO] r17_int_stat_w1c_test: directed test_1 >> clear alternating bits first");
        check_int_stat_w1c(
            gm,
            sb,
            cov,
            .mode          (2'b00),
            .width         (2'b00),
            .lsb_first     (1'b0),
            .clk_div       (16'h0000),
            .ss_ctrl_val   (8'b0000_0001),
            .base_data     (32'h0000_00A0),
            .clear_mask_1  (5'b10101),
            .clear_mask_2  (5'b01010)
        );

        $display("[INFO] r17_int_stat_w1c_test: directed test_2 >> clear opposite alternating bits first");
        check_int_stat_w1c(
            gm,
            sb,
            cov,
            .mode          (2'b01),
            .width         (2'b01),
            .lsb_first     (1'b1),
            .clk_div       (16'h0001),
            .ss_ctrl_val   (8'b0000_0010),
            .base_data     (32'h0000_B000),
            .clear_mask_1  (5'b01010),
            .clear_mask_2  (5'b10101)
        );

        $display("[INFO] r17_int_stat_w1c_test: directed test_3 >> clear one bit then clear the rest");
        check_int_stat_w1c(
            gm,
            sb,
            cov,
            .mode          (2'b10),
            .width         (2'b10),
            .lsb_first     (1'b0),
            .clk_div       (16'h0002),
            .ss_ctrl_val   (8'b0000_0100),
            .base_data     (32'hCAFE_0000),
            .clear_mask_1  (5'b00100),
            .clear_mask_2  (5'b11011)
        );


        //part 2 randomization >> 5 iterations to cover more random modes and W1C masks
        $display("[INFO] r17_int_stat_w1c_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 5; i++) begin

            if (!t.randomize() with {
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                clk_div inside {[0:3]};
            }) begin
                $display("[SCOREBOARD_ERROR] r17_int_stat_w1c_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            //random masks but make sure they are not zero so we really clear some bits
            random_mask_1 = $urandom_range(1, 31);
            random_mask_2 = (~random_mask_1) & 5'h1F;

            $display("[INFO] r17_int_stat_w1c_test: iter=%0d %s clear_mask_1=0x%02h clear_mask_2=0x%02h", i, t.sprint(), random_mask_1, random_mask_2);

            //calling our helper
            check_int_stat_w1c(
                gm,
                sb,
                cov,
                .mode          (t.mode),
                .width         (t.width),
                .lsb_first     (t.lsb_first),
                .clk_div       (t.clk_div),
                .ss_ctrl_val   ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .base_data     (t.tx_data),
                .clear_mask_1  (random_mask_1),
                .clear_mask_2  (random_mask_2)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r17_int_stat_w1c_test");
        else
            $display("[TEST_FAILED] r17_int_stat_w1c_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R17_INT_STAT_W1C_TEST_SV