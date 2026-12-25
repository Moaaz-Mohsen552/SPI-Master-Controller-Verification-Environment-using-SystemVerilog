`ifndef R18_W1C_RACE_TEST_SV
`define R18_W1C_RACE_TEST_SV

//this test checks the W1C race behavior >> R18
//if an event sets an INT_STAT bit on the same PCLK as a W1C write to that same bit, the bit must remain 1
//new event has priority over the W1C clear
//we target TRANSFER_DONE bit[4] because its timing can be aligned with a normal SPI transfer completion
//we use mode 0, width 8, div 0 so we can align the W1C write with the transfer done event
//the test also checks IRQ because INT_EN[4] is enabled so if INT_STAT[4] remains 1 then IRQ must stay 1
//this test is timing-sensitive so it is directed only and does not use randomization

//creating a class for the test
class r18_w1c_race_test;

    //helper task that waits until just before the transfer done event and writes W1C to TRANSFER_DONE bit[4]
    static task race_w1c_with_transfer_done(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        repeat(7) @(posedge tb_top.spi.sclk);
        @(negedge tb_top.spi.sclk);

        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_0010);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task that checks the W1C race on TRANSFER_DONE bit
    static task check_w1c_race_transfer_done(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [31:0]    tx_data
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [3:0]  expected_ss_n;

        expected_ss_n = ~4'h1 | 4'h0; // R20 equation for ss_ctrl=8'h01 >> ss_en=0001 ss_val=0000

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning first >> EN=0 flushes TX and RX FIFOs so every iteration starts from an empty FIFO
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning INT_STAT before starting the race
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing div 0 because we need deterministic and fast timing for the race
        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0000); 
        gm.apb_write(8'h10, 32'h0000_0000); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay so there is no extra timing between transfers
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_EN reg its address is 0x18
        //enable TRANSFER_DONE interrupt only so IRQ directly shows whether INT_STAT[4] remained 1
        tb_top.u_apb_bfm.write_int_enable_reg(32'h0000_0010);
        gm.apb_write(8'h18, 32'h0000_0010);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14 
        //Writing >> select slave 0 so the transfer can start
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0001);
        gm.apb_write(8'h14, 32'h0000_0001);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we don't compare with gm.SS_n here because SS_n is owned directly by SS_CTRL equation
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        //we build the ctrl byte >> width=00, loopback=1, lsb_first=0, mode=00, MSTR=1, EN=1
        ctrl_val = {2'b00, 1'b1, 1'b0, 2'b00, 1'b1, 1'b1};
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //sample the config coverage since we fully configured the chip
        cov.sample_cg_config(
            .mode(2'b00), 
            .lsb_first(1'b0), 
            .width(2'b00), 
            .clk_div(16'h0000), 
            .loopback(1'b1), 
            .en(1'b1), 
            .ss_sel(8'h01), 
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT before the transfer >> TRANSFER_DONE must be 0 before the race
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //explicit check >> TRANSFER_DONE bit must be 0 before starting the transfer
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: INT_STAT[TRANSFER_DONE] should be 0 before the race but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing one data word into the TX FIFO >> this starts the transfer
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //start the timing-sensitive W1C write while the transfer is running
        race_w1c_with_transfer_done(gm, sb, cov);

        //wait until the transfer is fully done and TX FIFO is empty
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reading INT_STAT after the race
        //TRANSFER_DONE bit[4] must remain 1 because the event has priority over the W1C clear
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        //do not use gm.apb_read here because the golden model is not cycle accurate for this exact race condition
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));

        //explicit check >> TRANSFER_DONE must remain 1 after same-cycle set and W1C
        if(rd[4] !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: W1C race failed. INT_STAT[TRANSFER_DONE] should remain 1 when event and W1C happen on same PCLK but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> TRANSFER_DONE W1C race should still leave it asserted
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_MASKED),
            .rx_full       (spi_coverage::IQR_MASKED),
            .tx_ovf        (spi_coverage::IQR_MASKED),
            .rx_ovf        (spi_coverage::IQR_MASKED),
            .transfer_done (spi_coverage::IQR_ASSERTED)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //check >> INT_EN[4]=1 and INT_STAT[4] must be 1 so IRQ must be 1
        if(tb_top.spi.irq !== 1'b1) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: IRQ should be 1 after the race because INT_STAT[4] stayed set and INT_EN[4]=1 but observed=%b", tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop the loopback data to keep RX FIFO clean
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd); 
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //now clear TRANSFER_DONE normally after the event is already set
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_0010);
        gm.apb_write(8'h1C, 32'h0000_0010);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //read back after normal W1C clear >> TRANSFER_DONE must now be 0
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        //check >> after a normal W1C with no same-cycle event, TRANSFER_DONE must clear
        if(rd[4] !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: INT_STAT[TRANSFER_DONE] should clear after normal W1C but observed=%b", rd[4]);
            sb.error_count = sb.error_count + 1;
        end

        //IRQ must also go low because INT_STAT[4] is cleared
        if(tb_top.spi.irq !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r18_w1c_race_test: IRQ should be 0 after clearing TRANSFER_DONE but observed=%b", tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end

        //sample interrupt coverage >> TRANSFER_DONE W1C
        cov.sample_cg_interrupt(
            .tx_empty      (spi_coverage::IQR_MASKED),
            .rx_full       (spi_coverage::IQR_MASKED),
            .tx_ovf        (spi_coverage::IQR_MASKED),
            .rx_ovf        (spi_coverage::IQR_MASKED),
            .transfer_done (spi_coverage::IQR_W1C)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to all bits to clear any remaining interrupt bits
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //deassert SS_CTRL before the next iteration
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000); 
        gm.apb_write(8'h14, 32'h0000_0000); 
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //cleaning first >> EN=0 flushes TX and RX FIFOs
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

        //printing a massage that indicates that this is test R18
        $display("[INFO] r18_w1c_race_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        $display("[INFO] r18_w1c_race_test: directed test_1 >> W1C race with TRANSFER_DONE using 0xA5");
        check_w1c_race_transfer_done(
            gm,
            sb,
            cov,
            .tx_data(32'h0000_00A5)
        );

        $display("[INFO] r18_w1c_race_test: directed test_2 >> W1C race with TRANSFER_DONE using 0x5A");
        check_w1c_race_transfer_done(
            gm,
            sb,
            cov,
            .tx_data(32'h0000_005A)
        );

        $display("[INFO] r18_w1c_race_test: directed test_3 >> W1C race with TRANSFER_DONE using 0xFF");
        check_w1c_race_transfer_done(
            gm,
            sb,
            cov,
            .tx_data(32'h0000_00FF)
        );


        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r18_w1c_race_test");
        else
            $display("[TEST_FAILED] r18_w1c_race_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //R18_W1C_RACE_TEST_SV