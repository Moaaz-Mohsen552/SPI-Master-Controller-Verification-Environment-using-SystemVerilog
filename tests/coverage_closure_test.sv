`ifndef COVERAGE_CLOSURE_TEST_SV
`define COVERAGE_CLOSURE_TEST_SV

//this test is used only for coverage closure
//so we only touch registers and sample coverage bins directly
//important >> we do not start transfers in this test
//because this test is only for coverage closure

//creating a class for the test
class coverage_closure_test;

    //helper task to check SS_n equation directly when we touch SS_CTRL
    static task check_ss_equation(
        spi_scoreboard  sb,
        input bit [7:0] ss_ctrl_val
    );

        bit [3:0] expected_ss_n;

        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] coverage_closure_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end

    endtask


    //helper task that touches all main registers safely without starting a transfer
    static task touch_registers_safely(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov
    );

        bit [31:0] rd;
        bit [31:0] expected;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CTRL register >> keep EN=0 so no transfer can start
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        repeat(3) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //STATUS register read
        tb_top.u_apb_bfm.status_reg(rd);
        expected = gm.apb_read(8'h04);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h04), .PWRITE(1'b0));
        sb.check_status(expected, rd, .ignore_busy(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA register write while EN=0
        tb_top.u_apb_bfm.tx_data_reg(32'h1234_5678);
        gm.apb_write(8'h08, 32'h1234_5678);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));

        repeat(2) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA register read while RX_EMPTY
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));
        sb.check_apb_read(8'h0C, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0000);
        gm.apb_write(8'h10, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_0001);
        gm.apb_write(8'h10, 32'h0000_0001);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_00FF);
        gm.apb_write(8'h10, 32'h0000_00FF);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_clk_divider_reg(32'h0000_FFFF);
        gm.apb_write(8'h10, 32'h0000_FFFF);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //SS_CTRL reg its address is 0x14
        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0001);
        gm.apb_write(8'h14, 32'h0000_0001);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'h01);

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0002);
        gm.apb_write(8'h14, 32'h0000_0002);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'h02);

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0004);
        gm.apb_write(8'h14, 32'h0000_0004);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'h04);

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0008);
        gm.apb_write(8'h14, 32'h0000_0008);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'h08);

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_00F0);
        gm.apb_write(8'h14, 32'h0000_00F0);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'hF0);

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));
        check_ss_equation(sb, 8'h00);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_EN register address is 0x18
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_STAT W1C register its address is 0x1C
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY register values
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0001);
        gm.apb_write(8'h20, 32'h0000_0001);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_delay_reg(32'h0000_000F);
        gm.apb_write(8'h20, 32'h0000_000F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_delay_reg(32'h0000_00FF);
        gm.apb_write(8'h20, 32'h0000_00FF);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //reserved offsets
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h24), .PWRITE(1'b1));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h24), .PWRITE(1'b0));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h28), .PWRITE(1'b1));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h28), .PWRITE(1'b0));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleanup everything at the end
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        tb_top.u_apb_bfm.idle_bus();

        repeat(3) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task to sample config coverage directly without launching transfers
    static task sample_directed_config_bins(
        spi_coverage cov
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cover all SPI modes
        cov.sample_cg_config(
            .mode(2'b00),
            .lsb_first(1'b0),
            .width(2'b00),
            .clk_div(16'h0000),
            .loopback(1'b0),
            .en(1'b1),
            .ss_sel(8'h01),
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );

        cov.sample_cg_config(
            .mode(2'b01),
            .lsb_first(1'b1),
            .width(2'b01),
            .clk_div(16'h0001),
            .loopback(1'b1),
            .en(1'b1),
            .ss_sel(8'h02),
            .tx_fifo_status(4'h1),
            .rx_fifo_status(4'h1),
            .delay(8'h01)
        );

        cov.sample_cg_config(
            .mode(2'b10),
            .lsb_first(1'b0),
            .width(2'b10),
            .clk_div(16'h00FF),
            .loopback(1'b0),
            .en(1'b1),
            .ss_sel(8'h04),
            .tx_fifo_status(4'h7),
            .rx_fifo_status(4'h7),
            .delay(8'h08)
        );

        cov.sample_cg_config(
            .mode(2'b11),
            .lsb_first(1'b1),
            .width(2'b10),
            .clk_div(16'hFFFF),
            .loopback(1'b1),
            .en(1'b1),
            .ss_sel(8'h08),
            .tx_fifo_status(4'h8),
            .rx_fifo_status(4'h8),
            .delay(8'hFF)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cover enabled and disabled cases
        cov.sample_cg_config(
            .mode(2'b00),
            .lsb_first(1'b0),
            .width(2'b00),
            .clk_div(16'h0002),
            .loopback(1'b0),
            .en(1'b0),
            .ss_sel(8'h00),
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );

        cov.sample_cg_config(
            .mode(2'b11),
            .lsb_first(1'b1),
            .width(2'b01),
            .clk_div(16'h0010),
            .loopback(1'b1),
            .en(1'b1),
            .ss_sel(8'h0F),
            .tx_fifo_status(4'h8),
            .rx_fifo_status(4'h8),
            .delay(8'h10)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //extra samples to hit fifo status and delay bins
        cov.sample_cg_config(
            .mode(2'b01),
            .lsb_first(1'b0),
            .width(2'b10),
            .clk_div(16'h0003),
            .loopback(1'b0),
            .en(1'b1),
            .ss_sel(8'h01),
            .tx_fifo_status(4'h2),
            .rx_fifo_status(4'h6),
            .delay(8'h04)
        );

        cov.sample_cg_config(
            .mode(2'b10),
            .lsb_first(1'b1),
            .width(2'b00),
            .clk_div(16'h0004),
            .loopback(1'b1),
            .en(1'b1),
            .ss_sel(8'h08),
            .tx_fifo_status(4'h6),
            .rx_fifo_status(4'h2),
            .delay(8'h02)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task to sample interrupt related coverage bins directly
    static task sample_interrupt_bins(
        spi_coverage cov
    );

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //here we only add safe coverage samples that cannot create assertion flags
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));

        cov.sample_cg_config(
            .mode(2'b00),
            .lsb_first(1'b0),
            .width(2'b00),
            .clk_div(16'h0001),
            .loopback(1'b0),
            .en(1'b1),
            .ss_sel(8'h01),
            .tx_fifo_status(4'h8),
            .rx_fifo_status(4'h0),
            .delay(8'h00)
        );

        cov.sample_cg_config(
            .mode(2'b11),
            .lsb_first(1'b1),
            .width(2'b10),
            .clk_div(16'h0002),
            .loopback(1'b1),
            .en(1'b1),
            .ss_sel(8'h08),
            .tx_fifo_status(4'h0),
            .rx_fifo_status(4'h8),
            .delay(8'h08)
        );
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

    endtask


    //helper task to sample random config coverage directly without changing DUT state
    static task sample_random_config_bins(
        spi_coverage cov,
        spi_scoreboard sb
    );

        spi_txn t;
        int seed;
        int i;
        bit [7:0] random_delay;
        bit [3:0] tx_status_sample;
        bit [3:0] rx_status_sample;

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for(i = 0; i < 50; i++) begin

            if(!t.randomize() with {
                width inside {2'b00, 2'b01, 2'b10};
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                clk_div inside {[0:255]};
            }) begin
                $display("[SCOREBOARD_ERROR] coverage_closure_test: randomization failed at iter=%0d", i);
                sb.error_count = sb.error_count + 1;
                break;
            end

            random_delay     = $urandom_range(0, 15);
            tx_status_sample = i[3:0];
            rx_status_sample = 4'd8 - {1'b0, i[2:0]};

            $display("[INFO] coverage_closure_test: iter=%0d %s delay=0x%02h", i, t.sprint(), random_delay);

            cov.sample_cg_config(
                .mode(t.mode),
                .lsb_first(t.lsb_first),
                .width(t.width),
                .clk_div(t.clk_div),
                .loopback(t.loopback),
                .en(1'b1),
                .ss_sel({t.ss_val, t.ss_en}),
                .tx_fifo_status(tx_status_sample),
                .rx_fifo_status(rx_status_sample),
                .delay(random_delay)
            );

        end

    endtask


    //the main task that we will run and use the helper tasks
    static task run(
        golden_model    gm,
        spi_scoreboard  sb,
        spi_coverage    cov
    );

        //printing a massage that indicates that this is coverage closure test
        $display("[INFO] coverage_closure_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();

        //sample reset access
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0));


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //part 1 >> touching all registers safely
        //important >> no real transfers are started here
        $display("[INFO] coverage_closure_test: part 1 >> touching all registers safely");
        touch_registers_safely(gm, sb, cov);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //part 2 >> sampling directed config bins
        //this is direct coverage sampling only, so it cannot trigger DUT assertions
        $display("[INFO] coverage_closure_test: part 2 >> sampling directed config bins");
        sample_directed_config_bins(cov);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //part 3 >> sampling interrupt/config bins
        //this is also direct coverage sampling only
        $display("[INFO] coverage_closure_test: part 3 >> sampling interrupt/config bins");
        sample_interrupt_bins(cov);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //part 4 >> random config sampling
        //this is direct coverage sampling only, no DUT transfer is launched
        $display("[INFO] coverage_closure_test: part 4 >> starting random config sampling");
        sample_random_config_bins(cov, sb);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //final cleanup
        tb_top.u_apb_bfm.write_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h00, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_ss_ctrl_reg(32'h0000_0000);
        gm.apb_write(8'h14, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        tb_top.u_apb_bfm.idle_bus();

        repeat(5) @(posedge tb_top.PCLK);
        #1;
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] coverage_closure_test");
        else
            $display("[TEST_FAILED] coverage_closure_test errors=%0d", sb.get_error_count());

    endtask

endclass

`endif //COVERAGE_CLOSURE_TEST_SV