`ifndef R16_IRQ_EQUATION_TEST_SV
`define R16_IRQ_EQUATION_TEST_SV

//this test checks the IRQ equation and status capture logic >> R16
//IRQ must strictly equal |(INT_STAT & INT_EN) at all times
//INT_EN only masks the IRQ output; it does not prevent INT_STAT from capturing events
//we will run transfers with initial INT_EN, verify INT_STAT still captures the events,
//and then dynamically change INT_EN to verify IRQ asserts/deasserts combinationally
//RX_DATA is only popped to clean the RX FIFO because this test is not checking RX data values
//we will have 2 parts >> part 1 : directed corner cases, part 2 : randomizing

//creating a class for the test
class r16_irq_equation_test;

    //helper task that configures a transfer, verifies status capture, and toggles INT_EN
    static task check_irq_behavior(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [1:0]     mode,           // SPI mode
        input bit [1:0]     width,          // transfer width
        input bit [15:0]    clk_div,        // clk_div value
        input bit [7:0]     ss_ctrl_val,    // [7:4]=ss_val [3:0]=ss_en
        input bit [31:0]    tx_data,        // data to transmit
        input bit [4:0]     initial_int_en, // INT_EN during the transfer
        input bit [4:0]     final_int_en    // INT_EN to apply after the transfer finishes
    );

        bit [31:0] rd;
        bit [31:0] expected;
        bit [7:0]  ctrl_val;
        bit [4:0]  captured_stat;
        bit        expected_irq;
        bit [31:0] miso_word;
        bit [3:0]  expected_ss_n;

        //expected SS_n from R20 equation
        expected_ss_n = ~ss_ctrl_val[3:0] | ss_ctrl_val[7:4];

        //the external MISO path in this environment returns 1s when we are not testing MISO data
        //we mirror that in the golden model so the model stays synchronized
        if(width == 2'b00)
            miso_word = 32'h0000_00FF;
        else if(width == 2'b01)
            miso_word = 32'h0000_FFFF;
        else
            miso_word = 32'hFFFF_FFFF;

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

        //explicit check >> after clearing INT_STAT, IRQ must be 0 before starting the new case
        if(tb_top.spi.irq !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: IRQ pin should be 0 after clearing INT_STAT before starting the case, observed=%b", tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing zero delay because R16 is not testing inter-transfer delay
        tb_top.u_apb_bfm.write_delay_reg(32'h0000_0000);
        gm.apb_write(8'h20, 32'h0000_0000);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));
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
        //Writing >> we do this before EN=1 to setup the slave selection early
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl_val});
        gm.apb_write(8'h14, {24'h0, ss_ctrl_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //SS_n pins must reflect SS_CTRL combinationally >> R20
        //we check the direct equation here instead of comparing with gm.SS_n
        if(tb_top.spi.ss_n !== expected_ss_n) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: SS_n equation mismatch. Expected=%b Observed=%b",
                     expected_ss_n, tb_top.spi.ss_n);
            sb.error_count = sb.error_count + 1;
        end
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_EN reg its address is 0x18
        //writing the initial mask before the transfer begins
        tb_top.u_apb_bfm.write_int_enable_reg({27'h0, initial_int_en});
        gm.apb_write(8'h18, {27'h0, initial_int_en});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));

        //explicit check >> with INT_STAT cleared, IRQ must still be 0 no matter what INT_EN is
        if(tb_top.spi.irq !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: IRQ pin should be 0 when INT_STAT is 0 even if INT_EN is written, observed=%b", tb_top.spi.irq);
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


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Setting up MISO for normal transfer so the golden model stays synchronized with the observed RX path
        //R16 is not checking RX_DATA itself, but this keeps the model clean when we pop RX_DATA later
        gm.set_miso_word(miso_word);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //TX_DATA reg its address is 0x08
        //pushing tx_data into the TX FIFO >> this starts the transfer instantly
        tb_top.u_apb_bfm.tx_data_reg(tx_data);
        gm.apb_write(8'h08, tx_data);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h08), .PWRITE(1'b1));
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //wait for the transfer to complete
        tb_top.u_apb_bfm.wait_transfer_done(sb.error_count);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_STAT reg its address is 0x1C
        //Read the asserted interrupts to verify status capture is NOT gated by INT_EN
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);

        captured_stat = rd[4:0];

        //explicit check >> even if initial_int_en was 0, TX_EMPTY (bit 0) and TRANSFER_DONE (bit 4) MUST be captured
        if((captured_stat & 5'h11) !== 5'h11) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: INT_STAT failed to capture events. Status capture must NOT be gated. observed=0x%02h", captured_stat);
            sb.error_count = sb.error_count + 1;
        end

        //explicit check >> IRQ must currently match the equation using initial_int_en
        expected_irq = |(captured_stat & initial_int_en);
        if(tb_top.spi.irq !== expected_irq) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: IRQ pin does not match |(INT_STAT & INT_EN). Expected=%b, observed=%b", expected_irq, tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end
        sb.check_irq(gm.IRQ, tb_top.spi.irq); //strategy 2
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Dynamically change INT_EN to final_int_en
        tb_top.u_apb_bfm.write_int_enable_reg({27'h0, final_int_en});
        gm.apb_write(8'h18, {27'h0, final_int_en});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));

        //explicit check >> IRQ must combinationally update to match the new INT_EN immediately
        expected_irq = |(captured_stat & final_int_en);
        if(tb_top.spi.irq !== expected_irq) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: IRQ pin failed to update combinationally after INT_EN write. Expected=%b, observed=%b", expected_irq, tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end
        sb.check_irq(gm.IRQ, tb_top.spi.irq); //strategy 2
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //RX_DATA reg its address is 0x0C
        //pop RX_DATA to keep the FIFO clean for the next iteration
        tb_top.u_apb_bfm.rx_data_reg(rd);
        expected = gm.apb_read(8'h0C);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h0C), .PWRITE(1'b0));

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //cleaning up >> write 1s to all bits to clear any remaining interrupts
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //explicit check >> after clearing INT_STAT, IRQ must be 0
        if(tb_top.spi.irq !== 1'b0) begin
            $display("[SCOREBOARD_ERROR] r16_irq_equation_test: IRQ pin failed to deassert after clearing INT_STAT, observed=%b", tb_top.spi.irq);
            sb.error_count = sb.error_count + 1;
        end

        //deassert SS_CTRL before the next iteration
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
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first we declare a handle from the transaction class in order to use randomization
        spi_txn t;
        int     seed;
        int     i;
        bit [4:0] random_init_en;
        bit [4:0] random_final_en;

        //printing a massage that indicates that this is test R16
        $display("[INFO] r16_irq_equation_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1


        //now we need to our 2 parts 
        //part 1 >> directed tests testing exact masking boundaries

        $display("[INFO] r16_irq_equation_test: directed test_1 >> fully masked during transfer, then enabled");
        check_irq_behavior(
            gm,
            sb,
            cov,
            .mode           (2'b00),
            .width          (2'b00),
            .clk_div        (16'h0002),
            .ss_ctrl_val    (8'b0000_0001),
            .tx_data        (32'hAAAA_AA55),
            .initial_int_en (5'b00000),      // fully masked -> IRQ=0
            .final_int_en   (5'b10000)       // enable TRANSFER_DONE -> IRQ goes 1
        );

        $display("[INFO] r16_irq_equation_test: directed test_2 >> fully enabled during transfer, then masked");
        check_irq_behavior(
            gm,
            sb,
            cov,
            .mode           (2'b01),
            .width          (2'b01),
            .clk_div        (16'h0004),
            .ss_ctrl_val    (8'b0000_0010),
            .tx_data        (32'hDEAD_BEEF),
            .initial_int_en (5'b11111),      // fully enabled -> IRQ=1
            .final_int_en   (5'b00000)       // fully masked -> IRQ goes 0
        );

        $display("[INFO] r16_irq_equation_test: directed test_3 >> enabling a bit that is NOT asserted");
        check_irq_behavior(
            gm,
            sb,
            cov,
            .mode           (2'b10),
            .width          (2'b10),
            .clk_div        (16'h0002),
            .ss_ctrl_val    (8'b0000_0100),
            .tx_data        (32'h1234_5678),
            .initial_int_en (5'b00000),      // fully masked -> IRQ=0
            .final_int_en   (5'b01010)       // enable RX_FULL and RX_OVF (which are 0) -> IRQ stays 0
        );


        //part 2 randomization >> 25 iterations to cover many other cases
        $display("[INFO] r16_irq_equation_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 25; i++) begin

            if (!t.randomize() with {
                // ss_en must be non-zero to enable a transfer
                ss_en inside {4'h1, 4'h2, 4'h4, 4'h8};
                ss_val == 4'h0;
                clk_div inside {[1:15]};
                loopback == 1'b0;
            }) begin
                $display("[SCOREBOARD_ERROR] r16_irq_equation_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            // randomize the INT_EN masks between 0 and 31 (5 bits)
            random_init_en  = $urandom_range(0, 31);
            random_final_en = $urandom_range(0, 31);

            $display("[INFO] r16_irq_equation_test: iter=%0d %s initial_int_en=0x%02h final_int_en=0x%02h", i, t.sprint(), random_init_en, random_final_en);

            //calling our helper
            check_irq_behavior(
                gm,
                sb,
                cov,
                .mode           (t.mode),
                .width          (t.width),
                .clk_div        (t.clk_div),
                .ss_ctrl_val    ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .tx_data        (t.tx_data),
                .initial_int_en (random_init_en),
                .final_int_en   (random_final_en)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r16_irq_equation_test");
        else
            $display("[TEST_FAILED] r16_irq_equation_test errors=%0d", sb.get_error_count());        

    endtask

endclass

`endif //R16_IRQ_EQUATION_TEST_SV
