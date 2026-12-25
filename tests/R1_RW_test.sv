`ifndef R1_RW_TEST_SV
`define R1_RW_TEST_SV

//this test doesn't do transfer function its only concern is about testing the R/W regs 
//so we will write a well know data in each reg and then we will read it and compare it with the golden model
//no transfer will happen as the TX FIFO is empty but we will keep the SS_n = 1111 and we will do this by making the SS_en = 0000
//We will have 2 parts >> part 1 : direct corner cases, part 2 : randomizing

//creating a class for the test
class r1_rw_test;


    //first we will use a helper task that write in registers and readback and compare
    static task write_read_check_all(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov,
        input bit [7:0]     ctrl_val, // full ctrl byte
        input bit [15:0]    clk_div,  // clk_div value
        input bit [7:0]     ss_ctrl,  // [7:4]=ss_val [3:0]=ss_en >> we will keep the ss_en = 0000
        input bit [4:0]     int_en,   // INT_EN value
        input bit [7:0]     delay_val // delay value
    );

        //2 variables to store the values from the dut and golden model
        bit [31:0] rd;
        bit [31:0] expected;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //Writing in the CTRL reg 0x00 address
        tb_top.u_apb_bfm.write_ctrl_reg({24'b0, ctrl_val}); // writning in the ctrl reg
        gm.apb_write(8'h00, {24'b0, ctrl_val}); //sending the same data to the goledn model
        //we must sample the reg access as we write in the ctrl reg
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b1));

        //reading from the ctrl and compare
        //reading the CTRL reg 0x00 address
        tb_top.u_apb_bfm.read_ctrl_reg(rd); // read from the dut
        expected = gm.apb_read(8'h00); // the predection is 0x00 / the reading and writing from or to the dut must be sync with the golden
        //we must sample the reg access as we read from the dut
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h00), .PWRITE(1'b0));
        //then we check using the scoreboard
        sb.check_apb_read(8'h00, expected, rd); // this task takes the 2 outputs and the address and it checks them
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //CLK_DIV reg its address is 0x10
        //writing in the clk_div reg
        tb_top.u_apb_bfm.write_clk_divider_reg({16'b0, clk_div});
        gm.apb_write(8'h10, {16'b0, clk_div}); //at the same time typing in the golden model
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b1));

        //reading from the clk_div and compare
        tb_top.u_apb_bfm.read_clk_divider_reg(rd);
        expected = gm.apb_read(8'h10);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h10), .PWRITE(1'b0));
        sb.check_apb_read(8'h10, expected, rd);    
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////   
        //SS_CTRL reg its address is 0x14 
        //Writing
        tb_top.u_apb_bfm.write_ss_ctrl_reg({24'h0, ss_ctrl});
        gm.apb_write(8'h14, {24'h0, ss_ctrl});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b1));

        //reading and check
        tb_top.u_apb_bfm.read_ss_ctrl_reg(rd);
        expected = gm.apb_read(8'h14);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h14), .PWRITE(1'b0));
        sb.check_apb_read(8'h14, expected, rd);

        // SS_n pins must reflect SS_CTRL combinationally >> R20 we need to make sure that the SS_n has been calculated correctly
        sb.check_ss_n(gm.SS_n, tb_top.spi.ss_n);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////

        
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_EN reg and its address is 0x18
        //writing 
        tb_top.u_apb_bfm.write_int_enable_reg({27'h0, int_en});
        gm.apb_write(8'h18, {27'h0, int_en});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b1));

        //reading
        tb_top.u_apb_bfm.read_int_enable_reg(rd);
        expected = gm.apb_read(8'h18);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h18), .PWRITE(1'b0));
        sb.check_apb_read(8'h18, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //INT_STAT reg and its address is 0x1C >> W1C register 
        // no transfer events fired so INT_STAT is always 0 throughout this test 
        // writing 0x1F tries to clear all bits and as they are already 0 so they will stay 0
        // by this the register is readable and W1C write is working correctly
        //writing
        tb_top.u_apb_bfm.write_int_stat_reg(32'h0000_001F);
        gm.apb_write(8'h1C, 32'h0000_001F);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b1));

        //reading
        tb_top.u_apb_bfm.read_int_stat_reg(rd);
        expected = gm.apb_read(8'h1C);    // should be always 0x00
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h1C), .PWRITE(1'b0));
        sb.check_apb_read(8'h1C, expected, rd);
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        //DELAY reg and its address is 0x20
        //writing
        tb_top.u_apb_bfm.write_delay_reg({24'h0, delay_val});
        gm.apb_write(8'h20, {24'h0, delay_val});
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b1));

        //reading
        tb_top.u_apb_bfm.read_delay_reg(rd);
        expected = gm.apb_read(8'h20);
        cov.sample_cg_reg_access(.PRESETn(1'b1), .PADDR(8'h20), .PWRITE(1'b0));
        sb.check_apb_read(8'h20, expected, rd);

        // IRQ must be 0 as there's no transfer in this task >> we need to check that the IRQ has been calculated correctly
        sb.check_irq(gm.IRQ, tb_top.spi.irq);//strategy 2
        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////


    endtask


    //the main class that we will run and use the helper class
    static task run(
        ref golden_model    gm,
        ref spi_scoreboard  sb,
        ref spi_coverage    cov
    );

        //first we declare a handle from the transaction class in order to use randomization
        spi_txn t;
        int     seed;
        int     i;
        bit [7:0] ctrl_word; // we will build it using t fields

        //printing a massage that indicates that this is test 2
        $display("[INFO] r1_rw_test is starting");

        //reset the golden model so we sync it with the dut as the_top resets the dut
        gm.reset();
        //samples the reseting for the register acessing
        cov.sample_cg_reg_access(.PRESETn(1'b0), .PADDR(8'h00), .PWRITE(1'b0)); // we don't care about the value of the adderss or the PWRITE unless the PRESETn = 1
        
        //now we need to our 2 parts 
        //part 1
        //we will send 4 patterns to test the corner cases >> 1- alternating bits , 2- alternating in oppiste , 3- max , 4- min. However, the EN of the ctrl_val will always be 1 and also the master and the ss_en will stay = 0000

        $display("[INFO] r1_rw_test: directed test_1 >> alternating 0101");
        write_read_check_all(
            gm,
            sb,
            cov,
            .ctrl_val  (8'b01_0_1_01_1_1), // width=01 lb=0 lsb=1 mode=01 mstr=1 en=1
            .clk_div   (16'h5555),
            .ss_ctrl   (8'b0101_0000),      // ss_val=0101 ss_en=0000
            .int_en    (5'b10101),
            .delay_val (8'h55)
        );

        $display("[INFO] r1_rw_test: directed test_2 >> alternating 1010");
        write_read_check_all(
            gm, 
            sb, 
            cov,
            .ctrl_val  (8'b10_1_0_10_1_1), // width=10 lb=1 lsb=0 mode=10 mstr=1 en=1
            .clk_div   (16'hAAAA),
            .ss_ctrl   (8'b1010_0000),      // ss_val=1010 ss_en=0000
            .int_en    (5'b01010),
            .delay_val (8'hAA)
        );

        $display("[INFO] r1_rw_test: directed test_3 >> max values that can be set");
        write_read_check_all(
            gm, 
            sb, 
            cov,
            .ctrl_val  (8'b10_1_1_11_1_1), // width=10 lb=1 lsb=1 mode=11 mstr=1 en=1
            .clk_div   (16'hFFFF),
            .ss_ctrl   (8'b1111_0000),      // ss_val=1111 ss_en=0000
            .int_en    (5'b11111),
            .delay_val (8'hFF)
        );

        $display("[INFO] r1_rw_test: directed test_4 >> minimum values that can be set without reset");
        write_read_check_all(
            gm, 
            sb, 
            cov,
            .ctrl_val  (8'b00_0_0_00_1_1), // width=00 lb=0 lsb=0 mode=00 mstr=1 en=1
            .clk_div   (16'h0001),
            .ss_ctrl   (8'b0000_0000),      // ss_val=0 ss_en=0
            .int_en    (5'b00001),
            .delay_val (8'h01)
        );    

        //part 2 randomization >> 25 iterations to cover many other cases
        $display("[INFO] r1_rw_test: starting random testing");

        t = new();
        if ($value$plusargs("SEED=%d", seed)) t.srandom(seed);

        for (i = 0; i < 25; i++) begin

            if (!t.randomize() with {
                // we have a constraint on the width to make it legal
                // we will keep ss_en = 0
                ss_en == 4'h0;
                // make the clk_div reasonable to keep simulation fast the full range and other cases will be handled later
                clk_div inside {[0:31]};
            }) begin
                $display("[SCOREBOARD_ERROR] r1_rw_test: randomization failed at iter=%0d", i);
                sb.error_count++;
                break;
            end

            $display("[INFO] r1_rw_test: iter=%0d %s", i, t.sprint());

            //CTRL byte from spi_txn fields
            ctrl_word = {t.width,     // [7:6]
                         t.loopback,  // [5]
                         t.lsb_first, // [4]
                         t.mode,      // [3:2]
                         1'b1,        // [1] MSTR=1 forced
                         1'b1};       // [0] EN=1 forced

            //calling our helper
            write_read_check_all(
                gm,
                sb, 
                cov,
                .ctrl_val  (ctrl_word),
                .clk_div   (t.clk_div),
                .ss_ctrl   ({t.ss_val, t.ss_en}), // [7:4]=ss_val [3:0]=ss_en
                .int_en    (5'h1F),                // enable all for readback check
                .delay_val (t.delay_cfg)
            );

        end

        //After we checked all the cases >> report back
        if(sb.get_error_count() == 0)
            $display("[TEST_PASSED] r1_rw_test");
        else
            $display("[TEST_FAILED] r1_rw_test errors=%0d", sb.get_error_count());        
    
    endtask

endclass

`endif //R1_RW_TEST_SV