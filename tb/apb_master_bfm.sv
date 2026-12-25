`ifndef APB_MASTER_BFM_SV
`define APB_MASTER_BFM_SV
`timescale 1ns/1ps

module apb_master_bfm (apb_if.master apb);

    // Register offsets
    localparam [7:0] CTRL     = 8'h00;
    localparam [7:0] STATUS   = 8'h04;
    localparam [7:0] TX_DATA  = 8'h08;
    localparam [7:0] RX_DATA  = 8'h0C;
    localparam [7:0] CLK_DIV  = 8'h10;
    localparam [7:0] SS_CTRL  = 8'h14;
    localparam [7:0] INT_EN   = 8'h18;
    localparam [7:0] INT_STAT = 8'h1C;
    localparam [7:0] DELAY    = 8'h20;


    initial begin
        apb.cb_master.psel    <= 1'b0;
        apb.cb_master.penable <= 1'b0;
        apb.cb_master.pwrite  <= 1'b0;
        apb.cb_master.paddr   <= '0;
        apb.cb_master.pwdata  <= '0;
    end


    // Generic APB write
    task automatic apb_write(input [7:0] addr, input [31:0] data);
        @(apb.cb_master);
        apb.cb_master.psel    <= 1'b1;
        apb.cb_master.penable <= 1'b0;
        apb.cb_master.pwrite  <= 1'b1;
        apb.cb_master.paddr   <= addr;
        apb.cb_master.pwdata  <= data;

        @(apb.cb_master);
        apb.cb_master.penable <= 1'b1;

        do @(apb.cb_master); while (!apb.cb_master.pready);

        apb.cb_master.psel    <= 1'b0;
        apb.cb_master.penable <= 1'b0;
        apb.cb_master.pwrite  <= 1'b0;
    endtask


    // Generic APB read
    task automatic apb_read(input [7:0] addr, output [31:0] data);
        @(apb.cb_master);
        apb.cb_master.psel    <= 1'b1;
        apb.cb_master.penable <= 1'b0;
        apb.cb_master.pwrite  <= 1'b0;
        apb.cb_master.paddr   <= addr;

        @(apb.cb_master);
        apb.cb_master.penable <= 1'b1;

        do @(apb.cb_master); while (!apb.cb_master.pready);

        data = apb.cb_master.prdata;

        apb.cb_master.psel    <= 1'b0;
        apb.cb_master.penable <= 1'b0;
    endtask


    // Configure Write CTRL register
    task automatic write_ctrl_reg(input [31:0] data);
        logic [31:0] ctrl_val;
        ctrl_val      = 32'd0;
        ctrl_val[0]   = data[0];    //en
        ctrl_val[1]   = data[1];    //mstr
        ctrl_val[3:2] = data[3:2];  //mode
        ctrl_val[4]   = data[4];    //lsb_first
        ctrl_val[5]   = data[5];    //loopback
        ctrl_val[7:6] = data[7:6];  //width
        apb_write(CTRL, ctrl_val);
    endtask


    // Configure Read CTRL register
    task automatic read_ctrl_reg(output [31:0] data);
        logic [31:0] ctrl_val;
        apb_read(CTRL, ctrl_val);
        data = {24'd0, ctrl_val[7:0]}; // to make sure that the reserved bits = 0
    endtask


    // Read STATUS
    task automatic status_reg(output [31:0] status);
        apb_read(STATUS, status);
    endtask


    // Transmit FIFO Push (Write Only)
    task automatic tx_data_reg(input [31:0] data);
        apb_write(TX_DATA, data);
    endtask


    // Receive FIFO Pop (Read Only)
    task automatic rx_data_reg(output [31:0] data);
        apb_read(RX_DATA, data);
    endtask


    // Configure Write Clock Divider
    task automatic write_clk_divider_reg(input [31:0] data);
        apb_write(CLK_DIV, {16'd0, data[15:0]});
    endtask

    // Configure Read Clock Divider
    task automatic read_clk_divider_reg(output [31:0] data);
        logic [31:0] temp_clk_div;
        apb_read(CLK_DIV, temp_clk_div);
        data = {16'd0, temp_clk_div[15:0]}; // to make sure that the reserved bits = 0
    endtask


    // Configure Write Slave Select
    task automatic write_ss_ctrl_reg(input [31:0] data);
        logic [31:0] ss_cfg = 32'd0;
        ss_cfg[3:0] = data[3:0];    //ss_en
        ss_cfg[7:4] = data[7:4];    //ss_val
        apb_write(SS_CTRL, ss_cfg);
    endtask


    // Configure Read Slave Select
    task automatic read_ss_ctrl_reg(output [31:0] data);
        logic [31:0] ss_cfg;
        apb_read(SS_CTRL, ss_cfg);
        data = {24'd0, ss_cfg[7:0]}; // to make sure that the reserved bits = 0
    endtask


    // Interrupts Status Write
    task automatic write_int_stat_reg(input [31:0] data);
        apb_write(INT_STAT, {27'd0, data[4:0]});
    endtask

    // Interrupts Status Read
    task automatic read_int_stat_reg(output [31:0] data);
        logic [31:0] int_stat;
        apb_read(INT_STAT, int_stat);
        data = {27'd0, int_stat[4:0]};
    endtask


    // Interrupts Enable Write
    task automatic write_int_enable_reg(input [31:0] data);
        apb_write(INT_EN, {27'd0, data[4:0]});
    endtask


    // Interrupts Enable Read
    task automatic read_int_enable_reg(output [31:0] data);
        logic [31:0] int_en;
        apb_read(INT_EN, int_en);
        data = {27'd0, int_en[4:0]};
    endtask


    // Configure Delay Write
    task automatic write_delay_reg(input [31:0] data);
        apb_write(DELAY, {24'd0, data[7:0]});
    endtask


    // Configure Delay Read
    task automatic read_delay_reg(output [31:0] data);
        logic [31:0] delay_val;
        apb_read(DELAY, delay_val);
        data = {24'd0, delay_val[7:0]};
    endtask

    task automatic wait_transfer_done(ref int error_count, input int timeout_cycles = 5000);
        logic [31:0] status_val;
        int count = 0;
        do begin
            apb_read(STATUS, status_val);
            count++;
            if (count >= timeout_cycles) begin
                $display("[SCOREBOARD_ERROR] wait_transfer_done: TIMEOUT after %0d polls - DUT may be hung",
                         timeout_cycles);
                error_count++;
                return;
            end
        end while (status_val[0] == 1'b1 || status_val[2] == 1'b0);
        // exits when BUSY=0 (bit0) AND TX_EMPTY=1 (bit2)
    endtask

    task automatic idle_bus();
        @(apb.cb_master);
        apb.cb_master.psel    <= 1'b0;
        apb.cb_master.penable <= 1'b0;
        apb.cb_master.pwrite  <= 1'b0;
        apb.cb_master.paddr   <= '0;
        apb.cb_master.pwdata  <= '0;
    endtask

endmodule

`endif