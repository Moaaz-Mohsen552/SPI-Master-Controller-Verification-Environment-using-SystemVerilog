`ifndef SPI_SLAVE_BFM_SV
`define SPI_SLAVE_BFM_SV

`timescale 1ns/1ps

module spi_slave_bfm (
    spi_if.slave spi,
    input logic PRESETn,

    input  logic [1:0] mode,       // {CPOL, CPHA}
    input  logic        lsb_first,
    input  logic [1:0]  width,      // 00=8b 01=16b 10=32b >> must match CTRL[7:6]

    mailbox #(logic [31:0]) mbox_to_scoreboard
);


    // Internal Storage

    logic [31:0] miso_tx_queue[$];

    logic [31:0] current_miso_word;
    logic [31:0] current_mosi_word; 

    int rx_bit_cnt; 
    int tx_bit_cnt; 
    bit sclk_changed;

    wire cpol = mode[1];
    wire cpha = mode[0];

    wire ss_active = (spi.ss_n != 4'hF);

    int width_bits;
    always_comb begin
        case (width)
            2'b00:   width_bits = 8;
            2'b01:   width_bits = 16;
            2'b10:   width_bits = 32;
            default: width_bits = 8;
        endcase
    end

    // Tasks

    task automatic load_miso_data(input logic [31:0] data_word);
        miso_tx_queue.push_back(data_word);
    endtask

    task automatic clear_miso_queue();
        miso_tx_queue.delete();
    endtask

   
    // Helper Functions

    function automatic bit is_sample_edge(bit sclk_level);
        case ({cpol, cpha})
            2'b00: is_sample_edge = (sclk_level == 1'b1); 
            2'b01: is_sample_edge = (sclk_level == 1'b0); 
            2'b10: is_sample_edge = (sclk_level == 1'b0); 
            2'b11: is_sample_edge = (sclk_level == 1'b1); 
        endcase
    endfunction

    function automatic bit is_drive_edge(bit sclk_level);
        case ({cpol, cpha})
            2'b00: is_drive_edge = (sclk_level == 1'b0); 
            2'b01: is_drive_edge = (sclk_level == 1'b1); 
            2'b10: is_drive_edge = (sclk_level == 1'b1); 
            2'b11: is_drive_edge = (sclk_level == 1'b0); 
        endcase
    endfunction


    logic sclk_q;
    logic ss_active_q;

    always @(posedge spi.pclk or negedge PRESETn) begin
        if (!PRESETn) begin
            rx_bit_cnt        <= 0;
            tx_bit_cnt        <= 0;
            current_mosi_word <= 32'h0000_0000;
            current_miso_word <= 32'hFFFF_FFFF;
            spi.cb_slave.miso <= 1'b0;
            sclk_q            <= cpol;
            ss_active_q       <= 1'b0;
        end else begin
            sclk_q      <= spi.sclk;
            ss_active_q <= ss_active;

            // Detect assertions / start of frame (Falling edge of SS_n)
            if (ss_active && !ss_active_q) begin
                rx_bit_cnt        <= 0;
                tx_bit_cnt        <= 0;
                current_mosi_word <= 32'h0000_0000;
                
                if (miso_tx_queue.size() > 0)
                    current_miso_word = miso_tx_queue.pop_front();
                else
                    current_miso_word = 32'hFFFF_FFFF;

                // For CPHA=0, the first bit must be driven immediately on chip select
                if (cpha == 1'b0) begin
                    spi.cb_slave.miso <= lsb_first ? current_miso_word[0] : current_miso_word[width_bits - 1];
                end else begin
                    spi.cb_slave.miso <= 1'b0; 
                end
            end

            if (!ss_active) begin
                rx_bit_cnt <= 0;
                tx_bit_cnt <= 0;
            end else begin
                
                sclk_changed = (spi.sclk !== sclk_q);
                
                if (sclk_changed) begin
                    

                    if (is_sample_edge(spi.sclk)) begin

                        if (lsb_first)
                            current_mosi_word[rx_bit_cnt] <= spi.cb_slave.mosi;
                        else
                            current_mosi_word[width_bits - 1 - rx_bit_cnt] <= spi.cb_slave.mosi;

                        if (rx_bit_cnt == width_bits - 1) begin
                            logic [31:0] full_word;
                            rx_bit_cnt <= 0;
                            
                            full_word = current_mosi_word;
                            if (lsb_first)
                                full_word[width_bits - 1] = spi.cb_slave.mosi;
                            else
                                full_word[0] = spi.cb_slave.mosi;
                                
                            if (mbox_to_scoreboard != null) begin
                                mbox_to_scoreboard.put(full_word);
                            end
                        end else begin
                            rx_bit_cnt <= rx_bit_cnt + 1;
                        end
                    end

                    if (is_drive_edge(spi.sclk)) begin
                        int tx_index;
                        
                        if (lsb_first)
                            tx_index = tx_bit_cnt;
                        else
                            tx_index = width_bits - 1 - tx_bit_cnt;

                        spi.cb_slave.miso <= current_miso_word[tx_index];

                        if (tx_bit_cnt == width_bits - 1) begin
                            tx_bit_cnt = 0;
                            if (miso_tx_queue.size() > 0)
                                current_miso_word = miso_tx_queue.pop_front();
                            else
                                current_miso_word = 32'hFFFF_FFFF;
                        end else begin
                            tx_bit_cnt = tx_bit_cnt + 1;
                        end
                    end
                    
                end
            end
        end
    end

endmodule
`endif