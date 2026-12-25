`ifndef SPI_REF_MODEL_SV
`define SPI_REF_MODEL_SV

class golden_model;

    //1-parameters
    localparam CTRL_ADDR     = 8'h00;
    localparam STATUS_ADDR   = 8'h04;
    localparam TX_DATA_ADDR  = 8'h08; 
    localparam RX_DATA_ADDR  = 8'h0C;
    localparam CLK_DIV_ADDR  = 8'h10;
    localparam SS_CTRL_ADDR  = 8'h14;
    localparam INT_EN_ADDR   = 8'h18;
    localparam INT_STAT_ADDR = 8'h1C;
    localparam DELAY_ADDR    = 8'h20;
    localparam real PCLK_PERIOD = 10.0; // ns

    //2-properties
    bit PRESETn;
    bit PWRITE;
    logic [7:0] PADDR;
    logic [31:0] PWDATA;
    logic [31:0] PRDATA;
    bit PREADY;
    bit PSLVERR;
    bit SCLK;
    bit MOSI;
    bit MISO;
    logic [3:0] SS_n;
    bit IRQ;

    logic [31:0] CTRL,
            STATUS,
            TX_DATA, 
            RX_DATA,
            CLK_DIV,
            SS_CTRL,
            INT_EN,
            INT_STAT,
            DELAY;

    logic [31:0] tx_fifo[$];
    logic [31:0] rx_fifo[$];
    logic [31:0] miso_queue[$];

    bit prev_tx_empty;
    bit prev_rx_full;

    //RESET 
    function void reset();
        
        CTRL     = 32'h0000_0000;
        STATUS   = 32'h0000_0014; //initial tx empty , rx empty >> specs are wrong
        TX_DATA  = 32'h0000_0000;
        RX_DATA  = 32'h0000_0000;
        CLK_DIV  = 32'h0000_0000;
        SS_CTRL  = 32'h0000_0000;
        INT_EN   = 32'h0000_0000;
        INT_STAT = 32'h0000_0000;
        DELAY    = 32'h0000_0000;
        tx_fifo.delete();
        rx_fifo.delete();

        PREADY  = 1'b1;
        PSLVERR = 1'b0;

        SS_n = 4'hF;  // all slaves deasserted
        SCLK = 1'b0;  // CPOL=0 since CTRL resets to 0

        PRDATA = 32'h0000_0000;

        miso_queue.delete();

        prev_tx_empty = 1'b1;
        prev_rx_full  = 1'b0;

    endfunction

    function void set_miso_word(input logic [31:0] miso_word);
        miso_queue.push_back(miso_word);
    endfunction

    //APB_WRITE 
    function void apb_write(
        input logic [7:0]  addr,
        input logic [31:0] data
    );
        case(addr) //to see which addr to write in

            CTRL_ADDR : begin 
                bit old_en = CTRL[0]; 
                CTRL = data & 32'h0000_00FF; 
                if(old_en == 1 && CTRL[0] == 0) begin  
                    tx_fifo.delete();
                    rx_fifo.delete();
                end

                update_ss_n();
                if(STATUS[0] == 1'b0) SCLK = CTRL[3]; 
            end

            TX_DATA_ADDR : begin 
                if(CTRL[0] == 1) begin //enable = 1 start
                    if(tx_fifo.size() == 8) begin //tx_fifo full
                        STATUS[5]   = 1'b1; //TX_OVF = 1
                        INT_STAT[2] = 1'b1; //trigger TX_OVF interrupt 
                    end
                    else begin 
                        logic [31:0] masked_data;
                        if(CTRL[7:6] == 2'b00)      masked_data = data & 32'hFF;   //width = 8 bits 
                        else if(CTRL[7:6] == 2'b01) masked_data = data & 32'hFFFF; //width = 16 bits 
                        else                         masked_data = data;             //width = 32 bits
                        tx_fifo.push_back(masked_data);
                    end
                end
            end

            CLK_DIV_ADDR : CLK_DIV = data & 32'h0000_FFFF;
            SS_CTRL_ADDR : begin
                SS_CTRL = data & 32'h0000_00FF;
                update_ss_n();
            end
            INT_EN_ADDR  : INT_EN  = data & 32'h0000_001F;
            DELAY_ADDR   : DELAY   = data & 32'h0000_00FF;

            INT_STAT_ADDR : begin 
                INT_STAT = INT_STAT & (~data); //write 1 to clear

                if(data[2]) STATUS[5] = 1'b0; 
                if(data[3]) STATUS[6] = 1'b0; 

            end

        endcase

        status_and_iqr(); //update flags after any register change
        
    endfunction

    //APB_READ
    function logic [31:0] apb_read(  //function return logic [31:0] based on the addr 
        input logic [7:0] addr
    );
        logic [31:0] rdata;
        case(addr) 
            CTRL_ADDR     : rdata = CTRL;
            STATUS_ADDR   : rdata = STATUS;
            CLK_DIV_ADDR  : rdata = CLK_DIV;
            SS_CTRL_ADDR  : rdata = SS_CTRL;
            INT_EN_ADDR   : rdata = INT_EN;
            INT_STAT_ADDR : rdata = INT_STAT;
            DELAY_ADDR    : rdata = DELAY;
            RX_DATA_ADDR  : begin 
                if(rx_fifo.size() != 0) begin //if rx not empty 
                    rdata = rx_fifo.pop_front(); 
                    status_and_iqr(); //update the flags
                end
                else rdata = 32'h0000_0000;
            end
            default : rdata = 32'h0000_0000; // reserved addresses >= 0x24 return 0
        endcase

        PRDATA = rdata;
        return rdata;

    endfunction

    //SPI_CORE 
    task spi_core();
        forever begin 
            wait (CTRL[0] == 1 
            && CTRL[1] == 1 
            && tx_fifo.size() != 0 
            && SS_CTRL != 0); 
            begin 
                logic [31:0] tx_data_word;
                logic [31:0] rx_data_word;
                int          width_bits;
                time         bit_time;
                time         total_time;
                logic [1:0] latched_width    = CTRL[7:6];
                logic       latched_lsb_first = CTRL[4];
                logic [1:0] latched_mode     = CTRL[3:2];
                logic [15:0] latched_div     = CLK_DIV[15:0];

                if(latched_width == 2'b00)      width_bits = 8;
                else if(latched_width == 2'b01) width_bits = 16;
                else                            width_bits = 32;

                tx_data_word = tx_fifo.pop_front();
                STATUS[0] = 1'b1; //busy
                status_and_iqr(); 

                bit_time   = (latched_div + 1) * PCLK_PERIOD * 1ns;
                total_time = width_bits * 2 * bit_time;

                #(total_time);

                //handle loopback 
                if(CTRL[5] == 1'b1) begin //loopback enabled
                    rx_data_word = tx_data_word; 
                end
                else begin
                    if(miso_queue.size() != 0) begin
                        rx_data_word = miso_queue.pop_front();
                        if(latched_width == 2'b00)      rx_data_word = rx_data_word & 32'hFF;
                        else if(latched_width == 2'b01) rx_data_word = rx_data_word & 32'hFFFF;
                    end
                    else begin
                        rx_data_word = 32'h0000_0000;
                        $display("[GOLDEN_MODEL_WARNING] miso_queue empty during non-loopback transfer - did you call set_miso_word()?");
                    end
                end

                //push to rx_fifo or trigger RX_OVF
                if(rx_fifo.size() == 8) begin 
                    STATUS[6]   = 1'b1; //RX_OVF = 1
                    INT_STAT[3] = 1'b1; 
                end
                else rx_fifo.push_back(rx_data_word); 

                INT_STAT[4] = 1'b1; //transfer done 

                //handle delay 
                if(DELAY > 0 && tx_fifo.size() != 0) begin 
                    #(DELAY * bit_time);
                end

                STATUS[0] = 1'b0; //clear busy after transfer and delay 

                status_and_iqr();
            end
        end
    endtask

    function void status_and_iqr();

        STATUS[1] = (tx_fifo.size() == 8); //tx_full
        STATUS[2] = (tx_fifo.size() == 0); //tx_empty 
        STATUS[3] = (rx_fifo.size() == 8); //rx_full
        STATUS[4] = (rx_fifo.size() == 0); //rx_empty

        if(STATUS[2] && !prev_tx_empty) INT_STAT[0] = 1'b1; //tx_empty triggers int_stat[0] on rising edge only
        if(STATUS[3] && !prev_rx_full)  INT_STAT[1] = 1'b1; //rx_full triggers int_stat[1] on rising edge only
        prev_tx_empty = STATUS[2]; 
        prev_rx_full  = STATUS[3]; 

        IRQ = |(INT_STAT & INT_EN);

        update_ss_n();

        if(STATUS[0] == 1'b0) SCLK = CTRL[3]; //drive SCLK to CPOL idle level when not transferring

    endfunction

    function void update_ss_n();
        if(CTRL[0] == 1'b0) begin //EN=0, force all SS_n high (deasserted)
            SS_n = 4'hF;
        end
        else begin //EN=1, drive per SS_CTRL
            for(int i = 0; i < 4; i++) begin
                SS_n[i] = !SS_CTRL[i] | SS_CTRL[i+4]; // !SS_EN[i] | SS_VAL[i]
            end
        end
    endfunction

endclass

`endif // SPI_REF_MODEL_SV