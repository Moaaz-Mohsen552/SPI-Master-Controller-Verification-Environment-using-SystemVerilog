`ifndef SPI_COVERAGE_SV
`define SPI_COVERAGE_SV

class spi_coverage;

    //enums
    //enum for the interrupt covergroup that will be handled by the monitor in tht tb_top
    typedef enum bit [1:0] {
        IQR_ASSERTED    = 2'b00, //int_state = 1 , int_en = 1 , IQR = 1
        IQR_W1C         = 2'b01, //writing one >> 1 goes 0
        IQR_MASKED      = 2'b10, //int_state = 1 , int_en = 0 , IQR = 0
        IQR_W0_NO_EFF   = 2'b11 //writing zero >> no effect
    } irq_scenario_e;

    //enum for the reg_access covergroup that will be handled by the monitor in tht tb_top
    typedef enum bit [1:0] {
        REG_RESET       = 2'b00, // observed after the PRESETn
        REG_WRITTEN      = 2'b01, // APB write happened to a certain reg
        REG_READ_BACK   = 2'b10 // APB read happend to a certain reg
    } reg_access_e;

    //fields
    bit [1:0] cv_mode;
    bit       cv_lsb_first;
    bit [1:0] cv_width;
    bit        cv_en; // CTRL enable
    bit [15:0] cv_clk_div;
    bit [7:0]  cv_delay;
    bit [31:0] cv_tx_data;
    bit        cv_loopback;
    
    //defining a 8 it variable representing the ss_selection
    bit [7:0]  cv_ss_sel; // it's value >> {ss_val[7:4],ss_en[3:0]}
    //bit [3:0]  cv_ss_en;
    //bit [3:0]  cv_ss_val;
    
    //declare the status of the FIFOS 
    bit [3:0]  cv_tx_fifo_status; // will be loaded with tx_fifo_status which will be loaded by the golden model
    bit [3:0]  cv_rx_fifo_status; // Same thing

    //handling the intertupt coverage all secearios
    irq_scenario_e cv_irq_tx_empty;
    irq_scenario_e cv_irq_rx_full;
    irq_scenario_e cv_irq_tx_ovf;
    irq_scenario_e cv_irq_rx_ovf;
    irq_scenario_e cv_irq_transfer_done;

    //handling the reg_access
    reg_access_e cv_reg_ctrl;
    reg_access_e cv_reg_status;    // read-only  >> only RESET + READ_BACK
    reg_access_e cv_reg_tx_data;   // write-only >> only WRITTEN
    reg_access_e cv_reg_rx_data;   // read-only  >> only READ_BACK
    reg_access_e cv_reg_clk_div;
    reg_access_e cv_reg_ss_ctrl;
    reg_access_e cv_reg_int_en;
    reg_access_e cv_reg_int_stat;  // W1C register >> WRITTEN means a W1C write
    reg_access_e cv_reg_delay;


    //the config covergroup will be used in the tests
    covergroup cg_config;
        option.per_instance = 1;
        cp_mode : coverpoint cv_mode  {
            bins modes[] = {[0:3]};
        }
        cp_first : coverpoint cv_lsb_first {
            bins msb_first = {0};
            bins lsb_first = {1};
        }
        cp_width : coverpoint cv_width {
            bins w8  = {2'b00};
            bins w16 = {2'b01};
            bins w32 = {2'b10};
        }
        cp_clk_div  : coverpoint cv_clk_div {
            //bins fastest = {0};
            //bins mid = {[1:10]};
            //bins slow = {[11:255]};
            // The specs want a corner cases and a random range
            bins clk_div_corners[] = {0, 1, 2, 3, 255, 1024, 65535}; // This will create a bin for each number
            bins clk_div_random    = default; // Catches any random value
        }
        cp_loop_back : coverpoint cv_loopback {
            bins normal_operation = {0};
            bins loopback_en =      {1};
        }
        cp_en   : coverpoint cv_en {
            bins chip_off = {0};
            bins chip_on  = {1};
        }
        cp_ss_selection : coverpoint cv_ss_sel {
            bins slave_0 = {8'h01};
            bins slave_1 = {8'h02};
            bins slave_2 = {8'h04};
            bins slave_3 = {8'h08};
        }
        cp_tx_fifo_status   : coverpoint cv_tx_fifo_status {
            bins empty = {0};
            bins one   = {1};
            bins mid   = {4};
            bins seven = {7};
            bins full  = {8};
        }
        cp_rx_fifo_status   : coverpoint cv_rx_fifo_status {
            bins empty = {0};
            bins one   = {1};
            bins mid   = {4};
            bins seven = {7};
            bins full  = {8};
        }
        cp_delay    : coverpoint cv_delay{
            bins zero = {0};
            bins one  = {1};
            bins high = {[128:255]}; //All high values share the same bin
        }

        //cross coverage section
        cx_mode_width_lsb_msb   : cross cp_mode, cp_width, cp_first; //24 bins (make sure that each mode transfered each possible width with lsb first and with msb first)
        cx_width_all_speeds     : cross cp_width, cp_clk_div; // making sure that we can send any width with different speeds
        cx_loop_width           : cross cp_loop_back, cp_width{
            ignore_bins normal_crossing = binsof(cp_loop_back.normal_operation);
        } //making sure that a loopback transfer happened at least once for every width
    endgroup

    //Another coverage group as the interrupt happens at a different time not in the begining and will be used in the tb_top >> different sampling time = different coverage group + different sampling task
    covergroup cg_interrupt;
        option.per_instance = 1;

        cp_irq_tx_empty : coverpoint cv_irq_tx_empty {
            bins asserted   = {IQR_ASSERTED};
            bins w1c        = {IQR_W1C};
            bins masked     = {IQR_MASKED};
            bins w0_no_eff  = {IQR_W0_NO_EFF};
        }
        cp_irq_rx_full : coverpoint cv_irq_rx_full {
            bins asserted   = {IQR_ASSERTED};
            bins w1c        = {IQR_W1C};
            bins masked     = {IQR_MASKED};
            bins w0_no_eff  = {IQR_W0_NO_EFF};
        }
        cp_irq_tx_ovf : coverpoint cv_irq_tx_ovf {
            bins asserted   = {IQR_ASSERTED};
            bins w1c        = {IQR_W1C};
            bins masked     = {IQR_MASKED};
            bins w0_no_eff  = {IQR_W0_NO_EFF};
        }
        cp_irq_rx_ovf : coverpoint cv_irq_rx_ovf {
            bins asserted   = {IQR_ASSERTED};
            bins w1c        = {IQR_W1C};
            bins masked     = {IQR_MASKED};
            bins w0_no_eff  = {IQR_W0_NO_EFF};
        }
        cp_irq_transfer_done : coverpoint cv_irq_transfer_done {
            bins asserted   = {IQR_ASSERTED};
            bins w1c        = {IQR_W1C};
            bins masked     = {IQR_MASKED};
            bins w0_no_eff  = {IQR_W0_NO_EFF};
        }

    endgroup

    //Another covergroup that will handle the reg_access in the tb
    covergroup cg_reg_access;
        option.per_instance = 1;

    // 0x00 CTRL >> read and write
    cp_reg_ctrl : coverpoint cv_reg_ctrl {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};
        bins readbk  = {REG_READ_BACK};
    }

    // 0x04 STATUS >> read only can't write, so no written bin
    cp_reg_status : coverpoint cv_reg_status {
        bins reset  = {REG_RESET};
        bins readbk = {REG_READ_BACK};
    }

    // 0x08 TX_DATA >> write only 
    cp_reg_tx_data : coverpoint cv_reg_tx_data {
        bins written = {REG_WRITTEN};
    }

    // 0x0C RX_DATA >> read-only writes ignored
    cp_reg_rx_data : coverpoint cv_reg_rx_data {
        bins readbk = {REG_READ_BACK};
    }

    // 0x10 CLK_DIV >> read and write
    cp_reg_clk_div : coverpoint cv_reg_clk_div {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};
        bins readbk  = {REG_READ_BACK};
    }

    // 0x14 SS_CTRL >> read and write
    cp_reg_ss_ctrl : coverpoint cv_reg_ss_ctrl {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};
        bins readbk  = {REG_READ_BACK};
    }

    // 0x18 INT_EN >> read and write
    cp_reg_int_en : coverpoint cv_reg_int_en {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};
        bins readbk  = {REG_READ_BACK};
    }

    // 0x1C INT_STAT >> W1C written means a W1C write happened
    cp_reg_int_stat : coverpoint cv_reg_int_stat {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};  // a W1C write
        bins readbk  = {REG_READ_BACK};
    }

    // 0x20 DELAY >> read and write
    cp_reg_delay : coverpoint cv_reg_delay {
        bins reset   = {REG_RESET};
        bins written = {REG_WRITTEN};
        bins readbk  = {REG_READ_BACK};
    }

    endgroup

    function new();
        cg_config       = new();
        cg_interrupt    = new();
        cg_reg_access   = new();
    endfunction

    // Task to sample the environment configs will be called in every test after using the fn write of the APB
    task sample_cg_config(
        input bit [1:0] mode,
        input bit       lsb_first,
        input bit [1:0] width,
        input bit [15:0] clk_div,
        input bit loopback,
        input bit en,
        input bit [7:0] ss_sel,
        input bit [3:0] tx_fifo_status,
        input bit [3:0] rx_fifo_status,
        input bit [7:0] delay
    );

        cv_mode             = mode;
        cv_lsb_first        = lsb_first;
        cv_width            = width;
        //Added
        cv_clk_div          = clk_div;
        cv_loopback         = loopback;
        cv_en               = en;
        cv_ss_sel           = ss_sel;
        cv_tx_fifo_status   = tx_fifo_status;
        cv_rx_fifo_status   = rx_fifo_status;
        cv_delay            = delay; 
        cg_config.sample();

    endtask

    // Task to sample the interrupt will be called in the tb_top
    task sample_cg_interrupt(
        input irq_scenario_e tx_empty,
        input irq_scenario_e rx_full,
        input irq_scenario_e tx_ovf,
        input irq_scenario_e rx_ovf,
        input irq_scenario_e transfer_done            
    );

        cv_irq_tx_empty         = tx_empty;
        cv_irq_rx_full          = rx_full;
        cv_irq_tx_ovf           = tx_ovf;
        cv_irq_rx_ovf           = rx_ovf;
        cv_irq_transfer_done    = transfer_done;

        cg_interrupt.sample();
    endtask

    task sample_cg_reg_access(
        input bit PRESETn,
        input bit [7:0] PADDR, //PADDR - which register
        input bit PWRITE
    );

        if(~PRESETn) begin
            cv_reg_ctrl     = REG_RESET;
            cv_reg_status   = REG_RESET;
            cv_reg_clk_div  = REG_RESET;
            cv_reg_ss_ctrl  = REG_RESET;
            cv_reg_int_en   = REG_RESET;
            cv_reg_int_stat = REG_RESET;
            cv_reg_delay    = REG_RESET;
        end

        else begin
            case(PADDR)
                8'h00: cv_reg_ctrl     = PWRITE ? REG_WRITTEN : REG_READ_BACK;
                8'h04: cv_reg_status   = REG_READ_BACK;          // always a read
                8'h08: cv_reg_tx_data  = REG_WRITTEN;            // always a write
                8'h0C: cv_reg_rx_data  = REG_READ_BACK;          // always a read
                8'h10: cv_reg_clk_div  = PWRITE ? REG_WRITTEN : REG_READ_BACK;
                8'h14: cv_reg_ss_ctrl  = PWRITE ? REG_WRITTEN : REG_READ_BACK;
                8'h18: cv_reg_int_en   = PWRITE ? REG_WRITTEN : REG_READ_BACK;
                8'h1C: cv_reg_int_stat = PWRITE ? REG_WRITTEN : REG_READ_BACK;
                8'h20: cv_reg_delay    = PWRITE ? REG_WRITTEN : REG_READ_BACK;
            endcase
        end             

        cg_reg_access.sample();
    endtask

endclass

`endif // SPI_COVERAGE_SV
