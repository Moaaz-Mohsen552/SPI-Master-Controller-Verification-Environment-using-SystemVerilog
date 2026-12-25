`ifndef SPI_SCOREBOARD_SV
`define SPI_SCOREBOARD_SV

class spi_scoreboard;

    // THE SCOREBOARD ERROR COUNTER
    int error_count;

    function new();
        error_count = 0;
    endfunction


    task check_apb_read(
        input bit [7:0]  addr,
        input bit [31:0] expected,   // from golden_model.apb_read(addr)
        input bit [31:0] observed    // from apb_bfm.apb_read(addr, rd)
    );
        string name;
        bit [31:0] exp_masked;
        bit [31:0] obs_masked;

        exp_masked = expected;
        obs_masked = observed;

        case (addr)
            8'h00: name = "CTRL";
            8'h04: begin
                name = "STATUS";
                exp_masked[0] = 1'b0;
                obs_masked[0] = 1'b0;
            end
            8'h08: name = "TX_DATA";
            8'h0C: begin
                // RX_DATA has its own dedicated check task below
                // redirect there automatically
                check_rx_data(expected, observed);
                return;
            end
            8'h10: name = "CLK_DIV";
            8'h14: name = "SS_CTRL";
            8'h18: name = "INT_EN";
            8'h1C: name = "INT_STAT";
            8'h20: name = "DELAY";
            default: name = "RESERVED";
        endcase

        if (obs_masked !== exp_masked) begin
            $display("[SCOREBOARD_ERROR] Register %s (0x%02h) Mismatch: Expected=0x%08h, Observed=0x%08h",
                     name, addr, expected, observed);
            error_count++;
        end
    endtask


    task check_rx_data(
        input bit [31:0] expected,   // from golden_model.apb_read(0x0C)
        input bit [31:0] observed    // from apb_bfm.apb_read(0x0C, rd)
    );
        if (observed !== expected) begin
            $display("[SCOREBOARD_ERROR] RX_DATA Mismatch: Expected=0x%08h, Observed=0x%08h",
                     expected, observed);
            error_count++;
        end
    endtask


    task check_irq(
        input bit expected_irq,   // golden_model.IRQ
        input bit observed_irq    // tb_top.spi.IRQ or interface signal
    );
        if (observed_irq !== expected_irq) begin
            $display("[SCOREBOARD_ERROR] IRQ Mismatch: Expected=%0b, Observed=%0b",
                     expected_irq, observed_irq);
            error_count++;
        end
    endtask

    task check_ss_n(
        input logic [3:0] expected_ss,   // golden_model.SS_n
        input logic [3:0] observed_ss    // actual SS_n pins
    );
        if (observed_ss !== expected_ss) begin
            $display("[SCOREBOARD_ERROR] SS_n Mismatch: Expected=0x%0h, Observed=0x%0h",
                     expected_ss, observed_ss);
            error_count++;
        end
    endtask

    task check_status(
        input bit [31:0] expected,      // golden_model.apb_read(STATUS_ADDR)
        input bit [31:0] observed,      // apb_bfm.apb_read(STATUS, rd)
        input bit        ignore_busy    // 1 during polling, 0 after transfer done
    );
        bit [31:0] exp_masked;
        bit [31:0] obs_masked;

        exp_masked = expected;
        obs_masked = observed;

        if (ignore_busy) begin
            exp_masked[0] = 1'b0;
            obs_masked[0] = 1'b0;
        end

        if (obs_masked !== exp_masked) begin
            $display("[SCOREBOARD_ERROR] STATUS Mismatch: Expected=0x%08h, Observed=0x%08h",
                     expected, observed);
            error_count++;
        end
    endtask

    function int get_error_count();
        return error_count;
    endfunction

    function void reset_errors();
        error_count = 0;
    endfunction

endclass

`endif // SPI_SCOREBOARD_SV