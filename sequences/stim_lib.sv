`ifndef SPI_STIM_LIB_SV
`define SPI_STIM_LIB_SV

class spi_txn;
    rand bit [1:0]  mode;       // {CPOL, CPHA}
    rand bit        lsb_first;
    rand bit [1:0]  width;      // 00=8, 01=16, 10=32
    rand bit [15:0] clk_div;
    rand bit [7:0]  delay_cfg;
    rand bit [31:0] tx_data;
    rand bit        loopback;
    rand bit [3:0]  ss_en;
    rand bit [3:0]  ss_val;   



    constraint c_width_legal    { width inside {[0:2]}; }
    constraint c_delay_cfg      {soft delay_cfg inside {[0:15]}; } // To decrease the time waited after the data transfered
    constraint c_ss_en          {soft ss_en inside {1,2,4,8}; } // To communicate only with one slave not more than one at the same time
    constraint c_ss_val         {soft ss_val inside {0}; }

    function string sprint();
        return $sformatf("mode=%0d lsb=%0b width=%0d div=%0d delay=%0d tx=0x%08h lb=%0b ss_en=%0b ss_val=%0b",
                         mode, lsb_first, width, clk_div, delay_cfg, tx_data, loopback, ss_en, ss_val);
    endfunction
endclass

`endif // SPI_STIM_LIB_SV
