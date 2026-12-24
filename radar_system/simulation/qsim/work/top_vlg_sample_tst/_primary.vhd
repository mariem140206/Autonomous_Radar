library verilog;
use verilog.vl_types.all;
entity top_vlg_sample_tst is
    port(
        clk             : in     vl_logic;
        demo_mode       : in     vl_logic;
        key4            : in     vl_logic;
        n_rst           : in     vl_logic;
        sel_micro_in    : in     vl_logic;
        sensor_echo     : in     vl_logic;
        sampler_tx      : out    vl_logic
    );
end top_vlg_sample_tst;
