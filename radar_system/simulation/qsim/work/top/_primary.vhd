library verilog;
use verilog.vl_types.all;
entity top is
    port(
        clk             : in     vl_logic;
        n_rst           : in     vl_logic;
        sensor_echo     : in     vl_logic;
        sensor_trig     : out    vl_logic;
        servo_pwm       : out    vl_logic;
        buzzer_out      : out    vl_logic;
        led_out         : out    vl_logic_vector(2 downto 0);
        lcd_rs          : out    vl_logic;
        lcd_en          : out    vl_logic;
        lcd_data        : out    vl_logic_vector(3 downto 0);
        lcd_rw          : out    vl_logic;
        seg_out         : out    vl_logic_vector(6 downto 0);
        seg_sel         : out    vl_logic_vector(3 downto 0);
        seg_dp          : out    vl_logic;
        demo_mode       : in     vl_logic;
        sel_micro_in    : in     vl_logic;
        key4            : in     vl_logic
    );
end top;
