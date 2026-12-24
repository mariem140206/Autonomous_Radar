library verilog;
use verilog.vl_types.all;
entity top_vlg_check_tst is
    port(
        buzzer_out      : in     vl_logic;
        lcd_data        : in     vl_logic_vector(3 downto 0);
        lcd_en          : in     vl_logic;
        lcd_rs          : in     vl_logic;
        lcd_rw          : in     vl_logic;
        led_out         : in     vl_logic_vector(2 downto 0);
        seg_dp          : in     vl_logic;
        seg_out         : in     vl_logic_vector(6 downto 0);
        seg_sel         : in     vl_logic_vector(3 downto 0);
        sensor_trig     : in     vl_logic;
        servo_pwm       : in     vl_logic;
        sampler_rx      : in     vl_logic
    );
end top_vlg_check_tst;
