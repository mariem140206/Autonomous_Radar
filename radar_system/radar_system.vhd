-- =========================================================
-- AUTONOMOUS RADAR & OBJECT TRACKING PROCESSOR
-- MEMBER 1 + ALL MEMBERS
-- SHARED PACKAGE: radar_pkg
-- Purpose: Shared constants and instruction definitions
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

package radar_pkg is

    -- Instruction Opcodes
    constant OP_NOP     : std_logic_vector(3 downto 0) := x"0";
    constant OP_AIM     : std_logic_vector(3 downto 0) := x"1";
    constant OP_MEASURE : std_logic_vector(3 downto 0) := x"2";
    constant OP_STORE   : std_logic_vector(3 downto 0) := x"3";
    constant OP_COMPARE : std_logic_vector(3 downto 0) := x"4";
    constant OP_JDIFF   : std_logic_vector(3 downto 0) := x"5";
    constant OP_ALARM   : std_logic_vector(3 downto 0) := x"7";
    constant OP_SHOW    : std_logic_vector(3 downto 0) := x"9";
    constant OP_JMP     : std_logic_vector(3 downto 0) := x"A";
    constant OP_LOOP    : std_logic_vector(3 downto 0) := x"B";
    constant OP_HALT    : std_logic_vector(3 downto 0) := x"F";
	 constant OP_RETI    : std_logic_vector(3 downto 0) := x"E";

    -- ALU Operations
    constant ALU_ADD : std_logic_vector(2 downto 0) := "000";
    constant ALU_SUB : std_logic_vector(2 downto 0) := "001";
    constant ALU_ABS : std_logic_vector(2 downto 0) := "010";
    constant ALU_CMP : std_logic_vector(2 downto 0) := "011";

    -- Flags
    constant FLAG_ZERO     : integer := 0;
    constant FLAG_DIFF     : integer := 1;
    constant FLAG_CNT_ZERO : integer := 2;
    constant FLAG_TEST_OK  : integer := 3;

    -- General Configuration
    constant DATA_W     : integer := 16;
    constant CLK_FREQ   : integer := 50000000;
    constant ANGLE_MIN  : integer := 0;
    constant ANGLE_MAX  : integer := 180;
    constant SCAN_STEP  : integer := 3;
    constant THRESH_DEF : integer := 10;
    constant GUARD_CM   : integer := 50;  -- a new object counts only if closer than this
    constant MAP_SIZE   : integer := 181;

    -- LCD Message Codes
    constant MSG_LEARNING    : std_logic_vector(3 downto 0) := x"1";
    constant MSG_GUARDING    : std_logic_vector(3 downto 0) := x"2";
    constant MSG_INTRUDER    : std_logic_vector(3 downto 0) := x"3";
    constant MSG_SENSOR_FAIL : std_logic_vector(3 downto 0) := x"4";
    constant MSG_SERVO_FAIL  : std_logic_vector(3 downto 0) := x"5";
    constant MSG_MEM_FAIL    : std_logic_vector(3 downto 0) := x"6";
    constant MSG_SELFTEST_OK : std_logic_vector(3 downto 0) := x"7";
	 constant MSG_TRACK : std_logic_vector(3 downto 0) := x"8";
	 constant MSG_CYC_MICRO : std_logic_vector(3 downto 0) := x"A";
    constant MSG_CYC_HW    : std_logic_vector(3 downto 0) := x"B";
    constant MSG_DONE      : std_logic_vector(3 downto 0) := x"C";
	 
    -- Interrupt Vector Codes
    constant VEC_NONE     : std_logic_vector(1 downto 0) := "00";
    constant VEC_INTRUDER : std_logic_vector(1 downto 0) := "01";
    constant VEC_KEY      : std_logic_vector(1 downto 0) := "10";
    constant VEC_TIMER    : std_logic_vector(1 downto 0) := "11";
	 
	 -- THREAT Vector Codes
	 constant THREAT_NEAR_CM : integer := 10;
    constant THREAT_MID_CM  : integer := 25;


end package radar_pkg;



-- =========================================================
-- MEMBER 1: MICROPROGRAMMED CONTROL UNIT
-- Entity: control_unit
-- Purpose:
-- 1. Fetch and decode instructions
-- 2. Generate processor control signals
-- 3. Control Servo and Ultrasonic operations
-- 4. Manage microinstruction sequencing
-- 5. Count processor clock cycles
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity control_unit is
    port (
        clk           : in  std_logic;
        n_rst         : in  std_logic;

        -- Datapath interface
        instr         : in  std_logic_vector(15 downto 0);
        flags         : in  std_logic_vector(3 downto 0);

        -- Interrupt interface
        irq_req       : in  std_logic;
        irq_vec       : in  std_logic_vector(1 downto 0);
        irq_ack       : out std_logic;
        irq_enter     : out std_logic;
        irq_addr      : out std_logic_vector(7 downto 0);
        reti          : out std_logic;

        -- Control selection
        sel_micro     : in  std_logic;

        -- Hardware feedback
        servo_done    : in  std_logic;
        meas_done     : in  std_logic;
        selftest_res  : in  std_logic_vector(2 downto 0);
        selftest_start: out std_logic;

        -- Datapath control signals
        pc_inc        : out std_logic;
        pc_load       : out std_logic;
        ir_load       : out std_logic;
        reg_we        : out std_logic;
        angle_ld      : out std_logic;
        loop_dec      : out std_logic;
        loop_clear    : out std_logic;
        map_we        : out std_logic;
        alu_op        : out std_logic_vector(2 downto 0);

        -- External devices
        servo_go      : out std_logic;
        meas_start    : out std_logic;

        -- Performance counter: active cycles of the last guard-loop pass
        cycles        : out std_logic_vector(15 downto 0)
    );
end entity control_unit;


architecture microprogrammed of control_unit is

    -- CAR: Control Address Register
    signal car : unsigned(5 downto 0) := (others => '0');

    -- Interrupt service state
    signal in_isr : std_logic := '0';

    -- Cycle counting (active cycles = not waiting for hardware)
    signal run   : unsigned(15 downto 0) := (others => '0');
    signal cyc_r : unsigned(15 downto 0) := (others => '0');

    -- Microinstruction format (22 bits)
    --   [0] pc_inc   [1] pc_load  [2] ir_load  [3] reg_we  [4] map_we
    --   [5] angle_ld [6] servo_go [7] meas_start [8] loop_dec [9] loop_clear
    --   [10] alu_cmp [11] irq_enter [12] reti
    --   [15:13] COND   [21:16] NEXT
    subtype mi_t is std_logic_vector(21 downto 0);

    constant F_NONE      : mi_t := (others => '0');
    constant F_PC_INC    : mi_t := (0  => '1', others => '0');
    constant F_PC_LOAD   : mi_t := (1  => '1', others => '0');
    constant F_IR_LOAD   : mi_t := (2  => '1', others => '0');
    constant F_REG_WE    : mi_t := (3  => '1', others => '0');
    constant F_MAP_WE    : mi_t := (4  => '1', others => '0');
    constant F_ANGLE_LD  : mi_t := (5  => '1', others => '0');
    constant F_SERVO_GO  : mi_t := (6  => '1', others => '0');
    constant F_MEAS_START: mi_t := (7  => '1', others => '0');
    constant F_LOOP_DEC  : mi_t := (8  => '1', others => '0');
    constant F_LOOP_CLR  : mi_t := (9  => '1', others => '0');
    constant F_ALU_CMP   : mi_t := (10 => '1', others => '0');
    constant F_IRQ_ENTER : mi_t := (11 => '1', others => '0');
    constant F_RETI      : mi_t := (12 => '1', others => '0');

    -- Sequencing conditions
    constant C_NEXT   : natural := 0;  -- go to NEXT
    constant C_DECODE : natural := 1;  -- NEXT = dispatch(opcode)
    constant C_WSERVO : natural := 2;  -- stay here until servo_done
    constant C_WMEAS  : natural := 3;  -- stay here until meas_done
    constant C_JDIFF  : natural := 4;  -- pc_load only if DIFF flag
    constant C_LOOP   : natural := 5;  -- if CNT_ZERO=0 pc_load else loop_clear
    constant C_IRQ    : natural := 6;  -- interrupt check at instruction start

    function mi (ctrl : mi_t; cond : natural; nxt : natural)
        return mi_t is
        variable w : mi_t := ctrl;
    begin
        w(15 downto 13) := std_logic_vector(to_unsigned(cond, 3));
        w(21 downto 16) := std_logic_vector(to_unsigned(nxt, 6));
        return w;
    end function;

    -- Interrupt vector table (ROM addresses of the service routines)
    function vec_addr (v : std_logic_vector(1 downto 0))
        return std_logic_vector is
    begin
        case v is
            when VEC_INTRUDER => return x"20";  -- 32
            when VEC_KEY      => return x"24";  -- 36
            when VEC_TIMER    => return x"28";  -- 40
            when others       => return x"00";
        end case;
    end function;

    type control_store_t is array (0 to 63) of mi_t;

    -- Control Store (read by the sequencer below)
    constant control_store : control_store_t := (

        -- FETCH (state 0 also checks for a pending interrupt)
        0  => mi(F_PC_INC,     C_IRQ,    1),
        1  => mi(F_IR_LOAD,    C_NEXT,   2),
        2  => mi(F_NONE,       C_NEXT,   3),
        3  => mi(F_NONE,       C_DECODE, 0),

        -- NOP
        4  => mi(F_NONE,       C_NEXT,   0),

        -- AIM
        8  => mi(F_ANGLE_LD,   C_NEXT,   9),
        9  => mi(F_SERVO_GO,   C_NEXT,   10),
        10 => mi(F_NONE,       C_WSERVO, 0),

        -- MEASURE
        12 => mi(F_MEAS_START, C_NEXT,   13),
        13 => mi(F_NONE,       C_WMEAS,  0),

        -- STORE
        16 => mi(F_MAP_WE,     C_NEXT,   0),

        -- COMPARE
        20 => mi(F_ALU_CMP,    C_NEXT,   0),

        -- JDIFF
        24 => mi(F_NONE,       C_JDIFF,  0),

        -- ALARM
        28 => mi(F_REG_WE,     C_NEXT,   0),

        -- SHOW
        32 => mi(F_REG_WE,     C_NEXT,   0),

        -- JMP
        36 => mi(F_PC_LOAD,    C_NEXT,   0),

        -- LOOP
        40 => mi(F_LOOP_DEC,   C_NEXT,   41),
        41 => mi(F_NONE,       C_NEXT,   42),
        42 => mi(F_NONE,       C_NEXT,   43),
        43 => mi(F_NONE,       C_LOOP,   0),

        -- HALT
        44 => mi(F_NONE,       C_NEXT,   44),

        -- Interrupt entry (save PC, jump to vector, acknowledge)
        48 => mi(F_IRQ_ENTER,  C_NEXT,   0),

        -- RETI (return from interrupt)
        52 => mi(F_RETI,       C_NEXT,   0),

        -- Unused addresses
        others => (others => '0')
    );

begin

    cycles <= std_logic_vector(cyc_r);

    -- Microprogram sequencer
    process(clk, n_rst)

        variable w       : mi_t;
        variable opcode  : std_logic_vector(3 downto 0);
        variable nxt     : unsigned(5 downto 0);
        variable waiting : std_logic;

    begin

        if n_rst = '0' then

            car <= to_unsigned(0, 6);
            in_isr <= '0';
            run <= (others => '0');
            cyc_r <= (others => '0');

            pc_inc <= '0';
            pc_load <= '0';
            ir_load <= '0';
            reg_we <= '0';
            map_we <= '0';
            angle_ld <= '0';
            loop_dec <= '0';
            loop_clear <= '0';

            alu_op <= ALU_ADD;

            servo_go <= '0';
            meas_start <= '0';
            selftest_start <= '0';
            irq_ack <= '0';
            irq_enter <= '0';
            irq_addr <= (others => '0');
            reti <= '0';

        elsif rising_edge(clk) then

            -- Read the current microinstruction from the control store
            w      := control_store(to_integer(car));
            opcode := instr(15 downto 12);
            nxt    := unsigned(w(21 downto 16));
            waiting := '0';

            -- Drive control signals from the microinstruction bits
            pc_inc     <= w(0);
            pc_load    <= w(1);
            ir_load    <= w(2);
            reg_we     <= w(3);
            map_we     <= w(4);
            angle_ld   <= w(5);
            servo_go   <= w(6);
            meas_start <= w(7);
            loop_dec   <= w(8);
            loop_clear <= w(9);
            irq_enter  <= w(11);
            irq_ack    <= w(11);
            reti       <= w(12);

            if w(10) = '1' then
                alu_op <= ALU_CMP;
            else
                alu_op <= ALU_ADD;
            end if;

            selftest_start <= '0';

            -- Interrupt service flag
            if w(11) = '1' then
                in_isr <= '1';
            elsif w(12) = '1' then
                in_isr <= '0';
            end if;

            -- Sequencing
            case to_integer(unsigned(w(15 downto 13))) is

                when C_DECODE =>
                    case opcode is
                        when OP_NOP     => nxt := to_unsigned(4, 6);
                        when OP_AIM     => nxt := to_unsigned(8, 6);
                        when OP_MEASURE => nxt := to_unsigned(12, 6);
                        when OP_STORE   => nxt := to_unsigned(16, 6);
                        when OP_COMPARE => nxt := to_unsigned(20, 6);
                        when OP_JDIFF   => nxt := to_unsigned(24, 6);
                        when OP_ALARM   => nxt := to_unsigned(28, 6);
                        when OP_SHOW    => nxt := to_unsigned(32, 6);
                        when OP_JMP     => nxt := to_unsigned(36, 6);
                        when OP_LOOP    => nxt := to_unsigned(40, 6);
                        when OP_HALT    => nxt := to_unsigned(44, 6);
                        when OP_RETI    => nxt := to_unsigned(52, 6);
                        when others     => nxt := to_unsigned(0, 6);
                    end case;

                when C_WSERVO =>
                    if servo_done = '0' then
                        nxt := car;
                        waiting := '1';
                    end if;

                when C_WMEAS =>
                    if meas_done = '0' then
                        nxt := car;
                        waiting := '1';
                    end if;

                when C_JDIFF =>
                    if flags(FLAG_DIFF) = '1' then
                        pc_load <= '1';
                    end if;

                when C_LOOP =>
                    if flags(FLAG_CNT_ZERO) = '0' then
                        pc_load <= '1';
                    else
                        loop_clear <= '1';
                    end if;

                when C_IRQ =>
                    if irq_req = '1' and in_isr = '0' then
                        pc_inc   <= '0';
                        irq_addr <= vec_addr(irq_vec);
                        nxt      := to_unsigned(48, 6);
                    end if;

                when others =>
                    null;

            end case;

            car <= nxt;

            -- Count active cycles; latch the count at every JMP
            if waiting = '0' and run /= x"FFFF" then
                run <= run + 1;
            end if;

            if car = 36 then
                cyc_r <= run + 1;
                run   <= (others => '0');
            end if;

        end if;

    end process;

end architecture microprogrammed;



-- =========================================================
-- HARDWIRED CONTROL UNIT
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity control_hardwired is
    port (
        clk           : in  std_logic;
        n_rst         : in  std_logic;

        instr         : in  std_logic_vector(15 downto 0);
        flags         : in  std_logic_vector(3 downto 0);

        irq_req       : in  std_logic;
        irq_vec       : in  std_logic_vector(1 downto 0);
        irq_ack       : out std_logic;
        irq_enter     : out std_logic;
        irq_addr      : out std_logic_vector(7 downto 0);
        reti          : out std_logic;

        sel_micro     : in  std_logic;

        servo_done    : in  std_logic;
        meas_done     : in  std_logic;
        selftest_res  : in  std_logic_vector(2 downto 0);
        selftest_start: out std_logic;

        pc_inc        : out std_logic;
        pc_load       : out std_logic;
        ir_load       : out std_logic;
        reg_we        : out std_logic;
        angle_ld      : out std_logic;
        loop_dec      : out std_logic;
        loop_clear    : out std_logic;
        map_we        : out std_logic;
        alu_op        : out std_logic_vector(2 downto 0);

        servo_go      : out std_logic;
        meas_start    : out std_logic;

        cycles        : out std_logic_vector(15 downto 0)
    );
end entity control_hardwired;


architecture fsm of control_hardwired is

    type state_t is (
        H_FETCH0, H_FETCH1, H_FETCH2, H_DECODE,
        H_AIM1, H_AIM2,
        H_MEAS1,
        H_LOOP1, H_LOOP2, H_LOOP3,
        H_IRQ,
        H_HALT
    );

    signal st     : state_t := H_FETCH0;
    signal in_isr : std_logic := '0';

    signal run   : unsigned(15 downto 0) := (others => '0');
    signal cyc_r : unsigned(15 downto 0) := (others => '0');

    function vec_addr (v : std_logic_vector(1 downto 0))
        return std_logic_vector is
    begin
        case v is
            when VEC_INTRUDER => return x"20";
            when VEC_KEY      => return x"24";
            when VEC_TIMER    => return x"28";
            when others       => return x"00";
        end case;
    end function;

begin

    cycles <= std_logic_vector(cyc_r);

    process(clk, n_rst)

        variable opcode  : std_logic_vector(3 downto 0);
        variable waiting : std_logic;

    begin

        if n_rst = '0' then

            st <= H_FETCH0;
            in_isr <= '0';
            run <= (others => '0');
            cyc_r <= (others => '0');

            pc_inc <= '0';
            pc_load <= '0';
            ir_load <= '0';
            reg_we <= '0';
            map_we <= '0';
            angle_ld <= '0';
            loop_dec <= '0';
            loop_clear <= '0';
            alu_op <= ALU_ADD;
            servo_go <= '0';
            meas_start <= '0';
            selftest_start <= '0';
            irq_ack <= '0';
            irq_enter <= '0';
            irq_addr <= (others => '0');
            reti <= '0';

        elsif rising_edge(clk) then

            opcode  := instr(15 downto 12);
            waiting := '0';

            -- Default outputs (one-cycle pulses)
            pc_inc         <= '0';
            pc_load        <= '0';
            ir_load        <= '0';
            reg_we         <= '0';
            map_we         <= '0';
            angle_ld       <= '0';
            loop_dec       <= '0';
            loop_clear     <= '0';
            alu_op         <= ALU_ADD;
            servo_go       <= '0';
            meas_start     <= '0';
            selftest_start <= '0';
            irq_ack        <= '0';
            irq_enter      <= '0';
            reti           <= '0';

            case st is

                -- FETCH: interrupt check, then advance PC
                when H_FETCH0 =>
                    if irq_req = '1' and in_isr = '0' then
                        irq_addr <= vec_addr(irq_vec);
                        st <= H_IRQ;
                    else
                        pc_inc <= '1';
                        st <= H_FETCH1;
                    end if;

                when H_FETCH1 =>
                    ir_load <= '1';
                    st <= H_FETCH2;

                when H_FETCH2 =>
                    st <= H_DECODE;

                -- DECODE + first action of the instruction
                when H_DECODE =>
                    case opcode is

                        when OP_NOP =>
                            st <= H_FETCH0;

                        when OP_AIM =>
                            angle_ld <= '1';
                            st <= H_AIM1;

                        when OP_MEASURE =>
                            meas_start <= '1';
                            st <= H_MEAS1;

                        when OP_STORE =>
                            map_we <= '1';
                            st <= H_FETCH0;

                        when OP_COMPARE =>
                            alu_op <= ALU_CMP;
                            st <= H_FETCH0;

                        when OP_JDIFF =>
                            if flags(FLAG_DIFF) = '1' then
                                pc_load <= '1';
                            end if;
                            st <= H_FETCH0;

                        when OP_ALARM | OP_SHOW =>
                            reg_we <= '1';
                            st <= H_FETCH0;

                        when OP_JMP =>
                            pc_load <= '1';
                            cyc_r <= run + 1;
                            run   <= (others => '0');
                            st <= H_FETCH0;

                        when OP_LOOP =>
                            loop_dec <= '1';
                            st <= H_LOOP1;

                        when OP_RETI =>
                            reti <= '1';
                            in_isr <= '0';
                            st <= H_FETCH0;

                        when OP_HALT =>
                            st <= H_HALT;

                        when others =>
                            st <= H_FETCH0;

                    end case;

                when H_AIM1 =>
                    servo_go <= '1';
                    st <= H_AIM2;

                when H_AIM2 =>
                    if servo_done = '1' then
                        st <= H_FETCH0;
                    else
                        waiting := '1';
                    end if;

                when H_MEAS1 =>
                    if meas_done = '1' then
                        st <= H_FETCH0;
                    else
                        waiting := '1';
                    end if;

                when H_LOOP1 =>
                    st <= H_LOOP2;

                when H_LOOP2 =>
                    st <= H_LOOP3;

                when H_LOOP3 =>
                    if flags(FLAG_CNT_ZERO) = '0' then
                        pc_load <= '1';
                    else
                        loop_clear <= '1';
                    end if;
                    st <= H_FETCH0;

                when H_IRQ =>
                    irq_enter <= '1';
                    irq_ack   <= '1';
                    in_isr    <= '1';
                    st <= H_FETCH0;

                when H_HALT =>
                    st <= H_HALT;
                    waiting := '1';

            end case;

            -- Count active cycles (the JMP latch above overrides this)
            if waiting = '0' and run /= x"FFFF" and
               not (st = H_DECODE and opcode = OP_JMP) then
                run <= run + 1;
            end if;

        end if;

    end process;

end architecture fsm;



-- =========================================================
-- CONTROL SELECTOR
-- sel_micro = '1' : microprogrammed unit runs
-- sel_micro = '0' : hardwired unit runs
-- The unit that is not selected is held in reset, so all of
-- its outputs are 0 and the two sets of outputs can be OR-ed.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity control_top is
    port (
        clk           : in  std_logic;
        n_rst         : in  std_logic;

        instr         : in  std_logic_vector(15 downto 0);
        flags         : in  std_logic_vector(3 downto 0);

        irq_req       : in  std_logic;
        irq_vec       : in  std_logic_vector(1 downto 0);
        irq_ack       : out std_logic;
        irq_enter     : out std_logic;
        irq_addr      : out std_logic_vector(7 downto 0);
        reti          : out std_logic;

        sel_micro     : in  std_logic;

        servo_done    : in  std_logic;
        meas_done     : in  std_logic;
        selftest_res  : in  std_logic_vector(2 downto 0);
        selftest_start: out std_logic;

        pc_inc        : out std_logic;
        pc_load       : out std_logic;
        ir_load       : out std_logic;
        reg_we        : out std_logic;
        angle_ld      : out std_logic;
        loop_dec      : out std_logic;
        loop_clear    : out std_logic;
        map_we        : out std_logic;
        alu_op        : out std_logic_vector(2 downto 0);

        servo_go      : out std_logic;
        meas_start    : out std_logic;

        cycles        : out std_logic_vector(15 downto 0)
    );
end entity control_top;


architecture rtl of control_top is

    signal rst_m, rst_h : std_logic;

    signal m_ack, m_enter, m_reti, m_pc_inc, m_pc_load, m_ir_load : std_logic;
    signal m_reg_we, m_angle_ld, m_loop_dec, m_loop_clear, m_map_we : std_logic;
    signal m_servo_go, m_meas_start : std_logic;
    signal m_alu  : std_logic_vector(2 downto 0);
    signal m_addr : std_logic_vector(7 downto 0);
    signal m_cyc  : std_logic_vector(15 downto 0);

    signal h_ack, h_enter, h_reti, h_pc_inc, h_pc_load, h_ir_load : std_logic;
    signal h_reg_we, h_angle_ld, h_loop_dec, h_loop_clear, h_map_we : std_logic;
    signal h_servo_go, h_meas_start : std_logic;
    signal h_alu  : std_logic_vector(2 downto 0);
    signal h_addr : std_logic_vector(7 downto 0);
    signal h_cyc  : std_logic_vector(15 downto 0);

begin

    rst_m <= n_rst and sel_micro;
    rst_h <= n_rst and (not sel_micro);

    u_micro : entity work.control_unit
        port map (
            clk => clk, n_rst => rst_m,
            instr => instr, flags => flags,
            irq_req => irq_req, irq_vec => irq_vec,
            irq_ack => m_ack, irq_enter => m_enter,
            irq_addr => m_addr, reti => m_reti,
            sel_micro => sel_micro,
            servo_done => servo_done, meas_done => meas_done,
            selftest_res => selftest_res, selftest_start => open,
            pc_inc => m_pc_inc, pc_load => m_pc_load, ir_load => m_ir_load,
            reg_we => m_reg_we, angle_ld => m_angle_ld,
            loop_dec => m_loop_dec, loop_clear => m_loop_clear,
            map_we => m_map_we, alu_op => m_alu,
            servo_go => m_servo_go, meas_start => m_meas_start,
            cycles => m_cyc
        );

    u_hard : entity work.control_hardwired
        port map (
            clk => clk, n_rst => rst_h,
            instr => instr, flags => flags,
            irq_req => irq_req, irq_vec => irq_vec,
            irq_ack => h_ack, irq_enter => h_enter,
            irq_addr => h_addr, reti => h_reti,
            sel_micro => sel_micro,
            servo_done => servo_done, meas_done => meas_done,
            selftest_res => selftest_res, selftest_start => open,
            pc_inc => h_pc_inc, pc_load => h_pc_load, ir_load => h_ir_load,
            reg_we => h_reg_we, angle_ld => h_angle_ld,
            loop_dec => h_loop_dec, loop_clear => h_loop_clear,
            map_we => h_map_we, alu_op => h_alu,
            servo_go => h_servo_go, meas_start => h_meas_start,
            cycles => h_cyc
        );

    irq_ack        <= m_ack or h_ack;
    irq_enter      <= m_enter or h_enter;
    irq_addr       <= m_addr or h_addr;
    reti           <= m_reti or h_reti;
    selftest_start <= '0';

    pc_inc     <= m_pc_inc or h_pc_inc;
    pc_load    <= m_pc_load or h_pc_load;
    ir_load    <= m_ir_load or h_ir_load;
    reg_we     <= m_reg_we or h_reg_we;
    angle_ld   <= m_angle_ld or h_angle_ld;
    loop_dec   <= m_loop_dec or h_loop_dec;
    loop_clear <= m_loop_clear or h_loop_clear;
    map_we     <= m_map_we or h_map_we;
    alu_op     <= m_alu or h_alu;
    servo_go   <= m_servo_go or h_servo_go;
    meas_start <= m_meas_start or h_meas_start;
    cycles     <= m_cyc or h_cyc;

end architecture rtl;



-- =========================================================
-- MEMBER 2: DATAPATH
-- Entity: datapath
-- Purpose:
-- PC, IR, Registers, ALU and Flags
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity datapath is
    port (
        clk             : in  std_logic;
        n_rst           : in  std_logic;

        -- Program ROM interface
        rom_data        : in  std_logic_vector(15 downto 0);
        pc_addr         : out std_logic_vector(7 downto 0);
        instr           : out std_logic_vector(15 downto 0);

        -- Control Unit signals
        pc_inc          : in  std_logic;
        pc_load         : in  std_logic;
        ir_load         : in  std_logic;
        reg_we          : in  std_logic;
		  loop_dec        : in std_logic;
		  loop_clear      : in  std_logic;
        map_we_ctrl     : in  std_logic;
        alu_op          : in  std_logic_vector(2 downto 0);

        -- Peripheral feedback
        angle_ld        : in  std_logic;
		  irq_enter       : in  std_logic;
        irq_addr        : in  std_logic_vector(7 downto 0);
        reti            : in  std_logic;
        meas_done       : in  std_logic;
        meas_dist       : in  std_logic_vector(15 downto 0);

        -- Map RAM interface
        map_dist        : in  std_logic_vector(15 downto 0);
        map_addr        : out std_logic_vector(15 downto 0);
        map_din         : out std_logic_vector(15 downto 0);
        map_wr_en       : out std_logic;
        map_rd_en       : out std_logic;

        -- Register outputs
        angle_value     : out std_logic_vector(15 downto 0);
        distance_value  : out std_logic_vector(15 downto 0);
		  alarm_level     : out std_logic_vector(1 downto 0);
        threshold_value : out std_logic_vector(15 downto 0);
		  
		  -- LCD interface
        lcd_msg         : out std_logic_vector(3 downto 0);
        lcd_wr          : out std_logic;

        -- ALU and flags
        alu_result      : out std_logic_vector(15 downto 0);
        flags           : out std_logic_vector(3 downto 0);

        -- Scan-done view, short beep, tracking movement in degrees
        area_view       : out std_logic;
        beep_on         : out std_logic;
        moved_value     : out std_logic_vector(15 downto 0)
    );
end entity datapath;


architecture rtl of datapath is

    signal pc_reg        : unsigned(7 downto 0) :=
                           (others => '0');

    signal ir_reg        : std_logic_vector(15 downto 0) :=
                           (others => '0');

    signal angle_reg     : unsigned(15 downto 0) :=
                           (others => '0');

    signal distance_reg  : unsigned(15 downto 0) :=
                           (others => '0');
									
	 signal alarm_reg : std_logic_vector(1 downto 0) :=
                           (others => '0');

    signal threshold_reg : unsigned(15 downto 0) :=
                           to_unsigned(THRESH_DEF, 16);

    signal count_reg     : unsigned(15 downto 0) :=
                           (others => '0');

    signal flags_reg     : std_logic_vector(3 downto 0) :=
                           (others => '0');

    signal alu_result_i  : unsigned(15 downto 0) :=
                           (others => '0');
									
	 signal loop_initialized : std_logic := '0';
	 
	 signal ret_pc : unsigned(7 downto 0) := (others => '0');

    -- Tracking registers
    signal tracking    : std_logic := '0';
    signal has_moved   : std_logic := '0';
    signal first_angle : unsigned(15 downto 0) := (others => '0');
    signal pivot_angle : unsigned(15 downto 0) := (others => '0');
    signal search_n    : unsigned(2 downto 0) := (others => '0');
    signal area_reg    : std_logic := '0';
    signal beep_reg    : std_logic := '0';

begin

    -- Connect internal registers to output ports
    pc_addr         <= std_logic_vector(pc_reg);
    instr           <= ir_reg;

    angle_value     <= std_logic_vector(angle_reg);
    distance_value  <= std_logic_vector(distance_reg);
	 alarm_level     <= alarm_reg;
    threshold_value <= std_logic_vector(threshold_reg);

    map_addr        <= std_logic_vector(angle_reg);
    map_din         <= std_logic_vector(distance_reg);
    map_wr_en       <= map_we_ctrl;

    flags            <= flags_reg;
    alu_result       <= std_logic_vector(alu_result_i);

    -- Read the map when the current instruction is COMPARE
    map_rd_en <= '1' when
                 ir_reg(15 downto 12) = OP_COMPARE
                 else '0';
					  
	 -- LCD output signals
    -- "TRACK" shows the NEW OBJECT screen until the target really moves
    lcd_msg <= MSG_INTRUDER when ir_reg(3 downto 0) = MSG_TRACK and has_moved = '0'
               else ir_reg(3 downto 0);

    area_view <= area_reg;
    beep_on   <= beep_reg;

    moved_value <= std_logic_vector(pivot_angle - first_angle)
                   when pivot_angle >= first_angle
                   else std_logic_vector(first_angle - pivot_angle);

    lcd_wr <= '1' when
              (reg_we = '1' and ir_reg(15 downto 12) = OP_SHOW)
              else '0';				  

    -- Program Counter and Instruction Register
    process(clk, n_rst)
    begin
        if n_rst = '0' then

            pc_reg <= (others => '0');
				ret_pc <= (others => '0');
            ir_reg <= (others => '0');

        elsif rising_edge(clk) then

            if irq_enter = '1' then
                ret_pc <= pc_reg;
                pc_reg <= unsigned(irq_addr);

            elsif reti = '1' then
                pc_reg <= ret_pc;

            elsif pc_load = '1' then
                pc_reg <= resize(unsigned(ir_reg(5 downto 0)), 8);

            elsif pc_inc = '1' then
                pc_reg <= pc_reg + 1;
            end if;

            if ir_load = '1' then
                ir_reg <= rom_data;
            end if;

        end if;
    end process;



	-- Data Registers
	process(clk, n_rst)
		 variable target : integer range -256 to 511;
	begin
		 if n_rst = '0' then

			  tracking    <= '0';
			  has_moved   <= '0';
			  first_angle <= (others => '0');
			  pivot_angle <= (others => '0');
			  search_n    <= (others => '0');
			  area_reg    <= '0';
			  beep_reg    <= '0';

			  angle_reg     <= (others => '0');
			  distance_reg  <= (others => '0');
			  alarm_reg     <= (others => '0');
			  threshold_reg <= to_unsigned(THRESH_DEF, 16);
			  count_reg     <= (others => '0');
			  loop_initialized <= '0';
			  

		 elsif rising_edge(clk) then
		 
			  -- Keep default threshold value
			  threshold_reg <= to_unsigned(THRESH_DEF, 16);

			  -- Load requested servo angle (AIM a), or advance (AIM NEXT = x"FFF")
			  if angle_ld = '1' then
					if ir_reg(11 downto 0) = x"FFF" then
						 if angle_reg + SCAN_STEP > ANGLE_MAX then
							  angle_reg <= (others => '0');
						 else
							  angle_reg <= angle_reg + SCAN_STEP;
						 end if;
					elsif ir_reg(11 downto 0) = x"FFE" then
						 -- AIM SEARCH: look around the last target position
						 case to_integer(search_n) is
							  when 0 => target := to_integer(pivot_angle) + 6;
							  when 1 => target := to_integer(pivot_angle) - 6;
							  when 2 => target := to_integer(pivot_angle) + 12;
							  when 3 => target := to_integer(pivot_angle) - 12;
							  when 4 => target := to_integer(pivot_angle) + 18;
							  when 5 => target := to_integer(pivot_angle) - 18;
							  when 6 => target := to_integer(pivot_angle) + 24;
							  when others => target := to_integer(pivot_angle) - 24;
						 end case;
						 if target < ANGLE_MIN then
							  target := ANGLE_MIN;
						 elsif target > ANGLE_MAX then
							  target := ANGLE_MAX;
						 end if;
						 angle_reg <= to_unsigned(target, 16);
						 search_n  <= search_n + 1;
					else
						 angle_reg <= resize(unsigned(ir_reg(11 downto 0)), 16);
					end if;
			  end if;

			  -- Save new ultrasonic measurement
			  if meas_done = '1' then
					distance_reg <= unsigned(meas_dist);
			  end if;
			  
			  -- Clear LOOP initialization when requested
				if loop_clear = '1' then
					 loop_initialized <= '0';
					 count_reg <= (others => '0');
				end if;
			  
			  -- LOOP counter management
				if loop_dec = '1' then
					 if loop_initialized = '0' then
						  count_reg <= resize(unsigned(ir_reg(11 downto 6)), 16);
						  loop_initialized <= '1';

					 elsif count_reg /= 0 then
						  count_reg <= count_reg - 1;
					 end if;
				end if;

			  -- Optional register writes
			  if reg_we = '1' then
					case ir_reg(15 downto 12) is
							  
						 when OP_ALARM =>
                       alarm_reg <= ir_reg(1 downto 0);
                       beep_reg  <= ir_reg(2);

						 when OP_SHOW =>
							  if ir_reg(3 downto 0) = MSG_DONE then
								   area_reg <= '1';
							  else
								   area_reg <= '0';
							  end if;
							  if ir_reg(3 downto 0) = MSG_GUARDING then
								   tracking  <= '0';
								   has_moved <= '0';
							  end if;

						 when others =>
							  null;

					end case;
			  end if;

			  -- JDIFF taken = target seen at this angle: lock on it
			  if pc_load = '1' and ir_reg(15 downto 12) = OP_JDIFF then
					if tracking = '0' then
						 tracking    <= '1';
						 first_angle <= angle_reg;
					elsif angle_reg /= first_angle then
						 has_moved <= '1';
					end if;
					pivot_angle      <= angle_reg;
					search_n         <= (others => '0');
					loop_initialized <= '0';   -- restart the search counter
					count_reg        <= (others => '0');
			  end if;

		 end if;
	end process;



    -- ALU
    process(distance_reg, map_dist, alu_op)
        variable a     : unsigned(15 downto 0);
        variable b     : unsigned(15 downto 0);
        variable delta : unsigned(15 downto 0);
    begin

        a := distance_reg;
        b := unsigned(map_dist);

        case alu_op is

            when ALU_ADD =>
                alu_result_i <= a + b;

            when ALU_SUB =>
                alu_result_i <= a - b;

            when ALU_ABS =>
                if a >= b then
                    alu_result_i <= a - b;
                else
                    alu_result_i <= b - a;
                end if;

            when ALU_CMP =>
                if a >= b then
                    delta := a - b;
                else
                    delta := b - a;
                end if;

                alu_result_i <= delta;

            when others =>
                alu_result_i <= (others => '0');

        end case;

    end process;


    -- Flags Register
    process(clk, n_rst)
        variable reference : unsigned(15 downto 0);
    begin

        if n_rst = '0' then

            flags_reg <= (others => '0');

        elsif rising_edge(clk) then

            -- Zero flag
            if alu_result_i = to_unsigned(0, 16) then
                flags_reg(FLAG_ZERO) <= '1';
            else
                flags_reg(FLAG_ZERO) <= '0';
            end if;

            -- Difference flag
            if alu_op = ALU_CMP then

                -- 0 in the map means "no echo" = very far
                if unsigned(map_dist) = 0 then
                    reference := to_unsigned(400, 16);
                else
                    reference := unsigned(map_dist);
                end if;

                -- New object = near, and closer than the learned background.
                -- A reading of 0 (no echo) is ignored.
                if distance_reg >= 2 and
                   distance_reg < GUARD_CM and
                   distance_reg + threshold_reg < reference then
                    flags_reg(FLAG_DIFF) <= '1';
                else
                    flags_reg(FLAG_DIFF) <= '0';
                end if;

            end if;

            -- Counter zero flag
            if count_reg = to_unsigned(0, 16) then
                flags_reg(FLAG_CNT_ZERO) <= '1';
            else
                flags_reg(FLAG_CNT_ZERO) <= '0';
            end if;

            -- Self-test flag is handled by the system controller
            flags_reg(FLAG_TEST_OK) <= '0';

        end if;

    end process;

end architecture rtl;




-- =========================================================
-- MEMBER 2: PROGRAM ROM
-- Entity: prog_rom
-- Purpose: Store processor instructions
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity prog_rom is
    generic (
        ADDR_WIDTH : integer := 8;
        DATA_WIDTH : integer := 16
    );
    port (
        clk   : in  std_logic;
        n_rst : in  std_logic;
        rd_en : in  std_logic;
        addr  : in  std_logic_vector(ADDR_WIDTH-1 downto 0);
        instr : out std_logic_vector(DATA_WIDTH-1 downto 0)
    );
end entity prog_rom;

architecture rtl of prog_rom is

    type rom_array_t is array (
        0 to (2**ADDR_WIDTH)-1
    ) of std_logic_vector(DATA_WIDTH-1 downto 0);

    function init_rom return rom_array_t is
        variable mem : rom_array_t := (others => x"0000");
    begin


			-- Radar program
			-- Operand format: JMP/JDIFF/LOOP target = bits [5:0]
			--                 LOOP count            = bits [11:6]
			--                 AIM x"FFF" = NEXT scan step (+3 deg, wraps to 0)
			mem(0)  := OP_AIM     & x"000";  -- start at 0 degrees
			mem(1)  := OP_SHOW    & x"001";  -- "Learning room"

			-- learn: scan 0..180 step 3 (61 points)
			mem(2)  := OP_MEASURE & x"000";  -- learn:
			mem(3)  := OP_STORE   & x"000";  -- MAP[ANGLE] <- DIST
			mem(4)  := OP_AIM     & x"FFF";  -- next angle
			mem(5)  := OP_LOOP    & x"F02";  -- count=60 (61 passes), target=2

			-- scan finished: message, short beep, then a 2 s pause
			mem(6)  := OP_SHOW    & x"00C";  -- "Reading done" + 180 on 7-seg
			mem(7)  := OP_ALARM   & x"004";  -- beep on
			mem(8)  := OP_MEASURE & x"000";  -- delay
			mem(9)  := OP_LOOP    & x"088";  -- 3 passes, target=8
			mem(10) := OP_ALARM   & x"000";  -- beep off
			mem(11) := OP_MEASURE & x"000";  -- delay
			mem(12) := OP_LOOP    & x"28B";  -- 11 passes, target=11

			-- guard: compare every reading with the stored map.
			-- A new object raises the intruder INTERRUPT (ISR at 32).
			mem(13) := OP_MEASURE & x"000";  -- guard:
			mem(14) := OP_COMPARE & x"000";
			mem(15) := OP_JDIFF   & x"014";  -- new object -> lock (20)
			mem(16) := OP_ALARM   & x"000";  -- all clear
			mem(17) := OP_SHOW    & x"002";  -- "Guarding"
			mem(18) := OP_AIM     & x"FFF";  -- next angle
			mem(19) := OP_JMP     & x"00D";  -- back to guard

			-- lock: stay on the target while it is still there
			mem(20) := OP_SHOW    & x"008";  -- NEW OBJECT / Moved
			mem(21) := OP_MEASURE & x"000";
			mem(22) := OP_COMPARE & x"000";
			mem(23) := OP_JDIFF   & x"014";

			-- search: target left the beam, look left and right
			mem(24) := OP_AIM     & x"FFE";
			mem(25) := OP_MEASURE & x"000";
			mem(26) := OP_COMPARE & x"000";
			mem(27) := OP_JDIFF   & x"014";  -- found -> lock again
			mem(28) := OP_LOOP    & x"1D8";  -- 8 positions, target=24
			mem(29) := OP_JMP     & x"00D";  -- lost -> back to guard

			-- Interrupt service routines (vectors 32 / 36 / 40)
			mem(32) := OP_ALARM   & x"003";  -- intruder ISR: alarm + LCD
			mem(33) := OP_SHOW    & x"003";
			mem(34) := OP_RETI    & x"000";

			mem(36) := OP_ALARM   & x"000";  -- key ISR: mute the alarm
			mem(37) := OP_RETI    & x"000";

			mem(40) := OP_RETI    & x"000";  -- timer ISR (unused)

        return mem;
    end function;

    signal rom_data : rom_array_t := init_rom;

begin

    process(clk, n_rst)
    begin
        if n_rst = '0' then
            instr <= (others => '0');

        elsif rising_edge(clk) then
            if rd_en = '1' then
                instr <= rom_data(to_integer(unsigned(addr)));
            end if;
        end if;
    end process;

end architecture rtl;




-- =========================================================
-- MEMBER 2: MAP RAM
-- Entity: map_ram
-- Purpose: Store measured distance for each angle
-- =========================================================


library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.radar_pkg.all;

library altera_mf;
use altera_mf.altera_mf_components.all;

entity map_ram is
    generic (
        ANGLE_WIDTH : integer := 16;
        DIST_WIDTH  : integer := 16
    );
    port (
        clk       : in  std_logic;
        n_rst     : in  std_logic;
        map_we    : in  std_logic;
        map_rd_en : in  std_logic;

        angle     : in  std_logic_vector(ANGLE_WIDTH-1 downto 0);
        dist_in   : in  std_logic_vector(DIST_WIDTH-1 downto 0);
        dist_out  : out std_logic_vector(DIST_WIDTH-1 downto 0);

        mem_ok    : out std_logic
    );
end entity map_ram;

architecture rtl of map_ram is

    signal ram_q       : std_logic_vector(DIST_WIDTH-1 downto 0);
    signal valid_addr  : std_logic;
    signal ram_we      : std_logic;
    signal ram_re      : std_logic;
    signal memory_valid : std_logic := '0';

begin

    valid_addr <= '1'
        when unsigned(angle) <= to_unsigned(MAP_SIZE-1, ANGLE_WIDTH)
        else '0';

    ram_we <= map_we and n_rst and valid_addr;
    ram_re <= map_rd_en and n_rst and valid_addr;

    u_block_ram : altsyncram
        generic map (
            intended_device_family => "Cyclone IV E",
            operation_mode          => "SINGLE_PORT",
            width_a                 => DIST_WIDTH,
            widthad_a               => 8,
            numwords_a              => 256,
            width_byteena_a         => 1,

            ram_block_type          => "M9K",

            outdata_reg_a            => "UNREGISTERED",
            outdata_aclr_a           => "NONE",
            address_aclr_a           => "NONE",
            indata_aclr_a            => "NONE",
            wrcontrol_aclr_a         => "NONE",

            clock_enable_input_a     => "BYPASS",
            clock_enable_output_a    => "BYPASS",

            power_up_uninitialized   => "FALSE",
            read_during_write_mode_port_a => "OLD_DATA",

            lpm_type                 => "altsyncram",
            lpm_hint                 => "ENABLE_RUNTIME_MOD=NO"
        )
        port map (
            clock0    => clk,
            address_a => angle(7 downto 0),
            data_a    => dist_in,
            wren_a    => ram_we,
            rden_a    => ram_re,
            q_a       => ram_q
        );

    process(clk, n_rst)
    begin
        if n_rst = '0' then
            memory_valid <= '0';

        elsif rising_edge(clk) then
            if ram_we = '1' then
                memory_valid <= '1';
            end if;
        end if;
    end process;

    dist_out <= ram_q;
    mem_ok   <= memory_valid;

end architecture rtl;





-- =========================================================
-- MEMBER 3: SERVO MOTOR UNIT
-- Entity: servo_unit
-- Purpose: Control SG90 servo using 50 Hz PWM
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;


entity servo_unit is
    generic (
        CLK_FREQ_HZ     : natural := 50_000_000;
        SERVO_PERIOD_US : natural := 20_000;
        MIN_PULSE_US    : natural := 600;
        MAX_PULSE_US    : natural := 2_400
    );
    port (
        clk         : in  std_logic;
        n_rst       : in  std_logic;

        servo_angle : in  std_logic_vector(15 downto 0);
        servo_go    : in  std_logic;

        servo_done  : out std_logic;
        servo_pwm   : out std_logic
    );
end entity servo_unit;


architecture rtl of servo_unit is


    ------------------------------------------------
    -- Timing constants
    ------------------------------------------------

    constant PERIOD_CYCLES : natural :=
        (CLK_FREQ_HZ / 1_000_000) * SERVO_PERIOD_US;

    constant MIN_PULSE_CYCLES : natural :=
        (CLK_FREQ_HZ / 1_000_000) * MIN_PULSE_US;

    constant MAX_PULSE_CYCLES : natural :=
        (CLK_FREQ_HZ / 1_000_000) * MAX_PULSE_US;

    -- Approximately 2 ms per degree
    constant CYC_PER_DEG : natural :=
        (CLK_FREQ_HZ / 1000) * 2;

    constant MAX_SETTLE_CYCLES : natural :=
        (PERIOD_CYCLES - 1) + (180 * CYC_PER_DEG);



    ------------------------------------------------
    -- Internal signals
    ------------------------------------------------

    signal pwm_count : natural range
        0 to PERIOD_CYCLES - 1 := 0;

    signal angle_reg : natural range
        0 to 180 := 90;

    signal pulse_width : natural range
        0 to PERIOD_CYCLES := 0;

    signal go_prev : std_logic := '0';

    signal busy : std_logic := '0';

    signal settle_count : natural range
        0 to MAX_SETTLE_CYCLES := 0;

    signal settle_limit : natural range
        0 to MAX_SETTLE_CYCLES := PERIOD_CYCLES - 1;

    signal servo_done_reg : std_logic := '0';


begin

    ------------------------------------------------
    -- PWM pulse width calculation
    ------------------------------------------------

    pulse_width <=
        MIN_PULSE_CYCLES +
        ((MAX_PULSE_CYCLES - MIN_PULSE_CYCLES)
        * angle_reg) / 180;


    ------------------------------------------------
    -- Continuous PWM generation
    ------------------------------------------------

    servo_pwm <= '1'
        when pwm_count < pulse_width
        else '0';


    ------------------------------------------------
    -- Servo movement controller
    ------------------------------------------------

    process(clk, n_rst)

        variable requested_angle : natural;
        variable angle_difference : natural;

    begin

        if n_rst = '0' then

            pwm_count      <= 0;
            angle_reg      <= 90;

            go_prev        <= '0';
            busy           <= '0';

            settle_count   <= 0;
            settle_limit   <= PERIOD_CYCLES - 1;

            servo_done_reg <= '0';


        elsif rising_edge(clk) then

            -- Default: one-clock completion pulse
            servo_done_reg <= '0';


            ------------------------------------------------
            -- PWM period counter
            ------------------------------------------------

            if pwm_count = PERIOD_CYCLES - 1 then

                pwm_count <= 0;

            else

                pwm_count <= pwm_count + 1;

            end if;


            ------------------------------------------------
            -- Save previous servo_go value
            ------------------------------------------------

            go_prev <= servo_go;


            ------------------------------------------------
            -- Detect rising edge of servo_go
            ------------------------------------------------

            if servo_go = '1' and go_prev = '0' then

                requested_angle :=
                    to_integer(unsigned(servo_angle));


                -- Limit requested angle to 0..180
                if requested_angle > 180 then

                    requested_angle := 180;

                end if;


                -- Calculate movement distance
                if requested_angle >= angle_reg then

                    angle_difference :=
                        requested_angle - angle_reg;

                else

                    angle_difference :=
                        angle_reg - requested_angle;

                end if;


                -- Update servo target angle
                angle_reg <= requested_angle;


                -- Calculate required settling time
                settle_limit <=
                    (PERIOD_CYCLES - 1) +
                    (angle_difference * CYC_PER_DEG);


                -- Start movement timing
                settle_count <= 0;

                busy <= '1';

            elsif busy = '1' then


                ------------------------------------------------
                -- Wait until servo movement time is completed
                ------------------------------------------------

                if settle_count >= settle_limit then

                    settle_count <= 0;

                    busy <= '0';

                    servo_done_reg <= '1';

                else

                    settle_count <= settle_count + 1;

                end if;

            end if;

        end if;

    end process;


    ------------------------------------------------
    -- Output completion signal
    ------------------------------------------------

    servo_done <= servo_done_reg;

end architecture rtl;




-- =========================================================
-- MEMBER 3: ULTRASONIC SENSOR UNIT
-- Entity: ultrasonic_unit
-- Purpose: HC-SR04 distance measurement
-- Clock: 50 MHz
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ultrasonic_unit is
    generic (
        CLK_FREQ_HZ : natural := 50_000_000
    );
    port (
        clk        : in  std_logic;
        n_rst      : in  std_logic;

        meas_start : in  std_logic;
        meas_done  : out std_logic;
        dist       : out std_logic_vector(15 downto 0);

        sensor_trig : out std_logic;
        sensor_echo : in  std_logic;

        demo_mode : in std_logic;
        demo_dist : in std_logic_vector(15 downto 0)
    );
end entity ultrasonic_unit;

architecture rtl of ultrasonic_unit is

    constant TRIG_CYCLES : natural :=
        (CLK_FREQ_HZ / 1_000_000) * 10;

    -- HC-SR04: approximately 58 microseconds per centimeter
    constant CYCLES_PER_CM : natural :=
        (CLK_FREQ_HZ / 1_000_000) * 58;

    -- Maximum Echo wait time: 30 milliseconds
    constant TIMEOUT_CYCLES : natural :=
        (CLK_FREQ_HZ / 1_000_000) * 30_000;

	type state_type is (
		 IDLE,
		 TRIGGER,
		 WAIT_ECHO,
		 MEASURE,
		 CONVERT
	);
	
    constant COOL_CYCLES : natural := (CLK_FREQ_HZ / 1000) * 60;	

    signal state : state_type := IDLE;

    signal trig_count : natural range 0 to TRIG_CYCLES-1 := 0;

    signal wait_count : natural range 0 to TIMEOUT_CYCLES := 0;

    signal echo_count : natural range 0 to TIMEOUT_CYCLES := 0;

    signal start_prev : std_logic := '0';
	 
	     -- Echo input synchronizer (2 flip-flops)
    signal echo_s1 : std_logic := '0';
    signal echo_s2 : std_logic := '0';

    -- Minimum 60 ms between measurements (HC-SR04 recommendation)

    signal cool    : natural range 0 to COOL_CYCLES := 0;
	 
    signal pending : std_logic := '0';

    signal dist_reg : std_logic_vector(15 downto 0) :=
        (others => '0');

    signal meas_done_reg : std_logic := '0';
	 
	 signal remaining_count : natural range 0 to TIMEOUT_CYCLES := 0;

    signal measured_cm_reg : natural range 0 to 400 := 0;
	 
begin

    -- Trigger is HIGH only during the TRIGGER state
    sensor_trig <= '1' when state = TRIGGER else '0';

    dist <= dist_reg;
    meas_done <= meas_done_reg;

    process(clk, n_rst)

    begin

        if n_rst = '0' then

            state <= IDLE;

            trig_count <= 0;
            wait_count <= 0;
            echo_count <= 0;
				
				remaining_count <= 0;
            measured_cm_reg <= 0;

            start_prev <= '0';
				
				echo_s1 <= '0';
            echo_s2 <= '0';
            cool    <= 0;
            pending <= '0';

            dist_reg <= (others => '0');

        elsif rising_edge(clk) then

            meas_done_reg <= '0';
				
            start_prev <= meas_start;
				
				echo_s1 <= sensor_echo;
            echo_s2 <= echo_s1;

            if cool > 0 then
                cool <= cool - 1;
            end if;

            case state is

                -- =====================================
                -- IDLE: Wait for a new measurement
                -- =====================================
                when IDLE =>

                    trig_count <= 0;
                    wait_count <= 0;
                    echo_count <= 0;

                    if (meas_start = '1' and start_prev = '0') or pending = '1' then

                        if demo_mode = '1' then

                            dist_reg <= demo_dist;
                            meas_done_reg <= '1';
                            pending <= '0';

                        elsif cool = 0 then

                            state <= TRIGGER;
                            cool <= COOL_CYCLES;
                            pending <= '0';

                        else

                            -- Too soon after previous measurement: wait
                            pending <= '1';

                        end if;

                    end if;

                -- =====================================
                -- TRIGGER: Send 10 us pulse
                -- =====================================
                when TRIGGER =>

                    if trig_count = TRIG_CYCLES - 1 then

                        trig_count <= 0;
                        wait_count <= 0;

                        state <= WAIT_ECHO;

                    else

                        trig_count <= trig_count + 1;

                    end if;


                -- =====================================
                -- WAIT_ECHO: Wait for Echo HIGH
                -- =====================================
                when WAIT_ECHO =>

						  if echo_s2 = '1' then

							   echo_count <= 0;
							   wait_count <= 0;
							   state <= MEASURE;

                    elsif wait_count = TIMEOUT_CYCLES - 1 then

                        dist_reg <= (others => '0');
                        meas_done_reg <= '1';

                        wait_count <= 0;
                        state <= IDLE;

                    else

                        wait_count <= wait_count + 1;

                    end if;


                -- =====================================
                -- MEASURE: Count Echo HIGH duration
                -- =====================================
					 when MEASURE =>

						  if echo_s2 = '0' then

							   remaining_count <= echo_count;
							   measured_cm_reg <= 0;

							   state <= CONVERT;

						  elsif echo_count = TIMEOUT_CYCLES then

							   dist_reg <= (others => '0');
							   meas_done_reg <= '1';

							   echo_count <= 0;
							   state <= IDLE;

						  else

							   echo_count <= echo_count + 1;

						  end if;
						  
						  
					when CONVERT =>

						 if measured_cm_reg >= 400 then

							  dist_reg <= std_logic_vector(
									to_unsigned(400, 16)
							  );

							  meas_done_reg <= '1';
							  state <= IDLE;

						 elsif remaining_count >= CYCLES_PER_CM then

							  remaining_count <= remaining_count - CYCLES_PER_CM;

							  measured_cm_reg <= measured_cm_reg + 1;

						 else

							  dist_reg <= std_logic_vector(
									to_unsigned(measured_cm_reg, 16)
							  );

							  meas_done_reg <= '1';
							  state <= IDLE;

						 end if;


                when others =>

                    state <= IDLE;

            end case;

        end if;

    end process;

end architecture rtl;




-- =========================================================
-- MEMBER 3: BUZZER UNIT
-- Entity: buzzer_unit
-- Purpose: Generate audible alarm tones
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity buzzer_unit is
    generic (
        CLK_FREQ_HZ : natural := 50_000_000;
        TONE_FREQ_HZ : natural := 2_000
    );
    port (
        clk        : in  std_logic;
        n_rst      : in  std_logic;
        alarm_lvl  : in  std_logic_vector(1 downto 0);
        buzzer_out : out std_logic
    );
end entity buzzer_unit;

architecture rtl of buzzer_unit is

    constant TONE_HALF_PERIOD : natural :=
        CLK_FREQ_HZ / (2 * TONE_FREQ_HZ);

    constant SLOW_PERIOD : natural :=
        CLK_FREQ_HZ / 2;

    constant FAST_PERIOD : natural :=
        CLK_FREQ_HZ / 8;

    signal tone_count : natural range 0 to TONE_HALF_PERIOD-1 := 0;

    signal pattern_count : natural range 0 to SLOW_PERIOD-1 := 0;

    signal tone_reg : std_logic := '0';
    signal beep_enable : std_logic := '0';

begin

    process(clk, n_rst)
    begin

        if n_rst = '0' then

            tone_count <= 0;
            pattern_count <= 0;
            tone_reg <= '0';
            beep_enable <= '0';

        elsif rising_edge(clk) then

            -- Generate 2 kHz tone
            if tone_count = TONE_HALF_PERIOD - 1 then
                tone_count <= 0;
                tone_reg <= not tone_reg;
            else
                tone_count <= tone_count + 1;
            end if;

            case alarm_lvl is

                when "00" =>
                    beep_enable <= '0';
                    pattern_count <= 0;

                when "01" =>
                    if pattern_count >= SLOW_PERIOD - 1 then
                        pattern_count <= 0;
                        beep_enable <= not beep_enable;
                    else
                        pattern_count <= pattern_count + 1;
                    end if;

                when "10" =>
                    if pattern_count >= FAST_PERIOD - 1 then
                        pattern_count <= 0;
                        beep_enable <= not beep_enable;
                    else
                        pattern_count <= pattern_count + 1;
                    end if;

                when "11" =>
                    beep_enable <= '1';
                    pattern_count <= 0;

                when others =>
                    beep_enable <= '0';
                    pattern_count <= 0;

            end case;

        end if;

    end process;

    buzzer_out <= not (tone_reg and beep_enable);

end architecture rtl;




-- =========================================================
-- MEMBER 3: SEVEN SEGMENT DISPLAY
-- Entity: seg_display
-- Purpose: Display distance and angle on 4 digits
-- Common Anode: active LOW
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity seg_display is
    generic (
        CLK_FREQ_HZ : natural := 50_000_000
    );
    port (
        clk       : in  std_logic;
        n_rst     : in  std_logic;

        angle_in  : in  std_logic_vector(15 downto 0);
        dist_in   : in  std_logic_vector(15 downto 0);
        show_area : in  std_logic;

        seg_out   : out std_logic_vector(6 downto 0);
        seg_sel   : out std_logic_vector(3 downto 0);
        seg_dp    : out std_logic
    );
end entity seg_display;

architecture rtl of seg_display is

    constant REFRESH_COUNT : natural := CLK_FREQ_HZ / 4000;

    signal refresh_counter : natural range 0 to REFRESH_COUNT-1 := 0;

    signal digit_select : unsigned(1 downto 0) := "00";

    signal digit_value : natural range 0 to 9 := 0;

    signal angle_value : natural range 0 to 9999 := 0;
    signal distance_value : natural range 0 to 9999 := 0;

    signal display_value : natural range 0 to 9999 := 0;

    signal segments : std_logic_vector(6 downto 0);

begin

    angle_value <= to_integer(unsigned(angle_in)) mod 10000;
    distance_value <= to_integer(unsigned(dist_in)) mod 10000;

    process(clk, n_rst)
    begin

        if n_rst = '0' then

            refresh_counter <= 0;
            digit_select <= "00";

        elsif rising_edge(clk) then

            if refresh_counter = REFRESH_COUNT - 1 then

                refresh_counter <= 0;
                digit_select <= digit_select + 1;

            else

                refresh_counter <= refresh_counter + 1;

            end if;

        end if;

    end process;

    -- Select which value and decimal digit to display
    process(digit_select, angle_value, distance_value)

    begin

        case digit_select is

            when "00" =>
                display_value <= distance_value;

            when "01" =>
                display_value <= distance_value;

            when "10" =>
                display_value <= angle_value;

            when "11" =>
                display_value <= angle_value;

            when others =>
                display_value <= 0;

        end case;

    end process;

    process(digit_select, display_value)

        variable temp_value : natural;

    begin

        temp_value := display_value;

        case digit_select is

            when "00" =>
                digit_value <= temp_value mod 10;

            when "01" =>
                digit_value <= (temp_value / 10) mod 10;

            when "10" =>
                digit_value <= temp_value mod 10;

            when "11" =>
                digit_value <= (temp_value / 10) mod 10;

            when others =>
                digit_value <= 0;

        end case;

    end process;

    -- Seven segment decoder (active LOW)
    process(digit_value)
    begin

        case digit_value is

            when 0 => segments <= "1000000";
            when 1 => segments <= "1111001";
            when 2 => segments <= "0100100";
            when 3 => segments <= "0110000";
            when 4 => segments <= "0011001";
            when 5 => segments <= "0010010";
            when 6 => segments <= "0000010";
            when 7 => segments <= "1111000";
            when 8 => segments <= "0000000";
            when 9 => segments <= "0010000";

            when others => segments <= "1111111";

        end case;

    end process;

    -- After the scan show the covered area " 180", otherwise angle + distance
    seg_out <= segments  when show_area = '0' else
               "1000000" when digit_select = "00" else   -- 0
               "0000000" when digit_select = "01" else   -- 8
               "1111001" when digit_select = "10" else   -- 1
               "1111111";                                -- blank
	 
	 -- Decimal point (active LOW) = "+100" marker on the tens digit
    seg_dp <= '0' when show_area = '0' and
                       ((digit_select = "01" and unsigned(dist_in) >= 100) or
                        (digit_select = "11" and unsigned(angle_in) >= 100))
              else '1';

    -- Digit enable (active LOW)
    with digit_select select
        seg_sel <=
            "1110" when "00",
            "1101" when "01",
            "1011" when "10",
            "0111" when "11",
            "1111" when others;

end architecture rtl;




-- =========================================================
-- MEMBER 4: LCD MESSAGE ROM
-- Entity: msg_rom
-- Purpose:
-- Stores 16x2 LCD messages.
-- Each message contains 32 characters.
-- Dynamic placeholders are replaced by lcd_controller.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity msg_rom is
    port (
        msg : in  std_logic_vector(3 downto 0);
        idx : in  unsigned(4 downto 0);
        ch  : out std_logic_vector(7 downto 0)
    );
end entity msg_rom;

architecture rtl of msg_rom is

    -- Pad strings to 16 characters
    function pad16(s : string) return string is
        variable r : string(1 to 16) := (others => ' ');
        variable j : integer := 1;
    begin
        for i in s'range loop
            if j <= 16 then
                r(j) := s(i);
            end if;
            j := j + 1;
        end loop;
        return r;
    end function;

    -- Special LCD characters
    constant DEG : character := character'val(223);

    -- Dynamic digit placeholders
    constant AH : character := character'val(1);
    constant AT : character := character'val(2);
    constant AU : character := character'val(3);

    constant DH : character := character'val(4);
    constant DT : character := character'val(5);
    constant DU : character := character'val(6);

    constant MH : character := character'val(7);
    constant MT : character := character'val(8);
    constant MU : character := character'val(9);

    type line_arr is array (0 to 15) of string(1 to 16);

    -- LCD Line 1 Messages
	 constant LINE1 : line_arr := (

	  0  => pad16(" "),
	  1  => pad16("Reading space..."),
	  2  => pad16("Guarding..."),
	  3  => pad16("NEW OBJECT!"),
	  4  => pad16("Sensor FAIL"),
	  5  => pad16("Servo FAIL"),
	  6  => pad16("Memory FAIL"),
	  7  => pad16("Self-test OK"),
	  8  => pad16("Moved: " & MH & MT & MU & " deg"),
	  9  => pad16("DEMO MODE"),
	  10 => pad16("CTRL: MICROPROG"),
	  11 => pad16("CTRL: HARDWIRED"),
	  12 => pad16("Reading done"),

	  others => pad16(" ")
    );

    -- LCD Line 2 Messages
		 constant LINE2 : line_arr := (

		  0  => pad16(" "),
		  1  => pad16("Done: " & DH & DT & DU & "%"),
		  2  => pad16("Area is clear"),
		  3  => pad16(
				"ANG:" & AH & AT & AU &
				DEG & " D:" & DH & DT & DU & "cm"
		  ),
		  4  => pad16("Check echo wire"),
		  5  => pad16("Check servo wire"),
		  6  => pad16("Map RAM error"),
		  7  => pad16("All parts good"),
		  8  => pad16(
				"ANG:" & AH & AT & AU &
				DEG & " D:" & DH & DT & DU & "cm"
		  ),
		  9  => pad16("Fake distance"),
		  10 => pad16("Cyc/loop: " & DH & DT & DU),
		  11 => pad16("Cyc/loop: " & DH & DT & DU),
		  12 => pad16("Scanned: 180" & DEG),

		  others => pad16(" ")
	 );
		 
begin

    -- Select character according to message ID and index
    process(msg, idx)

        variable m : integer range 0 to 15;
        variable i : integer range 0 to 31;
        variable c : character;

    begin

        m := to_integer(unsigned(msg));
        i := to_integer(idx);

        if i < 16 then
            c := LINE1(m)(i + 1);

        elsif i < 32 then
            c := LINE2(m)(i - 15);

        else
            c := ' ';
        end if;

        ch <= std_logic_vector(
            to_unsigned(character'pos(c), 8)
        );

    end process;

end architecture rtl;





-- =========================================================
-- MEMBER 5: LCD CONTROLLER
-- Entity: lcd_controller
-- Purpose:
-- Controls HD44780 16x2 LCD.
-- Initializes LCD and displays 32-character messages.
-- Replaces dynamic placeholders with angle and distance digits.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;



entity lcd_controller is
    generic (
        CLK_HZ : integer := 50000000
    );
    port (
        clk       : in  std_logic;
        rst       : in  std_logic;

        lcd_wr    : in  std_logic;
        lcd_msg   : in  std_logic_vector(3 downto 0);

        angle     : in  std_logic_vector(15 downto 0);
        dist      : in  std_logic_vector(15 downto 0);
        moved     : in  std_logic_vector(15 downto 0);

        busy      : out std_logic;
        done      : out std_logic;

        lcd_data  : out std_logic_vector(3 downto 0);
        lcd_rs    : out std_logic;
        lcd_en    : out std_logic;

        lcd_on    : out std_logic;
        lcd_blon  : out std_logic
    );
end entity lcd_controller;


architecture rtl of lcd_controller is

    -- Timing constants for 50 MHz clock
    constant POWER_WAIT      : integer := CLK_HZ / 20;
    constant INIT_FIRST_WAIT : integer := CLK_HZ / 240;
    constant INIT_NEXT_WAIT  : integer := CLK_HZ / 10000;

    constant CHAR_WAIT       : integer := CLK_HZ / 25000;
    constant CLEAR_WAIT      : integer := CLK_HZ / 500;

    constant SETUP_WAIT      : integer := CLK_HZ / 1000000;
    constant EN_HIGH_WAIT    : integer := CLK_HZ / 1000000;


    type state_type is (
        WAIT_POWER,

        INIT_LOAD,
        INIT_RAW_SETUP,
        INIT_RAW_SETUP_WAIT,
        INIT_RAW_HIGH,
        INIT_RAW_HIGH_WAIT,
        INIT_RAW_DELAY,

        IDLE,
		  BCD_START,
        BCD_CONVERT,

        LINE1_LOAD,
        LINE2_LOAD,
        CHAR_LOAD,

        SEND_HIGH_SETUP,
        HIGH_SETUP_WAIT,
        PULSE_HIGH,
        PULSE_HIGH_WAIT,

        SEND_LOW_SETUP,
        LOW_SETUP_WAIT,
        PULSE_LOW,
        PULSE_LOW_WAIT,

        BYTE_DELAY,
        FINISH
    );

    signal state : state_type := WAIT_POWER;


    -- Counters
    signal timer      : integer range 0 to CLK_HZ := 0;
    signal init_index : integer range 0 to 7 := 0;
    signal char_index : integer range 0 to 31 := 0;


    -- Message registers
    signal msg_reg   : std_logic_vector(3 downto 0) := (others => '0');
    signal angle_reg : unsigned(15 downto 0) := (others => '0');
    signal dist_reg  : unsigned(15 downto 0) := (others => '0');
	 
	 -- Sequential Binary to BCD conversion
    signal angle_shift : unsigned(8 downto 0) := (others => '0');
    signal dist_shift  : unsigned(8 downto 0) := (others => '0');

    signal angle_bcd_reg : unsigned(11 downto 0) := (others => '0');
    signal dist_bcd_reg  : unsigned(11 downto 0) := (others => '0');

    signal moved_reg     : unsigned(15 downto 0) := (others => '0');
    signal moved_shift   : unsigned(8 downto 0) := (others => '0');
    signal moved_bcd_reg : unsigned(11 downto 0) := (others => '0');

    signal bcd_count : integer range 0 to 8 := 0;


    -- Message ROM
    signal rom_idx : unsigned(4 downto 0) := (others => '0');
    signal rom_ch  : std_logic_vector(7 downto 0);


    -- LCD registers
    signal byte_reg : std_logic_vector(7 downto 0) := (others => '0');
    signal data_reg : std_logic_vector(3 downto 0) := (others => '0');
    signal rs_reg   : std_logic := '0';


    -- Convert one BCD digit to ASCII
    function digit_ascii(
        digit : std_logic_vector(3 downto 0)
    ) return std_logic_vector is
    begin
        return x"3" & digit;
    end function;


    -- Select the required decimal digit
    function display_char(
        c : std_logic_vector(7 downto 0);
        a : unsigned(11 downto 0);
        d : unsigned(11 downto 0);
        m : unsigned(11 downto 0)
    ) return std_logic_vector is
    begin

        case c is

            when x"01" =>
                return digit_ascii(std_logic_vector(a(11 downto 8)));

            when x"02" =>
                return digit_ascii(std_logic_vector(a(7 downto 4)));

            when x"03" =>
                return digit_ascii(std_logic_vector(a(3 downto 0)));

            when x"04" =>
                return digit_ascii(std_logic_vector(d(11 downto 8)));

            when x"05" =>
                return digit_ascii(std_logic_vector(d(7 downto 4)));

            when x"06" =>
                return digit_ascii(std_logic_vector(d(3 downto 0)));

            when x"07" =>
                return digit_ascii(std_logic_vector(m(11 downto 8)));

            when x"08" =>
                return digit_ascii(std_logic_vector(m(7 downto 4)));

            when x"09" =>
                return digit_ascii(std_logic_vector(m(3 downto 0)));

            when others =>
                return c;

        end case;

    end function;


begin

    -- Message ROM
    u_msg_rom : entity work.msg_rom
        port map (
            msg => msg_reg,
            idx => rom_idx,
            ch  => rom_ch
        );


    -- Fixed LCD control signals
    lcd_on   <= '1';
    lcd_blon <= '1';

    -- LCD outputs
    lcd_data <= data_reg;
    lcd_rs   <= rs_reg;

    busy <= '0' when state = IDLE else '1';
    done <= '1' when state = FINISH else '0';


    -- Main LCD controller
    process(clk, rst)
	 
	     variable angle_bcd_tmp : unsigned(11 downto 0);
        variable dist_bcd_tmp  : unsigned(11 downto 0);
        variable moved_bcd_tmp : unsigned(11 downto 0);

    begin

        if rst = '1' then

            state <= WAIT_POWER;

            timer      <= 0;
            init_index <= 0;
            char_index <= 0;

            rom_idx <= (others => '0');

            msg_reg   <= (others => '0');
            angle_reg <= (others => '0');
            dist_reg  <= (others => '0');
            moved_reg     <= (others => '0');
            moved_shift   <= (others => '0');
            moved_bcd_reg <= (others => '0');

            byte_reg <= (others => '0');
            data_reg <= (others => '0');
            rs_reg   <= '0';

            lcd_en <= '0';
				
				angle_shift   <= (others => '0');
            dist_shift    <= (others => '0');

            angle_bcd_reg <= (others => '0');
            dist_bcd_reg  <= (others => '0');

            bcd_count <= 0;


        elsif rising_edge(clk) then

            case state is


                -- =================================
                -- POWER-UP WAIT
                -- =================================

                when WAIT_POWER =>

                    lcd_en <= '0';
                    rs_reg <= '0';

                    if timer < POWER_WAIT then

                        timer <= timer + 1;

                    else

                        timer <= 0;
                        init_index <= 0;

                        state <= INIT_LOAD;

                    end if;


                -- =================================
                -- INITIALIZATION LOAD
                -- =================================

                when INIT_LOAD =>

                    rs_reg <= '0';

                    if init_index < 4 then

                        -- Raw 4-bit initialization:
                        -- 3, 3, 3, 2

                        if init_index = 3 then
                            byte_reg <= x"20";
                        else
                            byte_reg <= x"30";
                        end if;

                        state <= INIT_RAW_SETUP;

                    else

                        -- Normal 4-bit commands

                        case init_index is

                            when 4 =>
                                byte_reg <= x"28";

                            when 5 =>
                                byte_reg <= x"0C";

                            when 6 =>
                                byte_reg <= x"06";

                            when others =>
                                byte_reg <= x"01";

                        end case;

                        state <= SEND_HIGH_SETUP;

                    end if;


                -- =================================
                -- RAW INITIALIZATION NIBBLE
                -- =================================

                when INIT_RAW_SETUP =>

                    data_reg <= byte_reg(7 downto 4);

                    timer <= 0;

                    state <= INIT_RAW_SETUP_WAIT;


                when INIT_RAW_SETUP_WAIT =>

                    if timer < SETUP_WAIT then

                        timer <= timer + 1;

                    else

                        timer <= 0;

                        state <= INIT_RAW_HIGH;

                    end if;


                when INIT_RAW_HIGH =>

                    lcd_en <= '1';

                    timer <= 0;

                    state <= INIT_RAW_HIGH_WAIT;


                when INIT_RAW_HIGH_WAIT =>

                    if timer < EN_HIGH_WAIT then

                        timer <= timer + 1;

                    else

                        lcd_en <= '0';

                        timer <= 0;

                        state <= INIT_RAW_DELAY;

                    end if;


                when INIT_RAW_DELAY =>

                    if init_index = 0 then

                        if timer < INIT_FIRST_WAIT then

                            timer <= timer + 1;

                        else

                            timer <= 0;

                            init_index <= init_index + 1;

                            state <= INIT_LOAD;

                        end if;

                    else

                        if timer < INIT_NEXT_WAIT then

                            timer <= timer + 1;

                        else

                            timer <= 0;

                            init_index <= init_index + 1;

                            state <= INIT_LOAD;

                        end if;

                    end if;


                -- =================================
                -- IDLE
                -- =================================

                when IDLE =>
                    lcd_en <= '0';
                    timer <= 0;

                    if lcd_wr = '1' then

                        msg_reg <= lcd_msg;

                        -- Limit angle to 180 degrees
                        if unsigned(angle) > to_unsigned(180, 16) then
                            angle_reg <= to_unsigned(180, 16);
                        else
                            angle_reg <= unsigned(angle);
                        end if;

                        -- Limit distance to 400 cm
                        if unsigned(dist) > to_unsigned(400, 16) then
                            dist_reg <= to_unsigned(400, 16);
                        else
                            dist_reg <= unsigned(dist);
                        end if;

                        moved_reg <= unsigned(moved);

                        char_index <= 0;
                        state <= BCD_START;

                    end if;
						  
						  
						                  -- Initialize BCD conversion
                when BCD_START =>

                    angle_shift <= angle_reg(8 downto 0);
                    dist_shift  <= dist_reg(8 downto 0);

                    angle_bcd_reg <= (others => '0');
                    dist_bcd_reg  <= (others => '0');

                    moved_shift   <= moved_reg(8 downto 0);
                    moved_bcd_reg <= (others => '0');

                    bcd_count <= 0;

                    state <= BCD_CONVERT;


                -- Sequential Double Dabble conversion
                when BCD_CONVERT =>

                    angle_bcd_tmp := angle_bcd_reg;
                    dist_bcd_tmp  := dist_bcd_reg;

                    -- Adjust angle BCD digits
                    for i in 0 to 2 loop

                        if angle_bcd_tmp(i*4+3 downto i*4)
                            > to_unsigned(4, 4) then

                            angle_bcd_tmp(i*4+3 downto i*4) :=
                                angle_bcd_tmp(i*4+3 downto i*4)
                                + to_unsigned(3, 4);

                        end if;

                    end loop;

                    -- Adjust distance BCD digits
                    for i in 0 to 2 loop

                        if dist_bcd_tmp(i*4+3 downto i*4)
                            > to_unsigned(4, 4) then

                            dist_bcd_tmp(i*4+3 downto i*4) :=
                                dist_bcd_tmp(i*4+3 downto i*4)
                                + to_unsigned(3, 4);

                        end if;

                    end loop;

                    -- Adjust and shift the moved-degrees digits
                    moved_bcd_tmp := moved_bcd_reg;
                    for i in 0 to 2 loop
                        if moved_bcd_tmp(i*4+3 downto i*4) > to_unsigned(4, 4) then
                            moved_bcd_tmp(i*4+3 downto i*4) :=
                                moved_bcd_tmp(i*4+3 downto i*4) + to_unsigned(3, 4);
                        end if;
                    end loop;
                    moved_bcd_reg <= moved_bcd_tmp(10 downto 0) & moved_shift(8);
                    moved_shift   <= moved_shift(7 downto 0) & '0';

                    -- Shift in next binary bit
                    angle_bcd_reg <=
                        angle_bcd_tmp(10 downto 0) & angle_shift(8);

                    dist_bcd_reg <=
                        dist_bcd_tmp(10 downto 0) & dist_shift(8);

                    angle_shift <= angle_shift(7 downto 0) & '0';
                    dist_shift  <= dist_shift(7 downto 0) & '0';

                    if bcd_count = 8 then

                        bcd_count <= 0;
                        state <= LINE1_LOAD;

                    else

                        bcd_count <= bcd_count + 1;

                    end if;


                -- =================================
                -- LINE 1 CURSOR
                -- =================================

                when LINE1_LOAD =>

                    byte_reg <= x"80";

                    rs_reg <= '0';

                    rom_idx <= to_unsigned(0, 5);

                    state <= SEND_HIGH_SETUP;


                -- =================================
                -- LINE 2 CURSOR
                -- =================================

                when LINE2_LOAD =>

                    byte_reg <= x"C0";

                    rs_reg <= '0';

                    rom_idx <= to_unsigned(16, 5);

                    state <= SEND_HIGH_SETUP;


                -- =================================
                -- LOAD CHARACTER
                -- =================================

                when CHAR_LOAD =>

                    rs_reg <= '1';

                    byte_reg <= display_char(
                        rom_ch,
                        angle_bcd_reg,
                        dist_bcd_reg,
                        moved_bcd_reg
                    );

                    state <= SEND_HIGH_SETUP;


                -- =================================
                -- SEND HIGH NIBBLE
                -- =================================

                when SEND_HIGH_SETUP =>

                    data_reg <= byte_reg(7 downto 4);

                    timer <= 0;

                    state <= HIGH_SETUP_WAIT;


                when HIGH_SETUP_WAIT =>

                    if timer < SETUP_WAIT then

                        timer <= timer + 1;

                    else

                        timer <= 0;

                        state <= PULSE_HIGH;

                    end if;


                when PULSE_HIGH =>

                    lcd_en <= '1';

                    timer <= 0;

                    state <= PULSE_HIGH_WAIT;


                when PULSE_HIGH_WAIT =>

                    if timer < EN_HIGH_WAIT then

                        timer <= timer + 1;

                    else

                        lcd_en <= '0';

                        timer <= 0;

                        state <= SEND_LOW_SETUP;

                    end if;


                -- =================================
                -- SEND LOW NIBBLE
                -- =================================

                when SEND_LOW_SETUP =>

                    data_reg <= byte_reg(3 downto 0);

                    timer <= 0;

                    state <= LOW_SETUP_WAIT;


                when LOW_SETUP_WAIT =>

                    if timer < SETUP_WAIT then

                        timer <= timer + 1;

                    else

                        timer <= 0;

                        state <= PULSE_LOW;

                    end if;


                when PULSE_LOW =>

                    lcd_en <= '1';

                    timer <= 0;

                    state <= PULSE_LOW_WAIT;


                when PULSE_LOW_WAIT =>

                    if timer < EN_HIGH_WAIT then

                        timer <= timer + 1;

                    else

                        lcd_en <= '0';

                        timer <= 0;

                        state <= BYTE_DELAY;

                    end if;


                -- =================================
                -- BYTE EXECUTION DELAY
                -- =================================

                when BYTE_DELAY =>

                    -- Initialization commands
                    if init_index >= 4 then

                        if init_index = 7 then

                            if timer < CLEAR_WAIT then

                                timer <= timer + 1;

                            else

                                timer <= 0;

                                init_index <= 0;

                                state <= IDLE;

                            end if;

                        else

                            if timer < CHAR_WAIT then

                                timer <= timer + 1;

                            else

                                timer <= 0;

                                init_index <= init_index + 1;

                                state <= INIT_LOAD;

                            end if;

                        end if;


                    -- Normal display
                    else

                        if timer < CHAR_WAIT then

                            timer <= timer + 1;

                        else

                            timer <= 0;

                            -- Cursor command completed
                            if rs_reg = '0' then

                                state <= CHAR_LOAD;


                            -- Last character of line 1
                            elsif char_index = 15 then

                                char_index <= 16;

                                rom_idx <= to_unsigned(16, 5);

                                state <= LINE2_LOAD;


                            -- Continue sending characters
                            elsif char_index < 31 then

                                char_index <= char_index + 1;

                                rom_idx <= to_unsigned(
                                    char_index + 1,
                                    5
                                );

                                state <= CHAR_LOAD;


                            -- Both lines completed
                            else

                                state <= FINISH;

                            end if;

                        end if;

                    end if;


                -- =================================
                -- FINISH
                -- =================================

                when FINISH =>

                    lcd_en <= '0';

                    state <= IDLE;


            end case;

        end if;

    end process;

end architecture rtl;





-- =========================================================
-- MEMBER 5: LCD CONTROLLER WRAPPER
-- Entity: lcd_ctrl
-- Purpose:
-- Connects the shared system interface to M4 lcd_controller.
--
-- Responsibilities:
-- 1. Converts active-low n_rst to active-high rst.
-- 2. Stores LCD requests while the LCD controller is busy.
-- 3. Displays Learning progress as a percentage.
-- 4. Automatically refreshes numeric messages when
--    angle or distance values change.
--
-- Note:
-- cycles is reserved for possible future display use.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity lcd_ctrl is
    generic (
        CLK_HZ : integer := CLK_FREQ
    );
    port (
        clk        : in  std_logic;
        n_rst      : in  std_logic;

        lcd_msg    : in  std_logic_vector(3 downto 0);
        lcd_wr     : in  std_logic;

        show_angle : in  std_logic_vector(15 downto 0);
        show_dist  : in  std_logic_vector(15 downto 0);
        cycles     : in  std_logic_vector(15 downto 0);
        show_moved : in  std_logic_vector(15 downto 0);

        lcd_rs     : out std_logic;
        lcd_en     : out std_logic;
        lcd_data   : out std_logic_vector(3 downto 0)
    );
end entity lcd_ctrl;


architecture rtl of lcd_ctrl is

    -- Reset and LCD controller status
    signal rst  : std_logic;
    signal busy : std_logic;

    -- Internal LCD request signals
    signal wr_r   : std_logic := '0';
    signal msg_o  : std_logic_vector(3 downto 0)  := (others => '0');
    signal ang_o  : std_logic_vector(15 downto 0) := (others => '0');
    signal dist_o : std_logic_vector(15 downto 0) := (others => '0');
    signal moved_o : std_logic_vector(15 downto 0) := (others => '0');

    -- Request management
    signal cur_msg : std_logic_vector(3 downto 0) := (others => '0');
    signal dirty   : std_logic := '0';

    -- Numeric message handling
    signal numeric    : std_logic;

    -- Last displayed values
    signal last_angle : std_logic_vector(15 downto 0) := (others => '0');
    signal last_dist  : std_logic_vector(15 downto 0) := (others => '0');
	 
	 -- Registered display values (pipeline stage)
	signal sampled_angle : std_logic_vector(15 downto 0) := (others => '0');
	signal sampled_dist  : std_logic_vector(15 downto 0) := (others => '0');
	
	  -- Sequential Learning percentage conversion
    signal percent_busy : std_logic := '0';

    signal percent_remaining : unsigned(9 downto 0)
                               := (others => '0');

    signal percent_count : unsigned(6 downto 0)
                           := (others => '0');

    signal percent_work_angle : std_logic_vector(15 downto 0)
                                := (others => '0');

    signal converted_angle : std_logic_vector(15 downto 0)
                             := (others => '0');

begin

    -- Convert active-low reset to active-high reset
    rst <= not n_rst;


    -- Identify messages containing dynamic numeric values
    numeric <= '1' when (
        cur_msg = MSG_LEARNING or
        cur_msg = MSG_INTRUDER or
        cur_msg = MSG_TRACK or
        cur_msg = MSG_CYC_MICRO or
        cur_msg = MSG_CYC_HW
    ) else '0';


    -- =====================================================
    -- SEQUENTIAL LEARNING PERCENTAGE CONVERSION
    -- percentage = (angle * 5) / 9
    -- =====================================================

    process(clk)
        variable angle_value : unsigned(8 downto 0);
        variable angle_10    : unsigned(9 downto 0);
    begin
        if rising_edge(clk) then

            if rst = '1' then

                percent_busy <= '0';
                percent_remaining <= (others => '0');
                percent_count <= (others => '0');

                percent_work_angle <= (others => '0');
                converted_angle <= (others => '0');

                sampled_dist <= (others => '0');

            else

                if cur_msg = MSG_LEARNING then

                    -- Start a new conversion when angle changes
                    if percent_busy = '0' and
                       show_angle /= converted_angle then

                        -- Limit angle to 180 degrees
                        if unsigned(show_angle) >
                           to_unsigned(180, 16) then

                            angle_value := to_unsigned(180, 9);

                        else

                            angle_value :=
                                resize(unsigned(show_angle), 9);

                        end if;

                        angle_10 := resize(angle_value, 10);

                        -- Calculate angle * 5
                        percent_remaining <=
                            angle_10 + shift_left(angle_10, 2);

                        percent_count <= (others => '0');

                        percent_work_angle <=
                            std_logic_vector(resize(angle_value, 16));

                        percent_busy <= '1';

                    elsif percent_busy = '1' then

                        -- Divide by 9 using repeated subtraction
                        if percent_remaining >= to_unsigned(9, 10) then

                            percent_remaining <=
                                percent_remaining - to_unsigned(9, 10);

                            percent_count <= percent_count + 1;

                        else

                            -- Conversion finished
                            sampled_dist <=
                                std_logic_vector(
                                    resize(percent_count, 16)
                                );

                            converted_angle <= percent_work_angle;

                            percent_busy <= '0';

                        end if;

                    end if;

                elsif cur_msg = MSG_CYC_MICRO or cur_msg = MSG_CYC_HW then

                    -- Show control-unit cycles in the distance digits
                    sampled_dist <= cycles;
                    percent_busy <= '0';
                    converted_angle <= (others => '1');

                else

                    -- Intruder / Tracking / other messages
                    sampled_dist <= show_dist;

                    percent_busy <= '0';
                    converted_angle <= (others => '1');

                end if;

            end if;

        end if;
    end process;


    -- =====================================================
    -- LCD REQUEST MANAGEMENT
    -- Saves new requests while the LCD is busy.
    -- Sends pending requests when the LCD becomes available.
    -- =====================================================

	 process (clk)
	 begin

		  if rising_edge(clk) then

			   -- Default write pulse
			   wr_r <= '0';

			   if rst = '1' then

					 dirty         <= '0';
					 cur_msg       <= (others => '0');
					 msg_o         <= (others => '0');
					 ang_o         <= (others => '0');
					 dist_o        <= (others => '0');
					 moved_o       <= (others => '0');

					 last_angle    <= (others => '0');
					 last_dist     <= (others => '0');

					 sampled_angle <= (others => '0');

			   else

					 -- Pipeline stage: capture display values
                sampled_angle <= show_angle;

					 -- Capture a new message request
					 if lcd_wr = '1' then

						  cur_msg <= lcd_msg;
						  dirty   <= '1';

					 -- Detect changes using registered values
					 elsif numeric = '1' and
							 (cur_msg /= MSG_LEARNING or
							  (percent_busy = '0' and
							   show_angle = converted_angle)) and
							 (sampled_angle /= last_angle or
							  sampled_dist /= last_dist) then

						  dirty <= '1';

					 end if;


					 -- Send pending request when LCD is ready
					 if dirty = '1' and
						 busy = '0' and
						 wr_r = '0' and
						 (cur_msg /= MSG_LEARNING or
						  (percent_busy = '0' and
						   show_angle = converted_angle)) then

						  msg_o  <= cur_msg;
						  ang_o  <= sampled_angle;
						  dist_o <= sampled_dist;
						  moved_o <= show_moved;

						  last_angle <= sampled_angle;
						  last_dist  <= sampled_dist;

						  wr_r <= '1';

						  if lcd_wr = '0' then
							   dirty <= '0';
						  end if;

					 end if;

			   end if;

		  end if;

	 end process;


    -- =====================================================
    -- LCD CONTROLLER INSTANCE
    -- Connects this wrapper to MEMBER 4 lcd_controller.
    -- lcd_on and lcd_blon are not connected to the shared
    -- system interface, so they are left open.
    -- =====================================================

    u_lcd : entity work.lcd_controller

        generic map (
            CLK_HZ => CLK_HZ
        )

			port map (
				 clk      => clk,
				 rst      => rst,

				 lcd_wr   => wr_r,
				 lcd_msg  => msg_o,
				 angle    => ang_o,
				 dist     => dist_o,
				 moved    => moved_o,

				 busy     => busy,
				 done     => open,

				 lcd_data => lcd_data,
				 lcd_rs   => lcd_rs,
				 lcd_en   => lcd_en,

				 lcd_on   => open,
				 lcd_blon => open
			);

end architecture rtl;





-- =========================================================
-- MEMBER 5: INTERRUPT CONTROLLER
-- Entity: interrupt_ctrl
-- Purpose:
-- Receives interrupt requests from three sources.
-- Detects rising edges and stores pending interrupts.
-- Selects the highest-priority pending interrupt.
--
-- Interrupt Priority:
-- 1. Intruder  (Highest)
-- 2. Key
-- 3. Timer    (Lowest)
--
-- irq_ack:
-- Clears the highest-priority pending interrupt.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use work.radar_pkg.all;

entity interrupt_ctrl is
    port (
        clk          : in  std_logic;
        n_rst        : in  std_logic;

        irq_intruder : in  std_logic;
        irq_key      : in  std_logic;
        irq_timer    : in  std_logic;

        irq_ack      : in  std_logic;

        irq_req      : out std_logic;
        irq_vec      : out std_logic_vector(1 downto 0)
    );
end entity interrupt_ctrl;


architecture rtl of interrupt_ctrl is

    -- Previous input values for rising-edge detection
    signal prev_intr : std_logic := '0';
    signal prev_key  : std_logic := '0';
    signal prev_tmr  : std_logic := '0';

    -- Pending interrupt flags
    signal pend_intr : std_logic := '0';
    signal pend_key  : std_logic := '0';
    signal pend_tmr  : std_logic := '0';

    -- Selected interrupt vector
    signal vec : std_logic_vector(1 downto 0);

begin

    -- =====================================================
    -- PRIORITY ENCODER
    -- Intruder > Key > Timer
    -- =====================================================

    vec <= VEC_INTRUDER when pend_intr = '1' else
           VEC_KEY      when pend_key  = '1' else
           VEC_TIMER    when pend_tmr  = '1' else
           VEC_NONE;

    irq_vec <= vec;

    -- At least one interrupt is pending
    irq_req <= pend_intr or pend_key or pend_tmr;


    -- =====================================================
    -- INTERRUPT DETECTION AND MANAGEMENT
    -- Detects rising edges and stores pending requests.
    -- irq_ack clears the highest-priority pending request.
    -- =====================================================

    process (clk)
    begin

        if rising_edge(clk) then

            if n_rst = '0' then

                -- Reset previous input states
                prev_intr <= '0';
                prev_key  <= '0';
                prev_tmr  <= '0';

                -- Clear all pending interrupts
                pend_intr <= '0';
                pend_key  <= '0';
                pend_tmr  <= '0';

            else

                -- Save current input states
                prev_intr <= irq_intruder;
                prev_key  <= irq_key;
                prev_tmr  <= irq_timer;


                -- Clear the highest-priority pending interrupt
                if irq_ack = '1' then

                    if pend_intr = '1' then
                        pend_intr <= '0';

                    elsif pend_key = '1' then
                        pend_key <= '0';

                    elsif pend_tmr = '1' then
                        pend_tmr <= '0';

                    end if;

                end if;


                -- Detect new rising edges
                -- A new request takes priority over clearing
                -- the same pending flag in the current clock cycle.

                if irq_intruder = '1' and prev_intr = '0' then
                    pend_intr <= '1';
                end if;

                if irq_key = '1' and prev_key = '0' then
                    pend_key <= '1';
                end if;

                if irq_timer = '1' and prev_tmr = '0' then
                    pend_tmr <= '1';
                end if;

            end if;

        end if;

    end process;

end architecture rtl;





-- =========================================================
-- MEMBER 5: THREAT LOGIC
-- Entity: threat_logic
-- Purpose:
-- Determines the actual alarm level according to
-- the measured distance and the requested alarm level.
--
-- Distance Levels:
-- 1. Distance < 10 cm       : Level 3
-- 2. Distance < 25 cm       : Level 2
-- 3. Distance >= 25 cm      : Level 1
--
-- The actual alarm level is the minimum of:
-- 1. Requested alarm level.
-- 2. Distance-based alarm level.
--
-- LED Output:
-- Level 0 : 000
-- Level 1 : 001
-- Level 2 : 011
-- Level 3 : 111
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity threat_logic is

    generic (
        NEAR_CM : integer := THREAT_NEAR_CM;
        MID_CM  : integer := THREAT_MID_CM
    );

    port (
        dist          : in  std_logic_vector(15 downto 0);
        alarm_lvl_in  : in  std_logic_vector(1 downto 0);

        alarm_lvl_out : out std_logic_vector(1 downto 0);
        led_lvl       : out std_logic_vector(2 downto 0)
    );

end entity threat_logic;


architecture rtl of threat_logic is

begin

    -- =====================================================
    -- THREAT LEVEL CALCULATION
    -- Determines alarm level using distance and request.
    -- =====================================================

    process (dist, alarm_lvl_in)

        variable distance_value : integer;
        variable distance_level : integer range 0 to 3;
        variable requested_lvl  : integer range 0 to 3;
        variable actual_level   : integer range 0 to 3;

    begin

        -- Convert measured distance to integer
        distance_value := to_integer(unsigned(dist));


        -- Determine alarm level according to distance
        if distance_value = 0 then

            distance_level := 1;

        elsif distance_value < NEAR_CM then

            distance_level := 3;

        elsif distance_value < MID_CM then

            distance_level := 2;

        else

            distance_level := 1;

        end if;


        -- Convert requested alarm level
        requested_lvl := to_integer(unsigned(alarm_lvl_in));


        -- Select the actual alarm level
        if requested_lvl = 0 then

            actual_level := 0;

        elsif requested_lvl < distance_level then

            actual_level := requested_lvl;

        else

            actual_level := distance_level;

        end if;


        -- Send actual alarm level to buzzer
        alarm_lvl_out <= std_logic_vector(
            to_unsigned(actual_level, 2)
        );


        -- Generate thermometer LED pattern
        case actual_level is

            when 0 =>
                led_lvl <= "000";

            when 1 =>
                led_lvl <= "001";

            when 2 =>
                led_lvl <= "011";

            when others =>
                led_lvl <= "111";

        end case;

    end process;

end architecture rtl;





-- =========================================================
-- MEMBER 4: BUTTON DEBOUNCE
-- Filters mechanical button bouncing.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;

entity debounce is
    generic (
        N          : integer := 4;
        CLK_HZ     : integer := 50000000;
        MS         : integer := 10;
        ACTIVE_LOW : boolean := true
    );
    port (
        clk   : in  std_logic;
        rst   : in  std_logic;
        raw   : in  std_logic_vector(N - 1 downto 0);
        clean : out std_logic_vector(N - 1 downto 0);
        press : out std_logic_vector(N - 1 downto 0)
    );
end entity debounce;

architecture rtl of debounce is
    constant LIMIT : integer := (CLK_HZ / 1000) * MS;

    type cnt_arr is array (0 to N - 1) of
        integer range 0 to LIMIT;

    signal cnt    : cnt_arr := (others => 0);
    signal s0     : std_logic_vector(N - 1 downto 0) := (others => '0');
    signal s1     : std_logic_vector(N - 1 downto 0) := (others => '0');
    signal stable : std_logic_vector(N - 1 downto 0) := (others => '0');
    signal prev   : std_logic_vector(N - 1 downto 0) := (others => '0');

begin
    clean <= stable;

    process(clk)
    begin
        if rising_edge(clk) then
            if rst = '1' then
                s0     <= (others => '0');
                s1     <= (others => '0');
                stable <= (others => '0');
                prev   <= (others => '0');
                cnt    <= (others => 0);
                press  <= (others => '0');

            else
                if ACTIVE_LOW then
                    s0 <= not raw;
                else
                    s0 <= raw;
                end if;

                s1 <= s0;

                for i in 0 to N - 1 loop
                    if s1(i) = stable(i) then
                        cnt(i) <= 0;

                    elsif cnt(i) >= LIMIT - 1 then
                        stable(i) <= s1(i);
                        cnt(i) <= 0;

                    else
                        cnt(i) <= cnt(i) + 1;
                    end if;
                end loop;

                prev  <= stable;
                press <= stable and (not prev);
            end if;
        end if;
    end process;
end architecture rtl;


-- =========================================================
-- MEMBER 5: KEY DEBOUNCE WRAPPER
-- Converts active-low board buttons to stable active-high.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use work.radar_pkg.all;

entity key_debounce is
    port (
        clk     : in  std_logic;
        n_rst   : in  std_logic;
        key_raw : in  std_logic_vector(3 downto 0);
        key_in  : out std_logic_vector(3 downto 0)
    );
end entity key_debounce;

architecture rtl of key_debounce is
    signal rst : std_logic;

begin
    rst <= not n_rst;

    u_db : entity work.debounce
        generic map (
            N          => 4,
            CLK_HZ     => CLK_FREQ,
            MS         => 10,
            ACTIVE_LOW => true
        )
        port map (
            clk   => clk,
            rst   => rst,
            raw   => key_raw,
            clean => key_in,
            press => open
        );

end architecture rtl;





-- =========================================================
-- MEMBER 5: POWER-ON SELF TEST
-- Entity: self_test
-- Tests Servo, Ultrasonic Sensor and Map RAM
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;
use work.radar_pkg.all;

entity self_test is
    generic (
        SERVO_TIMEOUT  : integer := 1500000;
        SENSOR_TIMEOUT : integer := 2000000;
        HOLD_CYCLES    : integer := 25000000
    );
    port (
        clk            : in  std_logic;
        n_rst          : in  std_logic;
        selftest_start : in  std_logic;
        demo_mode      : in  std_logic;

        -- Servo
        st_servo_angle : out std_logic_vector(15 downto 0);
        st_servo_go    : out std_logic;
        servo_done     : in  std_logic;

        -- Ultrasonic sensor
        st_meas_start  : out std_logic;
        meas_done      : in  std_logic;
        dist           : in  std_logic_vector(15 downto 0);

        -- Map RAM
        st_mem_addr    : out std_logic_vector(7 downto 0);
        st_mem_wdata   : out std_logic_vector(15 downto 0);
        st_mem_we      : out std_logic;
		  st_mem_rd_en   : out std_logic;
        mem_rdata      : in  std_logic_vector(15 downto 0);

        -- Results and indicators
        selftest_res   : out std_logic_vector(2 downto 0);
        selftest_busy  : out std_logic;
        st_lcd_msg     : out std_logic_vector(3 downto 0);
        st_lcd_wr      : out std_logic;
        st_alarm_lvl   : out std_logic_vector(1 downto 0);
        st_led         : out std_logic_vector(3 downto 0)
    );
end entity self_test;


architecture rtl of self_test is

    constant DIST_MIN : integer := 2;
    constant DIST_MAX : integer := 400;

    subtype pattern_t is unsigned(15 downto 0);

    type state_t is (
        S_START,
        S_SERVO_GO,
        S_SERVO_WAIT,
        S_SENS_GO,
        S_SENS_WAIT,
        S_MEM_WR,
        S_MEM_RD_SET,
        S_MEM_RD_WAIT,
        S_MEM_RD_CHK,
        S_REPORT,
        S_HOLD,
        S_DONE
    );

    signal state : state_t := S_DONE;

    signal timer   : integer range 0 to 2**30 := 0;
    signal addr    : integer range 0 to MAP_SIZE - 1 := 0;
    signal pat_idx : integer range 0 to 1 := 0;

    signal mem_ok_i : std_logic := '1';
    signal res      : std_logic_vector(2 downto 0) := "000";

    signal angle_r : unsigned(15 downto 0) := (others => '0');

    signal go_r, meas_r, we_r, lcdwr_r : std_logic := '0';
	 signal re_r : std_logic := '0';

    signal addr_r  : unsigned(7 downto 0) := (others => '0');
    signal wdata_r : unsigned(15 downto 0) := (others => '0');

    signal msg_r   : std_logic_vector(3 downto 0) := (others => '0');
    signal alarm_r : std_logic_vector(1 downto 0) := "00";

    function pattern(i : integer) return pattern_t is
    begin
        if i = 0 then
            return x"A5A5";
        else
            return x"5A5A";
        end if;
    end function;

begin

    st_servo_angle <= std_logic_vector(angle_r);
    st_servo_go    <= go_r;

    st_meas_start  <= meas_r;

    st_mem_addr  <= std_logic_vector(addr_r);
    st_mem_wdata <= std_logic_vector(wdata_r);
    st_mem_we    <= we_r;
	 st_mem_rd_en <= re_r;

    st_lcd_msg <= msg_r;
    st_lcd_wr  <= lcdwr_r;

    st_alarm_lvl <= alarm_r;

    selftest_res  <= res;
    st_led        <= '0' & res;

    selftest_busy <= '0' when state = S_DONE else '1';


    process(clk)

        variable d        : integer;
        variable r        : std_logic_vector(2 downto 0);
        variable expected : unsigned(15 downto 0);

    begin

        if rising_edge(clk) then

            -- Default one-cycle pulses
            go_r    <= '0';
            meas_r  <= '0';
            we_r    <= '0';
            lcdwr_r <= '0';
				re_r    <= '0';

            if n_rst = '0' then

                state   <= S_DONE;
                res     <= "000";
                alarm_r <= "00";
                timer   <= 0;

            else

                case state is

                    -- START
                    when S_START =>

                        res      <= "000";
                        alarm_r  <= "00";
                        timer    <= 0;
                        addr     <= 0;
                        pat_idx  <= 0;
                        mem_ok_i <= '1';

                        angle_r <= to_unsigned(90, 16);

                        state <= S_SERVO_GO;


                    -- SERVO TEST
                    when S_SERVO_GO =>

                        go_r  <= '1';
                        timer <= 0;

                        state <= S_SERVO_WAIT;


                    when S_SERVO_WAIT =>

                        if servo_done = '1' then

                            res(0) <= '1';
                            timer  <= 0;

                            state <= S_SENS_GO;

                        elsif timer >= SERVO_TIMEOUT then

                            timer <= 0;
                            state <= S_SENS_GO;

                        else

                            timer <= timer + 1;

                        end if;


                    -- SENSOR TEST
                    when S_SENS_GO =>

                        meas_r <= '1';
                        timer  <= 0;

                        state <= S_SENS_WAIT;


                    when S_SENS_WAIT =>

                        if meas_done = '1' then

                            d := to_integer(unsigned(dist));

                            if demo_mode = '1' or
                               (d >= DIST_MIN and d <= DIST_MAX) then

                                res(1) <= '1';

                            end if;

                            timer <= 0;
                            state <= S_MEM_WR;

                        elsif timer >= SENSOR_TIMEOUT then

                            if demo_mode = '1' then
                                res(1) <= '1';
                            end if;

                            timer <= 0;
                            state <= S_MEM_WR;

                        else

                            timer <= timer + 1;

                        end if;


                    -- MEMORY WRITE TEST
                    when S_MEM_WR =>

                        we_r    <= '1';

                        addr_r  <= to_unsigned(addr, 8);

                        wdata_r <= pattern(pat_idx) xor
                                   to_unsigned(addr, 16);

                        if addr = MAP_SIZE - 1 then

                            addr <= 0;
                            state <= S_MEM_RD_SET;

                        else

                            addr <= addr + 1;

                        end if;


                    -- MEMORY READ ADDRESS
                    when S_MEM_RD_SET =>

                        addr_r <= to_unsigned(addr, 8);
								re_r   <= '1';

                        state <= S_MEM_RD_WAIT;


                    -- WAIT FOR SYNCHRONOUS RAM
                    when S_MEM_RD_WAIT =>

                        state <= S_MEM_RD_CHK;


                    -- CHECK MEMORY DATA
                    when S_MEM_RD_CHK =>

                        expected := pattern(pat_idx) xor
                                    to_unsigned(addr, 16);

                        if unsigned(mem_rdata) /= expected then

                            mem_ok_i <= '0';

                        end if;

                        if addr = MAP_SIZE - 1 then

                            addr <= 0;

                            if pat_idx = 0 then

                                pat_idx <= 1;
                                state <= S_MEM_WR;

                            else

                                state <= S_REPORT;

                            end if;

                        else

                            addr <= addr + 1;
                            state <= S_MEM_RD_SET;

                        end if;


                    -- REPORT RESULTS
                    when S_REPORT =>

                        r := res;
                        r(2) := mem_ok_i;

                        res <= r;

                        if r(1) = '0' then

                            msg_r <= MSG_SENSOR_FAIL;

                        elsif r(0) = '0' then

                            msg_r <= MSG_SERVO_FAIL;

                        elsif r(2) = '0' then

                            msg_r <= MSG_MEM_FAIL;

                        else

                            msg_r <= MSG_SELFTEST_OK;

                        end if;

                        lcdwr_r <= '1';

                        if r = "111" then
                            alarm_r <= "00";
                        else
                            alarm_r <= "01";
                        end if;

                        timer <= 0;
                        state <= S_HOLD;


                    -- HOLD RESULT
                    when S_HOLD =>

                        if timer >= HOLD_CYCLES then

                            alarm_r <= "00";
                            state <= S_DONE;

                        else

                            timer <= timer + 1;

                        end if;


                    -- FINISHED
                    when S_DONE =>

								if selftest_start = '1' then
									 state <= S_START;
								end if;

                end case;

            end if;

        end if;

    end process;

end architecture rtl;




-- =========================================================
-- MEMBER 5: RAM MULTIPLEXER
-- Selects between Self-Test and Datapath RAM signals
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity ram_mux is
    port (
        -- Self-Test control
        selftest_busy : in std_logic;
        st_mem_addr   : in std_logic_vector(7 downto 0);
        st_mem_wdata  : in std_logic_vector(15 downto 0);
        st_mem_we     : in std_logic;
        st_mem_rd_en  : in std_logic;

        -- Datapath control
        dp_map_addr   : in std_logic_vector(15 downto 0);
        dp_map_din    : in std_logic_vector(15 downto 0);
        dp_map_we     : in std_logic;
        dp_map_rd_en  : in std_logic;

        -- RAM connections
        ram_angle     : out std_logic_vector(15 downto 0);
        ram_dist_in   : out std_logic_vector(15 downto 0);
        ram_we        : out std_logic;
        ram_rd_en     : out std_logic
    );
end entity ram_mux;

architecture rtl of ram_mux is
begin

    -- Select RAM address
    ram_angle <= ("00000000" & st_mem_addr)
                 when selftest_busy = '1'
                 else dp_map_addr;

    -- Select data to write
    ram_dist_in <= st_mem_wdata
                   when selftest_busy = '1'
                   else dp_map_din;

    -- Select write enable
    ram_we <= st_mem_we
              when selftest_busy = '1'
              else dp_map_we;

    -- Select read enable
    ram_rd_en <= st_mem_rd_en
                 when selftest_busy = '1'
                 else dp_map_rd_en;

end architecture rtl;



-- =========================================================
-- MEDIAN FILTER
-- Takes N_SAMPLES (3) raw ultrasonic readings per request and
-- returns the middle one. When single = '1' (self-test) only
-- one reading is taken.
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity median_filter is
    generic (
        N_SAMPLES : natural := 3
    );
    port (
        clk       : in  std_logic;
        n_rst     : in  std_logic;

        single    : in  std_logic;

        start_in  : in  std_logic;
        done_out  : out std_logic;
        dist_out  : out std_logic_vector(15 downto 0);

        raw_start : out std_logic;
        raw_done  : in  std_logic;
        raw_dist  : in  std_logic_vector(15 downto 0)
    );
end entity median_filter;

architecture rtl of median_filter is

    type state_t is (S_IDLE, S_REQ, S_WAIT, S_CALC);

    signal state      : state_t := S_IDLE;
    signal idx        : natural range 0 to 2 := 0;
    signal start_prev : std_logic := '0';

    signal s0 : unsigned(15 downto 0) := (others => '0');
    signal s1 : unsigned(15 downto 0) := (others => '0');
    signal s2 : unsigned(15 downto 0) := (others => '0');

begin

    process(clk, n_rst)
        variable m : unsigned(15 downto 0);
    begin

        if n_rst = '0' then

            state      <= S_IDLE;
            idx        <= 0;
            start_prev <= '0';
            s0         <= (others => '0');
            s1         <= (others => '0');
            s2         <= (others => '0');
            raw_start  <= '0';
            done_out   <= '0';
            dist_out   <= (others => '0');

        elsif rising_edge(clk) then

            raw_start  <= '0';
            done_out   <= '0';
            start_prev <= start_in;

            case state is

                when S_IDLE =>
                    if start_in = '1' and start_prev = '0' then
                        idx   <= 0;
                        state <= S_REQ;
                    end if;

                when S_REQ =>
                    raw_start <= '1';
                    state     <= S_WAIT;

                when S_WAIT =>
                    if raw_done = '1' then

                        if idx = 0 then
                            s0 <= unsigned(raw_dist);
                        elsif idx = 1 then
                            s1 <= unsigned(raw_dist);
                        else
                            s2 <= unsigned(raw_dist);
                        end if;

                        if single = '1' or N_SAMPLES = 1 then
                            dist_out <= raw_dist;
                            done_out <= '1';
                            state    <= S_IDLE;
                        elsif idx = 2 then
                            state <= S_CALC;
                        else
                            idx   <= idx + 1;
                            state <= S_REQ;
                        end if;

                    end if;

                when S_CALC =>
                    if (s0 >= s1 and s0 <= s2) or (s0 <= s1 and s0 >= s2) then
                        m := s0;
                    elsif (s1 >= s0 and s1 <= s2) or (s1 <= s0 and s1 >= s2) then
                        m := s1;
                    else
                        m := s2;
                    end if;

                    dist_out <= std_logic_vector(m);
                    done_out <= '1';
                    state    <= S_IDLE;

            end case;

        end if;

    end process;

end architecture rtl;



-- =========================================================
-- TOP LEVEL ENTITY
-- =========================================================

library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

use work.radar_pkg.all;


entity top is
    port (
        clk       : in  std_logic;
        n_rst     : in  std_logic;

        -- Ultrasonic sensor
        sensor_echo : in  std_logic;
        sensor_trig : out std_logic;

        -- Servo
        servo_pwm : out std_logic;

        -- Alarm
        buzzer_out : out std_logic;
        led_out    : out std_logic_vector(2 downto 0);

        -- LCD
        lcd_rs   : out std_logic;
        lcd_en   : out std_logic;
        lcd_data : out std_logic_vector(3 downto 0);
        lcd_rw   : out std_logic;

        -- Seven segment display
        seg_out : out std_logic_vector(6 downto 0);
        seg_sel : out std_logic_vector(3 downto 0);
        seg_dp  : out std_logic;

        -- Mode selection
        demo_mode   : in std_logic;
        sel_micro_in : in std_logic;
        key4        : in std_logic
    );
end entity top;




architecture rtl of top is

    -- RAM MUX signals
    signal selftest_busy_s : std_logic;

    signal st_mem_addr_s  : std_logic_vector(7 downto 0);
    signal st_mem_wdata_s : std_logic_vector(15 downto 0);
    signal st_mem_we_s    : std_logic;
    signal st_mem_rd_en_s : std_logic;
	 signal st_mem_rdata_s : std_logic_vector(15 downto 0);

    signal dp_map_addr_s : std_logic_vector(15 downto 0);
    signal dp_map_din_s  : std_logic_vector(15 downto 0);
    signal dp_map_we_s   : std_logic;
    signal dp_map_rd_en_s: std_logic;

    -- RAM connection signals
    signal ram_angle_s   : std_logic_vector(15 downto 0);
    signal ram_dist_in_s : std_logic_vector(15 downto 0);
    signal ram_we_s      : std_logic;
    signal ram_rd_en_s   : std_logic;
    signal ram_dist_out_s: std_logic_vector(15 downto 0);
    signal ram_mem_ok_s  : std_logic;
	 
	 
    -- Self-Test signals
    signal selftest_start_s : std_logic := '0';
    signal st_servo_angle_s : std_logic_vector(15 downto 0);
    signal st_servo_go_s    : std_logic;
    signal st_servo_done_s  : std_logic := '0';

    signal st_meas_start_s  : std_logic;
    signal st_meas_done_s   : std_logic := '0';
    signal st_dist_s        : std_logic_vector(15 downto 0);

    signal selftest_res_s   : std_logic_vector(2 downto 0);
    signal st_lcd_msg_s     : std_logic_vector(3 downto 0);
    signal st_lcd_wr_s      : std_logic;
    signal st_alarm_lvl_s   : std_logic_vector(1 downto 0);
    signal st_led_s         : std_logic_vector(3 downto 0);
	 
	 signal startup_done : std_logic := '0';
	 
	 -- Servo and Ultrasonic signals
	signal servo_done_s : std_logic;
	signal servo_pwm_s  : std_logic;

	signal sensor_meas_done_s : std_logic;
	signal sensor_dist_s      : std_logic_vector(15 downto 0);
	signal sensor_trig_s      : std_logic;

	signal demo_dist_s : std_logic_vector(15 downto 0);
	signal cpu_angle_ld_s : std_logic;
	
	-- Interrupt / return signals
	signal cpu_irq_enter_s : std_logic;
	signal cpu_irq_addr_s  : std_logic_vector(7 downto 0);
	signal cpu_reti_s      : std_logic;

	-- Key (KEY4) and cycles display
	signal key_raw_s   : std_logic_vector(3 downto 0);
	signal key_in_s    : std_logic_vector(3 downto 0);
	signal key_prev_s  : std_logic := '0';
	signal key_edge_s  : std_logic;
	signal key_cyc_s   : std_logic;
	signal cyc_msg_s   : std_logic_vector(3 downto 0);

	-- Ultrasonic raw reading path (before the median filter)
	signal raw_meas_start_s : std_logic;
	signal raw_meas_done_s  : std_logic;
	signal raw_dist_s       : std_logic_vector(15 downto 0);
	signal single_meas_s    : std_logic;
	
	signal lcd_angle_s  : std_logic_vector(15 downto 0) := (others => '0');
   signal lcd_cycles_s : std_logic_vector(15 downto 0) := (others => '0');
	
	-- Threat Logic signals
	signal alarm_lvl_s : std_logic_vector(1 downto 0);
	signal led_lvl_s   : std_logic_vector(2 downto 0);
	
	-- CPU internal signals
	signal cpu_pc_addr_s       : std_logic_vector(7 downto 0);
	signal cpu_rom_data_s      : std_logic_vector(15 downto 0);
	signal cpu_instr_s         : std_logic_vector(15 downto 0);

	-- Control Unit signals
	signal cpu_pc_inc_s        : std_logic;
	signal cpu_pc_load_s       : std_logic;
	signal cpu_ir_load_s       : std_logic;
	signal cpu_reg_we_s        : std_logic;
	signal cpu_map_we_s        : std_logic;
	signal cpu_alu_op_s        : std_logic_vector(2 downto 0);
	signal cpu_servo_go_s      : std_logic;
	signal cpu_meas_start_s    : std_logic;
	signal cpu_cycles_s        : std_logic_vector(15 downto 0);
	signal cpu_irq_ack_s       : std_logic;

	-- Datapath signals
	signal cpu_map_addr_s      : std_logic_vector(15 downto 0);
	signal cpu_map_din_s       : std_logic_vector(15 downto 0);
	signal cpu_map_rd_en_s     : std_logic;
	signal cpu_angle_s         : std_logic_vector(15 downto 0);
	signal cpu_distance_s      : std_logic_vector(15 downto 0);
	signal cpu_threshold_s     : std_logic_vector(15 downto 0);
	signal cpu_alu_result_s    : std_logic_vector(15 downto 0);
	signal cpu_flags_s         : std_logic_vector(3 downto 0);
	
	signal cpu_enable_s   : std_logic := '0';
	signal st_seen_busy_s : std_logic := '0';
	signal cpu_n_rst_s    : std_logic;
	
	signal servo_angle_mux_s : std_logic_vector(15 downto 0);
	signal servo_go_mux_s    : std_logic;
	signal meas_start_mux_s  : std_logic;
	
	signal cpu_alarm_level_s : std_logic_vector(1 downto 0);
   signal alarm_request_s   : std_logic_vector(1 downto 0);
	
	signal led_mux_s : std_logic_vector(2 downto 0);
	
	signal cpu_loop_dec_s   : std_logic;
   signal cpu_loop_clear_s : std_logic;
	
	-- CPU LCD signals
	signal cpu_lcd_msg_s : std_logic_vector(3 downto 0);
	signal cpu_lcd_wr_s  : std_logic;
	
	signal lcd_msg_mux_s : std_logic_vector(3 downto 0);
   signal lcd_wr_mux_s  : std_logic;
	
	-- Interrupt Controller signals
	signal irq_intruder_s : std_logic;
	signal irq_req_s      : std_logic;
	signal irq_vec_s      : std_logic_vector(1 downto 0);


	-- Fully automatic: no switches. '0' = real sensor, '1' = microprogrammed CU
	signal demo_s      : std_logic;
	signal sel_micro_s : std_logic;

	-- Scan-done view, beep, tracking movement
	signal area_view_s : std_logic;
	signal beep_s      : std_logic;
	signal moved_s     : std_logic_vector(15 downto 0);
	signal buzz_lvl_s  : std_logic_vector(1 downto 0);


begin

demo_s      <= '0';
sel_micro_s <= '1';
-- sel_micro_s <= sel_micro_in;

buzz_lvl_s <= "11" when (beep_s = '1' and cpu_enable_s = '1') else alarm_lvl_s;

-- LCD RW is always write
lcd_rw <= '0';

-- Fixed Demo distance = 20 cm
demo_dist_s <= x"0014";


-- KEY4 push button (debounced, active-high) = key interrupt source.
-- While it is held the LCD shows which control unit runs and its
-- active clock cycles per guard-loop pass.
key_raw_s <= "111" & key4;

u_key : entity work.key_debounce
    port map (
        clk     => clk,
        n_rst   => n_rst,
        key_raw => key_raw_s,
        key_in  => key_in_s
    );

process(clk)
begin
    if rising_edge(clk) then
        key_prev_s <= key_in_s(0);
    end if;
end process;

key_edge_s <= key_in_s(0) and (not key_prev_s);
key_cyc_s  <= key_in_s(0) and cpu_enable_s;
cyc_msg_s  <= MSG_CYC_MICRO when sel_micro_s = '1' else MSG_CYC_HW;

-- Median of 3 readings while the CPU runs; single reading during self-test
single_meas_s <= not cpu_enable_s;

u_median : entity work.median_filter
    generic map (
        N_SAMPLES => 3
    )
    port map (
        clk       => clk,
        n_rst     => n_rst,
        single    => single_meas_s,
        start_in  => meas_start_mux_s,
        done_out  => sensor_meas_done_s,
        dist_out  => sensor_dist_s,
        raw_start => raw_meas_start_s,
        raw_done  => raw_meas_done_s,
        raw_dist  => raw_dist_s
    );

-- Generate interrupt request when a difference is detected
irq_intruder_s <= cpu_flags_s(FLAG_DIFF);

-- LCD message selection
lcd_msg_mux_s <= cyc_msg_s when key_cyc_s = '1' else
                 cpu_lcd_msg_s when cpu_enable_s = '1' else
                 st_lcd_msg_s;

lcd_wr_mux_s <= (cpu_lcd_wr_s or key_edge_s) when cpu_enable_s = '1'
                else st_lcd_wr_s;

led_mux_s <= led_lvl_s when cpu_enable_s = '1'
             else st_led_s(2 downto 0);

led_out <= not led_mux_s;   -- LEDs on the kit are active-low

alarm_request_s <= cpu_alarm_level_s when cpu_enable_s = '1'
                   else st_alarm_lvl_s;

lcd_cycles_s <= cpu_cycles_s when cpu_enable_s = '1'
                else (others => '0');

servo_angle_mux_s <= cpu_angle_s when cpu_enable_s = '1'
                     else st_servo_angle_s;

servo_go_mux_s <= cpu_servo_go_s when cpu_enable_s = '1'
                  else st_servo_go_s;

meas_start_mux_s <= cpu_meas_start_s when cpu_enable_s = '1'
                    else st_meas_start_s;

cpu_n_rst_s <= n_rst and cpu_enable_s;

process(clk, n_rst)
begin
    if n_rst = '0' then

        lcd_angle_s <= (others => '0');

    elsif rising_edge(clk) then

        if cpu_enable_s = '1' then
            lcd_angle_s <= cpu_angle_s;
        else
            lcd_angle_s <= st_servo_angle_s;
        end if;

    end if;
end process;


process(clk, n_rst)
begin
    if n_rst = '0' then
        cpu_enable_s   <= '0';
        st_seen_busy_s <= '0';

    elsif rising_edge(clk) then

        if selftest_busy_s = '1' then
            st_seen_busy_s <= '1';

        elsif st_seen_busy_s = '1' then
            cpu_enable_s <= '1';
        end if;

    end if;
end process;

process(clk, n_rst)
begin
    if n_rst = '0' then
        selftest_start_s <= '0';
        startup_done <= '0';

    elsif rising_edge(clk) then
        if startup_done = '0' then
            selftest_start_s <= '1';
            startup_done <= '1';
        else
            selftest_start_s <= '0';
        end if;
    end if;
end process;

    -- =====================================================
    -- RAM MUX
    -- Selects between Self-Test and Datapath
    -- =====================================================

    u_ram_mux : entity work.ram_mux
		 port map (
			  selftest_busy => selftest_busy_s,

			  st_mem_addr   => st_mem_addr_s,
			  st_mem_wdata  => st_mem_wdata_s,
			  st_mem_we     => st_mem_we_s,
			  st_mem_rd_en  => st_mem_rd_en_s,

			  dp_map_addr   => dp_map_addr_s,
			  dp_map_din    => dp_map_din_s,
			  dp_map_we     => dp_map_we_s,
			  dp_map_rd_en  => dp_map_rd_en_s,

			  ram_angle     => ram_angle_s,
			  ram_dist_in   => ram_dist_in_s,
			  ram_we        => ram_we_s,
			  ram_rd_en     => ram_rd_en_s
		 );

    -- =====================================================
    -- MAP RAM
    -- Stores measured distances for each angle
    -- =====================================================

    u_map_ram : entity work.map_ram
        port map (
            clk       => clk,
            n_rst     => n_rst,

            map_we    => ram_we_s,
            map_rd_en => ram_rd_en_s,

            angle     => ram_angle_s,
            dist_in   => ram_dist_in_s,
            dist_out  => ram_dist_out_s,

            mem_ok    => ram_mem_ok_s
        );
		  
		  
		  st_mem_rdata_s <= ram_dist_out_s;
		  
		  
    -- =====================================================
    -- SELF TEST UNIT
    -- =====================================================

    u_self_test : entity work.self_test
        port map (
            clk            => clk,
            n_rst          => n_rst,
            selftest_start => selftest_start_s,
            demo_mode      => demo_s,

            -- Servo
            st_servo_angle => st_servo_angle_s,
            st_servo_go    => st_servo_go_s,
            servo_done     => servo_done_s,

            -- Ultrasonic sensor
            st_meas_start  => st_meas_start_s,
				meas_done      => sensor_meas_done_s,
				dist           => sensor_dist_s,

            -- Map RAM
				st_mem_addr   => st_mem_addr_s,
				st_mem_wdata  => st_mem_wdata_s,
				st_mem_we     => st_mem_we_s,
				st_mem_rd_en  => st_mem_rd_en_s,
				mem_rdata     => st_mem_rdata_s,

            -- Results
            selftest_res   => selftest_res_s,
            selftest_busy  => selftest_busy_s,
            st_lcd_msg     => st_lcd_msg_s,
            st_lcd_wr      => st_lcd_wr_s,
            st_alarm_lvl   => st_alarm_lvl_s,
            st_led         => st_led_s
        );
		  
		  
		-- =====================================================
		-- SERVO UNIT
		-- =====================================================

		u_servo : entity work.servo_unit
			 port map (
				  clk         => clk,
				  n_rst       => n_rst,
				  servo_angle => servo_angle_mux_s,
				  servo_go    => servo_go_mux_s,
				  servo_done  => servo_done_s,
				  servo_pwm   => servo_pwm
			 );
			 
			 
		-- =====================================================
		-- ULTRASONIC UNIT
		-- =====================================================

		u_ultrasonic : entity work.ultrasonic_unit
			 generic map (
				  CLK_FREQ_HZ => 50_000_000
			 )
			 port map (
				  clk         => clk,
				  n_rst       => n_rst,

				  meas_start  => raw_meas_start_s,
				  meas_done   => raw_meas_done_s,
				  dist        => raw_dist_s,

				  sensor_trig => sensor_trig,
				  sensor_echo => sensor_echo,

				  demo_mode   => demo_s,
				  demo_dist   => demo_dist_s
			 );
			 
			 
			 
		-- =====================================================
		-- LCD CONTROLLER
		-- Displays Self-Test messages
		-- =====================================================

		u_lcd : entity work.lcd_ctrl
			 generic map (
				  CLK_HZ => 50_000_000
			 )
			 port map (
				  clk        => clk,
				  n_rst      => n_rst,

				  lcd_msg    => lcd_msg_mux_s,
				  lcd_wr     => lcd_wr_mux_s,

				  show_angle => lcd_angle_s,
				  show_dist  => sensor_dist_s,
				  cycles     => lcd_cycles_s,
				  show_moved => moved_s,

				  lcd_rs     => lcd_rs,
				  lcd_en     => lcd_en,
				  lcd_data   => lcd_data
			 );
			 
			 
			 
		-- =====================================================
		-- THREAT LOGIC
		-- =====================================================

		u_threat : entity work.threat_logic
			 port map (
				  dist          => sensor_dist_s,
				  alarm_lvl_in  => alarm_request_s,
				  alarm_lvl_out => alarm_lvl_s,
				  led_lvl       => led_lvl_s
			 );
		
		
		-- =====================================================
		-- BUZZER UNIT
		-- =====================================================

		u_buzzer : entity work.buzzer_unit
			 generic map (
				  CLK_FREQ_HZ  => 50_000_000,
				  TONE_FREQ_HZ => 2_000
			 )
			 port map (
				  clk        => clk,
				  n_rst      => n_rst,
				  alarm_lvl  => buzz_lvl_s,
				  buzzer_out => buzzer_out
			 );
			 
			 	 
		-- =====================================================
		-- SEVEN SEGMENT DISPLAY
		-- Displays Servo Angle and Measured Distance
		-- =====================================================

		u_seg_display : entity work.seg_display
			 generic map (
				  CLK_FREQ_HZ => 50_000_000
			 )
			 port map (
				  clk      => clk,
				  n_rst    => n_rst,

				  angle_in => lcd_angle_s,
				  dist_in  => sensor_dist_s,
				  show_area => area_view_s,

				  seg_out  => seg_out,
				  seg_sel  => seg_sel,
				  seg_dp   => seg_dp
			 );
			 
			 
		-- =====================================
		-- CPU PROGRAM ROM
		-- =====================================
		u_prog_rom : entity work.prog_rom
			 generic map (
				  ADDR_WIDTH => 8,
				  DATA_WIDTH => 16
			 )
			 port map (
				  clk   => clk,
				  n_rst => cpu_n_rst_s,
				  rd_en => '1',
				  addr  => cpu_pc_addr_s,
				  instr => cpu_rom_data_s
			 );
			 
			 
		-- =====================================
		-- CPU DATAPATH
		-- =====================================
		u_datapath : entity work.datapath
			 port map (
				  clk             => clk,
				  n_rst           => cpu_n_rst_s,

				  rom_data        => cpu_rom_data_s,
				  pc_addr         => cpu_pc_addr_s,
				  instr           => cpu_instr_s,

				  pc_inc          => cpu_pc_inc_s,
				  pc_load         => cpu_pc_load_s,
				  ir_load         => cpu_ir_load_s,

				  reg_we          => cpu_reg_we_s,
				  loop_dec        => cpu_loop_dec_s,
              loop_clear      => cpu_loop_clear_s,
				  map_we_ctrl     => cpu_map_we_s,
				  alu_op          => cpu_alu_op_s,

				  angle_ld        => cpu_angle_ld_s,
				  irq_enter       => cpu_irq_enter_s,
				  irq_addr        => cpu_irq_addr_s,
				  reti            => cpu_reti_s,
				  meas_done       => sensor_meas_done_s,
				  meas_dist       => sensor_dist_s,
				  
				  map_dist        => ram_dist_out_s,
				  map_addr    => dp_map_addr_s,
				  map_din     => dp_map_din_s,
				  map_wr_en   => dp_map_we_s,
				  map_rd_en   => dp_map_rd_en_s,

				  angle_value     => cpu_angle_s,
				  distance_value  => cpu_distance_s,
				  alarm_level     => cpu_alarm_level_s,
				  threshold_value => cpu_threshold_s,
				  
				  lcd_msg         => cpu_lcd_msg_s,
              lcd_wr          => cpu_lcd_wr_s,

				  alu_result      => cpu_alu_result_s,
				  flags           => cpu_flags_s,

				  area_view       => area_view_s,
				  beep_on         => beep_s,
				  moved_value     => moved_s
			 );
			 
		-- =====================================
		-- INTerrupt_ctrl
		-- ===================================== 
		u_interrupt_ctrl : entity work.interrupt_ctrl
			 port map (
				  clk          => clk,
				  n_rst        => cpu_n_rst_s,

				  irq_intruder => irq_intruder_s,
				  irq_key      => key_in_s(0),
				  irq_timer    => '0',

				  irq_ack      => cpu_irq_ack_s,
				  irq_req      => irq_req_s,
				  irq_vec      => irq_vec_s
			 );
		 
		 
		-- =====================================
		-- CPU CONTROL UNIT
		-- =====================================
		u_control_unit : entity work.control_top
			 port map (
				  clk           => clk,
				  n_rst         => cpu_n_rst_s,

				  instr         => cpu_instr_s,
				  flags         => cpu_flags_s,

				  irq_req       => irq_req_s,
				  irq_vec       => irq_vec_s,
				  irq_ack       => cpu_irq_ack_s,

				  sel_micro     => sel_micro_s,

				  servo_done    => servo_done_s,
				  meas_done     => sensor_meas_done_s,

				  selftest_res  => "000",
				  selftest_start => open,

				  pc_inc        => cpu_pc_inc_s,
				  pc_load       => cpu_pc_load_s,
				  ir_load       => cpu_ir_load_s,

				  reg_we        => cpu_reg_we_s,
				  loop_dec      => cpu_loop_dec_s,
              loop_clear    => cpu_loop_clear_s,
				  map_we        => cpu_map_we_s,

				  alu_op        => cpu_alu_op_s,

				  angle_ld      => cpu_angle_ld_s,
				  irq_enter     => cpu_irq_enter_s,
				  irq_addr      => cpu_irq_addr_s,
				  reti          => cpu_reti_s,
				  servo_go      => cpu_servo_go_s,
				  meas_start    => cpu_meas_start_s,

				  cycles        => cpu_cycles_s
			 );


end architecture rtl;