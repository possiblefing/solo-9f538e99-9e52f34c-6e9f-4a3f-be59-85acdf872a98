//==============================================================================
// i2c_recovery.v
//
// Single-master I2C bus recovery module.
//
// - Single clock domain, synchronous active-low reset.
// - SCL / SDA are open-drain: this module only drives "pull low" enables
//   (scl_lo_n / sda_lo_n, asserted = drive low). The actual wires are wired
//   AND / wired OR with the slave devices and external pull-ups:
//       scl_wire = (~scl_lo_n) & (~scl_slave_lo_n)   (modelled in TB)
//       sda_wire = (~sda_lo_n) & (~sda_slave_lo_n)
//
// Recovery request protocol:
//   * If both wires are already high when req pulses, the read is released
//     immediately ("fast path", 1 cycle).
//   * Each pulse keeps the wire low for >= 4 clocks and high for >= 4 clocks,
//     measured on the actual (wired-AND) wire so slave clock stretching is
//     respected. During the high phase the master releases SDA for a two-beat
//     sample window to read whether the slave still holds it.
//   * As soon as the slave is seen to have released SDA, a STOP is created:
//     SCL is pulled low, SDA released high, then SCL rises while SDA is high.
//     No START is ever generated: SDA is only changed while SCL is low, and
//     once released it stays high (the high-phase sample window starts from a
//     stable-low SDA, so it contains no high->low SDA edge while SCL is high).
//   * After 9 pulses with SDA still held low, recovery fails: both lines are
//     released and reads stay disabled.
//   * A hard timeout guarantees a result within TIMEOUT cycles (128) after the
//     request; on timeout the lines are released as a failure.
//
// Result / read gating:
//   result_valid pulses once per request, result_ok carries success/failure.
//   allow_read is a sticky level: 1 after a successful recovery, cleared to 0
//   by any failure, unchanged while a recovery is in progress.
//
// Fully synchronous single-always block; all outputs come from registers,
// no latches inferable.
//==============================================================================

module i2c_recovery #(
    parameter integer PHASE_LEN   = 4,   // min clocks of each SCL level
    parameter integer MAX_PULSES  = 9,   // recovery pulses before giving up
    parameter integer TIMEOUT     = 128  // max clocks from req to result
) (
    input  wire clk,
    input  wire rst_n,

    // recovery request / result handshaking
    input  wire req,
    output reg  result_valid,
    output reg  result_ok,

    // read gate for the next sensor transaction
    output reg  allow_read,

    // physical open-drain wires (input: level seen on the bus)
    input  wire scl_i,
    input  wire sda_i,

    // open-drain pull-low enables (1 = this module pulls the line low)
    output reg  scl_lo_n,
    output reg  sda_lo_n
);

    // FSM states
    localparam [3:0] S_IDLE        = 4'd0,
                     S_FAST_OK     = 4'd1,
                     S_LOW         = 4'd2,  // SCL+SDA low, >=4 beats
                     S_HIGH_SAMPLE = 4'd3,  // SCL high, release SDA, sample
                     S_HIGH_HOLD   = 4'd4,  // SCL high, SDA low, hold >=4
                     S_STOP_SETUP  = 4'd5,  // SCL low, SDA high
                     S_STOP_HIGH   = 4'd6,  // SCL rising with SDA high = STOP
                     S_DONE_OK     = 4'd7,
                     S_DONE_FAIL   = 4'd8;

    reg [3:0]  state;
    reg [7:0]  timer;       // counts clocks since request; TIMEOUT <= 128
    reg [3:0]  pulse_cnt;   // completed recovery pulses
    reg [3:0]  level_cnt;   // clocks spent at the current wire level

    // Timer / result defaults are assigned every clock below; every reg gets
    // an assignment on every branch (single synchronous block, no latches).
    always @(posedge clk) begin
        if (!rst_n) begin
            state        <= S_IDLE;
            timer        <= 8'd0;
            pulse_cnt    <= 4'd0;
            level_cnt    <= 4'd0;
            result_valid <= 1'b0;
            result_ok    <= 1'b0;
            allow_read   <= 1'b0;
            scl_lo_n     <= 1'b0;  // release both lines
            sda_lo_n     <= 1'b0;
        end else begin
            // default: result pulse lasts one clock unless re-asserted below
            result_valid <= 1'b0;
            result_ok    <= result_ok;
            timer        <= (state == S_IDLE) ? 8'd0 : (timer + 8'd1);
            level_cnt    <= level_cnt + 4'd1;
            pulse_cnt    <= pulse_cnt;
            state        <= state;
            scl_lo_n     <= scl_lo_n;
            sda_lo_n     <= sda_lo_n;
            allow_read   <= allow_read;

            // hard timeout: a result must be returned within TIMEOUT clocks.
            // The request beat loads timer=1; when timer reaches TIMEOUT-1
            // the failure transition fires this beat and result_valid is
            // visible on the next beat, i.e. exactly TIMEOUT clocks after the
            // request (the 128th clock).
            if (state != S_IDLE && timer == (TIMEOUT - 1)) begin
                state        <= S_DONE_FAIL;
                scl_lo_n     <= 1'b0;
                sda_lo_n     <= 1'b0;
                result_valid <= 1'b1;
                result_ok    <= 1'b0;
                allow_read   <= 1'b0;
                level_cnt    <= 4'd0;
                pulse_cnt    <= 4'd0;
            end else begin
                case (state)
                // ----------------------------------------------------------
                S_IDLE: begin
                    timer     <= 8'd0;
                    level_cnt <= 4'd0;
                    pulse_cnt <= 4'd0;
                    scl_lo_n  <= 1'b0;
                    sda_lo_n  <= 1'b0;
                    if (req) begin
                        timer <= 8'd1;
                        if (scl_i && sda_i) begin
                            // bus already free: release the read directly
                            state      <= S_FAST_OK;
                            allow_read <= 1'b1;
                        end else begin
                            // start pulse #1: drive SCL and SDA low together;
                            // SDA only ever changes while SCL is low, so no
                            // START condition can be produced.
                            state     <= S_LOW;
                            scl_lo_n  <= 1'b1;
                            sda_lo_n  <= 1'b1;
                            pulse_cnt <= 4'd0;
                        end
                    end
                end

                // ----------------------------------------------------------
                S_FAST_OK: begin
                    state        <= S_IDLE;
                    result_valid <= 1'b1;
                    result_ok    <= 1'b1;
                end

                // ----------------------------------------------------------
                // SCL low, SDA held low for >= PHASE_LEN beats on the wire.
                S_LOW: begin
                    scl_lo_n <= 1'b1;
                    sda_lo_n <= 1'b1;
                    if (scl_i == 1'b1) begin
                        // wire has not reached low yet (clock stretch)
                        level_cnt <= 4'd0;
                    end else if ((pulse_cnt >= MAX_PULSES) &&
                                 (level_cnt >= (PHASE_LEN - 1))) begin
                        // 9 completed pulses with SDA still low: give up,
                        // release both lines, keep reads disabled
                        state        <= S_DONE_FAIL;
                        scl_lo_n     <= 1'b0;
                        sda_lo_n     <= 1'b0;
                        result_valid <= 1'b1;
                        result_ok    <= 1'b0;
                        allow_read   <= 1'b0;
                        level_cnt    <= 4'd0;
                        pulse_cnt    <= 4'd0;
                    end else if (level_cnt >= (PHASE_LEN - 1)) begin
                        // low phase long enough: release SCL high and enter
                        // the sampling beat; release SDA here too so the wire
                        // level on the sampling beat is valid immediately
                        scl_lo_n  <= 1'b0;
                        sda_lo_n  <= 1'b0;
                        state     <= S_HIGH_SAMPLE;
                        level_cnt <= 4'd0;
                    end
                end

                // ----------------------------------------------------------
                // First two high beats: SDA is released while SCL is high so
                // the wired-AND wire reveals whether the slave still drives
                // it. Two beats give the slave a full clock to release after
                // its own reset. SDA was stable low for the whole low phase,
                // so releasing it here is not a START (no SDA high->low edge
                // while SCL is high).
                S_HIGH_SAMPLE: begin
                    scl_lo_n <= 1'b0;
                    sda_lo_n <= 1'b0;
                    if (scl_i == 1'b0) begin
                        // slave stretching SCL low: wait, do not count
                        level_cnt <= 4'd0;
                    end else if (sda_i) begin
                        // wire SDA high (slave released): latch the result and
                        // continue the high phase with SDA released
                        state     <= S_HIGH_HOLD;
                        level_cnt <= 4'd0;
                    end else if (level_cnt >= 1) begin
                        // two sample beats done, slave still holds SDA low:
                        // resume driving it and finish the high phase
                        sda_lo_n  <= 1'b1;
                        state     <= S_HIGH_HOLD;
                        level_cnt <= 4'd0;
                    end
                end

                // ----------------------------------------------------------
                // Remainder of the SCL high phase, >= PHASE_LEN beats on the
                // wire. If SDA was sampled high we proceed to STOP; otherwise
                // start the next pulse (or give up after MAX_PULSES).
                S_HIGH_HOLD: begin
                    scl_lo_n <= 1'b0;
                    if (scl_i == 1'b0) begin
                        // slave is stretching SCL low: high phase paused
                        level_cnt <= 4'd0;
                    end else if (level_cnt >= (PHASE_LEN - 1)) begin
                        if (sda_i) begin
                            // SDA stayed high: pull SCL low and prepare STOP
                            scl_lo_n  <= 1'b1;
                            state     <= S_STOP_SETUP;
                            level_cnt <= 4'd0;
                        end else begin
                            // pulse complete: drive SCL low for next pulse
                            scl_lo_n     <= 1'b1;
                            sda_lo_n     <= 1'b1;
                            state        <= S_LOW;
                            level_cnt    <= 4'd0;
                            pulse_cnt    <= pulse_cnt + 4'd1;
                        end
                    end
                end

                // ----------------------------------------------------------
                // STOP setup: SCL low, SDA released high, >= PHASE_LEN beats.
                S_STOP_SETUP: begin
                    scl_lo_n <= 1'b1;
                    sda_lo_n <= 1'b0;
                    if (scl_i == 1'b1) begin
                        level_cnt <= 4'd0;
                    end else if (level_cnt >= (PHASE_LEN - 1)) begin
                        // release SCL: the rising edge while SDA is high is
                        // the STOP condition (this edge is in addition to the
                        // up-to-9 recovery pulse pairs).
                        scl_lo_n  <= 1'b0;
                        state     <= S_STOP_HIGH;
                        level_cnt <= 4'd0;
                    end
                end

                // ----------------------------------------------------------
                // STOP: SCL high, SDA high, hold PHASE_LEN beats.
                S_STOP_HIGH: begin
                    scl_lo_n <= 1'b0;
                    sda_lo_n <= 1'b0;
                    if (scl_i == 1'b0) begin
                        level_cnt <= 4'd0;
                    end else if (level_cnt >= (PHASE_LEN - 1)) begin
                        state        <= S_DONE_OK;
                        level_cnt    <= 4'd0;
                    end
                end

                // ----------------------------------------------------------
                S_DONE_OK: begin
                    scl_lo_n     <= 1'b0;
                    sda_lo_n     <= 1'b0;
                    state        <= S_IDLE;
                    result_valid <= 1'b1;
                    result_ok    <= 1'b1;
                    allow_read   <= 1'b1;
                end

                // ----------------------------------------------------------
                S_DONE_FAIL: begin
                    // release both lines; reads stay disabled
                    scl_lo_n     <= 1'b0;
                    sda_lo_n     <= 1'b0;
                    state        <= S_IDLE;
                    result_valid <= 1'b1;
                    result_ok    <= 1'b0;
                    allow_read   <= 1'b0;
                    level_cnt    <= 4'd0;
                    pulse_cnt    <= 4'd0;
                end

                default: begin
                    state    <= S_IDLE;
                    scl_lo_n <= 1'b0;
                    sda_lo_n <= 1'b0;
                end
                endcase
            end
        end
    end

endmodule
