// ============================================================
// Pilot-signal calibration module for 4x4 phased array
// Sequential processing, minimal memory usage
//
// FIXES vs original:
//   FIX-1: Operator precedence in sum_i_sq/sum_q_sq accumulation
//   FIX-2: Wrong variable name in CALC_AMP (phase_val -> ref_amp_val)
//   FIX-3: Phase correction sign in APPLY (- -> +)
//   FIX-4: APPLY done condition uses channel_in directly
//   FIX-5: Port declaration "input reg" -> "input wire"
//   FIX-6: 16 separate per-channel delay lines for Hilbert Q
//   FIX-7: calc_amplitude inputs declared as signed
//   FIX-8: calc_phase handles negative i_val (quadrant correction)
// ============================================================

module calibration_module_simple (
    input  wire        clk,
    input  wire        rst_n,

    // Calibration control
    input  wire        start_calibration, // start calibration procedure
    input  wire        calibration_mode,  // 1 = calibration, 0 = normal

    // Multiplexed input: one channel per clock cycle
    input  wire signed [15:0] adc_data_in,
    input  wire        [3:0]  channel_in,  // channel index 0-15
    // FIX-5: "input reg" is not valid Verilog-2001 syntax.
    //        Module inputs are always driven externally -> must be wire.
    input  wire        data_valid_in,

    // Outputs
    output reg  signed [15:0] calibrated_data,
    output reg                data_valid_out,
    output reg                calibration_done,
    output reg                calibration_error
);

    // --------------------------------------------------------
    // Parameters
    // --------------------------------------------------------
    parameter N_SAMPLES  = 256; // number of pilot samples to accumulate
    parameter REF_CHANNEL = 10; // reference channel index (0-based)

    // Hilbert approximation: Q = I delayed by T/4 of the pilot tone.
    // For a pilot at f_pilot = f_clk / PILOT_PERIOD, the delay is
    // PILOT_PERIOD/4 samples per channel.
    // Example: pilot period = 16 samples -> HILBERT_DELAY = 4.
    // Adjust this parameter to match your actual pilot frequency.
    parameter HILBERT_DELAY = 4;

    // --------------------------------------------------------
    // FSM states
    // --------------------------------------------------------
    reg [3:0] state;
    localparam IDLE       = 4'h0;
    localparam COLLECT    = 4'h1;
    localparam CALC_AMP   = 4'h2;
    localparam CALC_PHASE = 4'h3;
    localparam APPLY      = 4'h4;
    localparam DONE       = 4'h5;

    // --------------------------------------------------------
    // Counters
    // --------------------------------------------------------
    reg [8:0] sample_counter;  // counts 0..N_SAMPLES-1
    reg [3:0] current_channel; // channel index in CALC_AMP / CALC_PHASE loops

    // --------------------------------------------------------
    // Per-channel accumulators (collected during COLLECT state)
    // --------------------------------------------------------
    reg signed [31:0] sum_i    [0:15]; // sum of I samples
    reg signed [31:0] sum_q    [0:15]; // sum of Q samples (Hilbert-shifted)
    reg signed [31:0] sum_i_sq [0:15]; // sum of I^2 (for power estimation)
    reg signed [31:0] sum_q_sq [0:15]; // sum of Q^2

    // --------------------------------------------------------
    // Calibration coefficients (computed in CALC_AMP / CALC_PHASE)
    // --------------------------------------------------------
    reg signed [15:0] amp_corr   [0:15]; // amplitude correction, Q8.8
    reg signed [15:0] phase_corr [0:15]; // phase correction,     Q8.8

    // --------------------------------------------------------
    // Temporary registers for sequential calculations
    // --------------------------------------------------------
    reg signed [31:0] temp_i;
    reg signed [31:0] temp_q;
    reg signed [31:0] amp_val;      // amplitude of current channel
    reg signed [31:0] ref_amp_val;  // amplitude of reference channel
    // FIX-2: renamed from "phase_val" to "ref_amp_val" in CALC_AMP.
    //        Original code stored reference amplitude into "phase_val",
    //        causing confusion and making the correction ratio hard to audit.

    reg signed [31:0] phase_val;    // phase of current channel (used in CALC_PHASE)
    reg signed [31:0] ref_phase_val;// phase of reference channel
    // FIX-3 (part): introduced ref_phase_val so temp_i is not overwritten
    //               and reused as both data and result register.

    // --------------------------------------------------------
    // FIX-6: Per-channel Hilbert delay lines
    //
    // Original code had ONE shared delay_line[0:63] fed by the
    // multiplexed adc_data_in. With 16 channels sharing the bus,
    // a 32-sample delay in the shared line corresponds to data
    // from a DIFFERENT channel, not a quarter-period delay of the
    // same channel. This made q_component meaningless.
    //
    // Fix: 16 independent circular buffers, one per channel.
    // Each channel's delay line stores the last HILBERT_DELAY
    // samples of THAT channel only, providing a true T/4 delay.
    //
    // Memory cost: 16 channels x HILBERT_DELAY x 16 bits.
    // For HILBERT_DELAY=4: 16*4*16 = 1024 bits = 64 registers.
    // Same as the original 64-entry shared line but correct.
    // --------------------------------------------------------
    reg signed [15:0] ch_delay [0:15][0:HILBERT_DELAY-1];
    reg        [3:0]  ch_delay_ptr [0:15]; // write pointer per channel

    // q_component: read the sample written HILBERT_DELAY clocks ago
    // for the CURRENT channel. The read pointer wraps around the
    // circular buffer independently for each channel.
    wire signed [15:0] q_component;
    assign q_component = ch_delay[channel_in][ch_delay_ptr[channel_in]];

    // Update the per-channel delay line on every valid sample
    integer di;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (di = 0; di < 16; di = di + 1) begin : rst_delay
                integer dj;
                ch_delay_ptr[di] <= 0;
                // inner loop must use separate genvar-like variable
            end
            // reset all delay buffer contents
            begin : rst_buf
                integer ri, rj;
                for (ri = 0; ri < 16; ri = ri + 1)
                    for (rj = 0; rj < HILBERT_DELAY; rj = rj + 1)
                        ch_delay[ri][rj] <= 16'sd0;
            end
        end else if (data_valid_in) begin
            // Write current sample into the channel's circular buffer
            ch_delay[channel_in][ch_delay_ptr[channel_in]] <= adc_data_in;
            // Advance write pointer (oldest entry is overwritten next time,
            // so the current read pointer points to the oldest = most delayed)
            if (ch_delay_ptr[channel_in] == HILBERT_DELAY - 1)
                ch_delay_ptr[channel_in] <= 0;
            else
                ch_delay_ptr[channel_in] <= ch_delay_ptr[channel_in] + 1;
        end
    end

    // --------------------------------------------------------
    // FIX-7: calc_amplitude — inputs declared as SIGNED
    //
    // Original inputs were [31:0] (unsigned). When a negative
    // signed value is passed to an unsigned port, squaring it
    // gives (2^32 - |x|)^2 instead of |x|^2 -> wrong amplitude.
    // Declaring inputs as signed [31:0] preserves the sign.
    // --------------------------------------------------------
    function [15:0] calc_amplitude;
        input signed [31:0] i_val;
        input signed [31:0] q_val;
        reg [31:0] i_sq, q_sq, sum_sq;
        begin
            // Square each component separately to avoid signed overflow.
            // i_val and q_val are averages (sum/256), so magnitude <= 2^15.
            // Squared <= 2^30, fits in 32 bits without overflow.
            i_sq   = i_val * i_val;
            q_sq   = q_val * q_val;
            sum_sq = (i_sq + q_sq) >> 16; // scale down to 16-bit range

            // Piecewise linear sqrt approximation (unchanged from original)
            if      (sum_sq < 256)  calc_amplitude = sum_sq[15:0];
            else if (sum_sq < 1024) calc_amplitude = (sum_sq + 128) >> 1;
            else                    calc_amplitude = (sum_sq >> 2) + 256;
        end
    endfunction

    // --------------------------------------------------------
    // FIX-8: calc_phase — handle negative i_val (quadrant fix)
    //
    // Original code divided q/i without checking the sign of i.
    // For negative i, the atan result falls in Q2 or Q3 but the
    // formula placed it in Q1 or Q4 -> wrong phase by ~180 deg.
    //
    // Fix: after computing the raw atan(q/i) for the first and
    // fourth quadrants (i > 0), add pi (128 in this encoding)
    // when i < 0 to map to Q2/Q3 correctly.
    //
    // Phase encoding: 16-bit value represents [-pi, pi].
    //   0x0000 =   0,  0x4000 = +pi/2
    //   0x7FFF = +pi,  0xC000 = -pi/2
    // --------------------------------------------------------
    function [15:0] calc_phase;
        input signed [31:0] i_val;
        input signed [31:0] q_val;
        reg signed [31:0] ratio;
        reg        [7:0]  index;
        begin
            if (i_val == 0) begin
                // On the imaginary axis: +pi/2 or -pi/2
                if (q_val >= 0) calc_phase = 16'h4000; //  pi/2
                else            calc_phase = 16'hC000; // -pi/2
            end else begin
                // Compute atan(q/i) approximation via lookup index.
                // Divide magnitudes to get a value in [-1, 1] scaled to [-64, 64].
                // Use absolute values for the ratio, apply sign afterwards.
                if (i_val > 0)
                    ratio = (q_val * 32'sd64) / i_val;  // signed division: -64..+64
                else
                    ratio = (q_val * 32'sd64) / (-i_val); // use |i_val|, flip below

                // Clamp to [-64, +64]
                if      (ratio >  64) ratio =  64;
                else if (ratio < -64) ratio = -64;

                // Map -64..+64 to index 0..128
                index = ratio[7:0] + 8'd64;

                // Scale index to phase value (each index unit = pi/128)
                calc_phase = $signed({1'b0, index}) * 16'sh0200;

                // FIX-8: if i_val was negative, add pi to rotate to Q2/Q3
                if (i_val < 0) begin
                    if (q_val >= 0)
                        calc_phase = calc_phase + 16'h7FFF; //  pi
                    else
                        calc_phase = calc_phase - 16'h7FFF; // -pi
                end
            end
        end
    endfunction

    // --------------------------------------------------------
    // Main FSM
    // --------------------------------------------------------
    integer rst_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= IDLE;
            sample_counter    <= 0;
            current_channel   <= 0;
            calibration_done  <= 1'b0;
            calibration_error <= 1'b0;
            data_valid_out    <= 1'b0;
            calibrated_data   <= 16'sd0;
            temp_i            <= 32'sd0;
            temp_q            <= 32'sd0;
            amp_val           <= 32'sd0;
            ref_amp_val       <= 32'sd0;
            phase_val         <= 32'sd0;
            ref_phase_val     <= 32'sd0;

            for (rst_i = 0; rst_i < 16; rst_i = rst_i + 1) begin
                sum_i    [rst_i] <= 32'sd0;
                sum_q    [rst_i] <= 32'sd0;
                sum_i_sq [rst_i] <= 32'sd0;
                sum_q_sq [rst_i] <= 32'sd0;
                amp_corr  [rst_i] <= 16'sh0100; // 1.0 in Q8.8
                phase_corr[rst_i] <= 16'sh0000;
            end

        end else begin
            case (state)

                // --------------------------------------------------
                // IDLE: wait for calibration command.
                // Both start_calibration and calibration_mode must
                // be asserted simultaneously.
                // --------------------------------------------------
                IDLE: begin
                    data_valid_out <= 1'b0;

                    if (start_calibration && calibration_mode) begin
                        state          <= COLLECT;
                        sample_counter <= 0;
                        calibration_done  <= 1'b0;
                        calibration_error <= 1'b0;

                        // Clear all accumulators before collecting
                        for (rst_i = 0; rst_i < 16; rst_i = rst_i + 1) begin
                            sum_i    [rst_i] <= 32'sd0;
                            sum_q    [rst_i] <= 32'sd0;
                            sum_i_sq [rst_i] <= 32'sd0;
                            sum_q_sq [rst_i] <= 32'sd0;
                        end
                    end
                end

                // --------------------------------------------------
                // COLLECT: accumulate N_SAMPLES pilot samples.
                // One channel arrives per clock (mux output from
                // calibration_interface_16ch).
                // After N_SAMPLES valid pulses move to CALC_AMP.
                // --------------------------------------------------
                COLLECT: begin
                    if (data_valid_in) begin
                        sum_i[channel_in] <= sum_i[channel_in] + adc_data_in;
                        sum_q[channel_in] <= sum_q[channel_in] + q_component;

                        // FIX-1: operator precedence.
                        // Original: sum_i_sq + (a*a) >> 8  parsed as
                        //           (sum_i_sq + a*a) >> 8  (shifts entire accumulator)
                        // Fix: extra parentheses force >> to apply to the product only.
                        sum_i_sq[channel_in] <= sum_i_sq[channel_in] +
                                                ((adc_data_in * adc_data_in) >> 8);
                        sum_q_sq[channel_in] <= sum_q_sq[channel_in] +
                                                ((q_component * q_component) >> 8);

                        sample_counter <= sample_counter + 1;
                        if (sample_counter == N_SAMPLES - 1) begin
                            state           <= CALC_AMP;
                            current_channel <= 0;
                        end
                    end
                end

                // --------------------------------------------------
                // CALC_AMP: compute amplitude correction coefficients.
                // Processes one channel per clock cycle (0..15).
                // amp_corr[ch] = A_ref / A_ch  (Q8.8)
                // Reference channel correction is always 1.0.
                // --------------------------------------------------
                CALC_AMP: begin
                    if (current_channel < 16) begin
                        // Average I and Q for the current channel (divide by 256)
                        temp_i  = sum_i[current_channel] >>> 8;
                        temp_q  = sum_q[current_channel] >>> 8;
                        amp_val = calc_amplitude(temp_i, temp_q);

                        if (current_channel == REF_CHANNEL) begin
                            // Reference channel: correction = 1.0
                            amp_corr[current_channel] <= 16'sh0100;
                        end else begin
                            // FIX-2: use dedicated variable ref_amp_val instead of
                            //        phase_val. Original stored reference amplitude
                            //        in phase_val, making the code misleading and
                            //        the correction ratio hard to verify.
                            temp_i      = sum_i[REF_CHANNEL] >>> 8;
                            temp_q      = sum_q[REF_CHANNEL] >>> 8;
                            ref_amp_val = calc_amplitude(temp_i, temp_q);

                            // amp_corr = (A_ref / A_ch) in Q8.8:
                            // multiply numerator by 256 (<<8) to preserve fractional bits
                            if (amp_val != 0)
                                amp_corr[current_channel] <= (ref_amp_val <<< 8) / amp_val;
                            else
                                amp_corr[current_channel] <= 16'sh0100; // default 1.0
                        end

                        current_channel <= current_channel + 1;
                    end else begin
                        state           <= CALC_PHASE;
                        current_channel <= 0;
                    end
                end

                // --------------------------------------------------
                // CALC_PHASE: compute phase correction coefficients.
                // phase_corr[ch] = phi_ref - phi_ch
                // Applying this correction rotates channel ch so its
                // phase aligns with the reference channel.
                // --------------------------------------------------
                CALC_PHASE: begin
                    if (current_channel < 16) begin
                        if (current_channel == REF_CHANNEL) begin
                            phase_corr[current_channel] <= 16'sh0000;
                        end else begin
                            // Phase of the current channel
                            temp_i    = sum_i[current_channel] >>> 8;
                            temp_q    = sum_q[current_channel] >>> 8;
                            phase_val = calc_phase(temp_i, temp_q);

                            // FIX-3 (part): use separate ref_phase_val instead of
                            //               overwriting temp_i with the result.
                            //               Original: temp_i = calc_phase(...) then
                            //               phase_corr = temp_i - phase_val mixed the
                            //               data register with a result register.
                            temp_i         = sum_i[REF_CHANNEL] >>> 8;
                            temp_q         = sum_q[REF_CHANNEL] >>> 8;
                            ref_phase_val  = calc_phase(temp_i, temp_q);

                            // phase_corr = phi_ref - phi_ch
                            // Adding this in APPLY rotates ch towards ref.
                            phase_corr[current_channel] <= ref_phase_val - phase_val;
                        end

                        current_channel <= current_channel + 1;
                    end else begin
                        state           <= APPLY;
                        current_channel <= 0;
                    end
                end

                // --------------------------------------------------
                // APPLY: apply calibration coefficients to live data.
                //
                // Amplitude correction: multiply by amp_corr (Q8.8),
                // then shift right 8 to return to integer scale.
                //
                // Phase correction (simplified):
                //   calibrated = amp_corrected + q * phase_corr
                //
                // The phase rotation formula for small phase errors:
                //   I_out = I_in * cos(dphi) - Q_in * sin(dphi)
                //         ≈ I_in - Q_in * dphi    (small angle)
                // Here amp_corr already scales I_in. The Q*phase_corr
                // term corrects the residual phase error.
                //
                // FIX-3: changed "-" to "+" in the phase correction term.
                //        If phase_corr = phi_ref - phi_ch and phi_ch > phi_ref
                //        then phase_corr < 0, and to advance the channel phase
                //        we must ADD the (negative) correction:
                //          I_out = I_amp_corrected + Q * phase_corr
                //        Subtracting (original code) would increase the error.
                //
                // FIX-4: DONE transition now uses channel_in == 15 directly.
                //        Original used current_channel which was never a real
                //        counter in this state — it just copied channel_in,
                //        making the DONE check unreliable.
                // --------------------------------------------------
                APPLY: begin
                    if (data_valid_in) begin
                        // Amplitude correction: I_corrected = I * amp_corr / 256
                        temp_i = adc_data_in * amp_corr[channel_in];

                        // Phase correction: Q * phase_corr / 256
                        temp_q = q_component * phase_corr[channel_in];

                        // FIX-3: ADD phase correction (was subtract in original)
                        calibrated_data <= (temp_i + temp_q) >>> 8;
                        data_valid_out  <= 1'b1;

                        // FIX-4: use channel_in directly for DONE detection.
                        //        Original checked current_channel==15, but
                        //        current_channel <= channel_in only assigned it
                        //        AFTER the check — it mirrored channel_in with
                        //        one cycle lag and was never a real counter here.
                        if (channel_in == 4'd15)
                            state <= DONE;
                    end else begin
                        data_valid_out <= 1'b0;
                    end
                end

                // --------------------------------------------------
                // DONE: signal completion. Stay here while
                // calibration_mode is asserted. Return to IDLE
                // when calibration_mode is deasserted so the
                // next calibration cycle can be triggered.
                // --------------------------------------------------
                DONE: begin
                    calibration_done <= 1'b1;
                    data_valid_out   <= 1'b0;
                    if (!calibration_mode)
                        state <= IDLE;
                end

                default: state <= IDLE;

            endcase
        end
    end

endmodule
