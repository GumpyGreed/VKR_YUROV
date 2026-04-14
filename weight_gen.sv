// =============================================================================
// ?????? ???????????? ??????? ????????????? ??? 4x4 ???????? ???????
// ????????? ??????????? ???? w(m,n) = exp(-j * K * D * (m*sin(?)cos(f) + n*sin(?)sin(f)))
// ?????? ????????????? ?????: Q8.8 (8 ??? ????? ?????, 8 ??? ???????)
// =============================================================================

module beamforming_weights_4x4 (
    input  wire                    clk,
    input  wire                    rst_n,
    input  wire                    start_calc,
    input  wire signed [15:0]      theta0,          // ???? ? ? Q8.8
    input  wire signed [15:0]      phi0,            // ???? f ? Q8.8
    output reg  signed [15:0]      weights_real [0:15],
    output reg  signed [15:0]      weights_imag [0:15],
    output reg                     weights_ready,
    output reg                     calc_busy
);

    // -------------------------------------------------------------------------
    // ?????????
    // -------------------------------------------------------------------------
    parameter N = 4;

    // 2p ? ??????? Q8.8: 6.28318 * 256 = 1608 = 0x0648
    // ??????????: ???? 0xC910 (???????)
    parameter [15:0] TWO_PI = 16'h0648;

    // K = 2p/?, ????????????? ? Q8.8: ???????? ??????? ?? ?.
    // ??? ?=1 (??????????): K = 2p ˜ 0x0648
    // ??????????: ???? 0x6488 (??????? ???????)
    parameter signed [15:0] K = 16'h0648;

    // D = d/? * 256, ?????????? ????? ??????????.
    // ??? d = 0.5?: D = 0.5 * 256 = 128 = 0x0080
    // ??????????: ???? 0x1900 (= 6400, ??????????? ??? Q8.8)
    parameter signed [15:0] D = 16'h0080;

    // -------------------------------------------------------------------------
    // ????????? FSM
    // -------------------------------------------------------------------------
    localparam [3:0] IDLE        = 4'h0;
    localparam [3:0] CALC_SIN    = 4'h1;
    localparam [3:0] CALC_TERMS  = 4'h2;
    localparam [3:0] CALC_PHASE  = 4'h3;
    localparam [3:0] CALC_EXP    = 4'h4;
    localparam [3:0] STORE       = 4'h5;
    localparam [3:0] DONE        = 4'h6;

    // -------------------------------------------------------------------------
    // ?????????? ????????
    // -------------------------------------------------------------------------
    reg [3:0] state;
    reg [3:0] m_reg, n_reg;

    reg signed [31:0] sin_theta, cos_phi, sin_phi;
    reg signed [31:0] sin_theta_cos_phi, sin_theta_sin_phi;
    reg signed [31:0] m_term, n_term;
    reg signed [31:0] phase;
    reg signed [15:0] exp_real, exp_imag;

    // ??????????????? ???????? (?????? ????????? ?????????? ? always)
    // ??????????: ????????? reg ?????? begin..end ?? ?????????????? ?????????????
    reg [15:0] theta_norm, phi_norm;
    reg [7:0]  theta_idx, phi_idx;
    reg [7:0]  phase_idx;
    reg [31:0] lut_result;

    // -------------------------------------------------------------------------
    // LUT ??????? sin ? cos (256 ?????, Q8.8, ????????? = 256 = 1.0)
    // -------------------------------------------------------------------------
    reg signed [15:0] sin_lut [0:255];
    reg signed [15:0] cos_lut [0:255];

    integer i;
    initial begin
        // ?????????? ?????? ????? $sin/$cos (? ?????????)
        // ??? ??????? — ???????? ?? ROM ? ?????????????? ???????????? ??????????
        for (i = 0; i < 256; i = i + 1) begin
            sin_lut[i] = $signed($rtoi($sin(2.0 * 3.14159265 * i / 256.0) * 256.0));
            cos_lut[i] = $signed($rtoi($cos(2.0 * 3.14159265 * i / 256.0) * 256.0));
        end
    end

    // -------------------------------------------------------------------------
    // ??????? ???????????? ???? ? ???????? [0, 2p)
    // ??????????: ??????????? signed ???? ? ?????????? ?????????
    // -------------------------------------------------------------------------
function [15:0] normalize_angle;
    input signed [15:0] angle;
    reg signed [31:0] temp;
    reg [31:0] two_pi;
    begin
        two_pi = {{16'b0}, TWO_PI};
        temp = {{16{angle[15]}}, angle};
        // ???????? ? ????????? [0, TWO_PI) ????? ??????? ? ????????
        if (temp >= 0)
            temp = temp % two_pi;
        else begin
            temp = -temp;
            temp = temp % two_pi;
            if (temp != 0)
                temp = two_pi - temp;
        end
        normalize_angle = temp[15:0];
    end
endfunction

    // -------------------------------------------------------------------------
    // ??????? ???????? ???? Q8.8 ? ?????? LUT [0..255]
    // ??????????: ?????????? 24-?????? ???????
    // -------------------------------------------------------------------------
    function [7:0] angle_to_lut_index;
        input [15:0] angle_q8_8;
        reg [15:0]   norm_angle;
        reg [31:0]   index_calc;
        begin
            norm_angle  = normalize_angle(angle_q8_8);
            // index = norm_angle * 256 / TWO_PI
            // ????? ?? ???????? ????????: ???????? ?? 256 (????? ?? 8) ????? ????????
            index_calc  = ({16'b0, norm_angle} << 8) / {16'b0, TWO_PI};
            angle_to_lut_index = index_calc[7:0];
        end
    endfunction

    // -------------------------------------------------------------------------
    // ???????? FSM
    // -------------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= IDLE;
            weights_ready <= 1'b0;
            calc_busy     <= 1'b0;
            m_reg         <= 4'h0;
            n_reg         <= 4'h0;
            sin_theta     <= 32'h0;
            cos_phi       <= 32'h0;
            sin_phi       <= 32'h0;

            for (i = 0; i < 16; i = i + 1) begin
                weights_real[i] <= 16'h0100;  // 1.0 ? Q8.8
                weights_imag[i] <= 16'h0000;
            end

        end else begin
            case (state)

                // -----------------------------------------------------------------
                IDLE: begin
                    weights_ready <= 1'b0;
                    if (start_calc) begin
                        calc_busy <= 1'b1;
                        m_reg     <= 4'h0;
                        n_reg     <= 4'h0;

                        // ????????? ??????? LUT ??? ? ? f
                        // ??????????: ?????? ????????? reg ?????? begin..end
                        theta_norm = normalize_angle(theta0);
                        phi_norm   = normalize_angle(phi0);
                        theta_idx  = angle_to_lut_index(theta_norm);
                        phi_idx    = angle_to_lut_index(phi_norm);

                        sin_theta <= {{16{sin_lut[theta_idx][15]}}, sin_lut[theta_idx]};
                        cos_phi   <= {{16{cos_lut[phi_idx][15]}},   cos_lut[phi_idx]};
                        sin_phi   <= {{16{sin_lut[phi_idx][15]}},   sin_lut[phi_idx]};

                        state <= CALC_SIN;
                    end
                end

                // -----------------------------------------------------------------
                // ?????????? sin(?)*cos(f) ? sin(?)*sin(f)
                CALC_SIN: begin
                    sin_theta_cos_phi <= (sin_theta * cos_phi) >>> 8;
                    sin_theta_sin_phi <= (sin_theta * sin_phi) >>> 8;
                    state <= CALC_TERMS;
                end

                // -----------------------------------------------------------------
                // ?????????? m*sin(?)*cos(f) ? n*sin(?)*sin(f)
                // ??????????: ????? ???????? ?????????? m_reg ? n_reg
                CALC_TERMS: begin
                    m_term <= $signed({{28{1'b0}}, m_reg}) * sin_theta_cos_phi  >>> 8;
                    n_term <= $signed({{28{1'b0}}, n_reg}) * sin_theta_sin_phi  >>> 8;
                    state <= CALC_PHASE;
                end

                // -----------------------------------------------------------------
                // ?????????? ????: phase = -K * D * (m_term + n_term)
                // ??????????: ????? 32-?????? ????????? K ? D
                CALC_PHASE: begin
                    phase <= -(($signed({{16{K[15]}}, K}) * $signed({{16{D[15]}}, D}) *
                                (m_term + n_term)) >>> 24);
                    state <= CALC_EXP;
                end

                // -----------------------------------------------------------------
                // ?????????? exp(j*phase) = cos(phase) + j*sin(phase) ?? LUT
                CALC_EXP: begin
                    phase_idx  = angle_to_lut_index(phase[15:0] & 16'hFFFF);
                    exp_real  <= cos_lut[phase_idx];
                    exp_imag  <= sin_lut[phase_idx];
                    state     <= STORE;
                end

                // -----------------------------------------------------------------
                // ?????????? ???? ? ??????? ? ?????????? ????????
                STORE: begin
                    weights_real[{m_reg[1:0], n_reg[1:0]}] <= exp_real;
                    weights_imag[{m_reg[1:0], n_reg[1:0]}] <= exp_imag;

                    if (n_reg < N - 1) begin
                        n_reg <= n_reg + 1;
                        state <= CALC_TERMS;
                    end else if (m_reg < N - 1) begin
                        n_reg <= 4'h0;
                        m_reg <= m_reg + 1;
                        state <= CALC_TERMS;
                    end else begin
                        state <= DONE;
                    end
                end

                // -----------------------------------------------------------------
                DONE: begin
                    weights_ready <= 1'b1;
                    calc_busy     <= 1'b0;
                    if (!start_calc)
                        state <= IDLE;
                end

                default: state <= IDLE;

            endcase
        end
    end

endmodule