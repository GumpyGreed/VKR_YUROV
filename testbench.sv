`timescale 1ns/1ps

module tb_beam_pattern_test;

    // -------------------------------------------------------
    // Временные константы
    // -------------------------------------------------------
    localparam CLK100_HALF   = 5;    // 100 MHz
    localparam CLK50_HALF    = 10;   //  50 MHz
    localparam PIPELINE_DEPTH = 5;   // глубина конвейера бимформера
    localparam WEIGHT_TIMEOUT = 600; // тактов ожидания весов
    localparam OUTPUT_TIMEOUT = 300; // тактов ожидания выхода

    localparam real PI = 3.14159265358979;

    // -------------------------------------------------------
    // Порты DUT
    // -------------------------------------------------------
    reg        clk_100MHz;
    reg        clk_50MHz;
    reg        rst_n;

    reg [15:0] theta;
    reg [15:0] phi;
    reg        update_weights;

    reg [15:0] adc_ch0,  adc_ch1,  adc_ch2,  adc_ch3;
    reg [15:0] adc_ch4,  adc_ch5,  adc_ch6,  adc_ch7;
    reg [15:0] adc_ch8,  adc_ch9,  adc_ch10, adc_ch11;
    reg [15:0] adc_ch12, adc_ch13, adc_ch14, adc_ch15;
    reg        adc_data_valid;

    wire [31:0] beam_output_real;
    wire [31:0] beam_output_imag;
    wire        beam_output_valid;
    wire        weights_ready;

    // -------------------------------------------------------
    // Соединение каналов
    // -------------------------------------------------------
    wire signed [15:0] adc_bus [0:15];
    assign adc_bus[0]  = adc_ch0;   assign adc_bus[1]  = adc_ch1;
    assign adc_bus[2]  = adc_ch2;   assign adc_bus[3]  = adc_ch3;
    assign adc_bus[4]  = adc_ch4;   assign adc_bus[5]  = adc_ch5;
    assign adc_bus[6]  = adc_ch6;   assign adc_bus[7]  = adc_ch7;
    assign adc_bus[8]  = adc_ch8;   assign adc_bus[9]  = adc_ch9;
    assign adc_bus[10] = adc_ch10;  assign adc_bus[11] = adc_ch11;
    assign adc_bus[12] = adc_ch12;  assign adc_bus[13] = adc_ch13;
    assign adc_bus[14] = adc_ch14;  assign adc_bus[15] = adc_ch15;

    // -------------------------------------------------------
    // DUT
    // -------------------------------------------------------
    beamforming_system_4x4 dut (
        .clk_100MHz       (clk_100MHz),
        .clk_50MHz        (clk_50MHz),
        .rst_n            (rst_n),
        .theta            (theta),
        .phi              (phi),
        .update_weights   (update_weights),
        .adc_data         (adc_bus),
        .adc_data_valid   (adc_data_valid),
        .beam_output_real (beam_output_real),
        .beam_output_imag (beam_output_imag),
        .beam_output_valid(beam_output_valid),
        .weights_ready    (weights_ready)
    );

    // -------------------------------------------------------
    // Тактовые генераторы
    // -------------------------------------------------------
    initial clk_100MHz = 1'b0;
    always #CLK100_HALF clk_100MHz = ~clk_100MHz;

    initial clk_50MHz = 1'b0;
    always #CLK50_HALF clk_50MHz = ~clk_50MHz;

    // -------------------------------------------------------
    // Переменные
    // -------------------------------------------------------
    integer tw_cnt, to_cnt, collected, sample_num, wr_i;
    integer ang_deg, res_cnt;
    real ang_rad, q88_val, ph, sin_v, sum_r, sum_i_acc, avg_r, avg_i, b_abs, b_abs_db, b_max;
    real res_real [0:36];
    real res_imag [0:36];
    real res_abs  [0:36];
    integer res_angle [0:36];
    integer fd;

    // -------------------------------------------------------
    // Задачи
    // -------------------------------------------------------
    task set_all_channels;
        input [15:0] val;
        begin
            adc_ch0 = val; adc_ch1 = val; adc_ch2 = val; adc_ch3 = val;
            adc_ch4 = val; adc_ch5 = val; adc_ch6 = val; adc_ch7 = val;
            adc_ch8 = val; adc_ch9 = val; adc_ch10 = val; adc_ch11 = val;
            adc_ch12 = val; adc_ch13 = val; adc_ch14 = val; adc_ch15 = val;
        end
    endtask

    task set_channel;
        input integer ch;
        input [15:0] val;
        begin
            case (ch)
                0: adc_ch0 = val;  1: adc_ch1 = val;  2: adc_ch2 = val;  3: adc_ch3 = val;
                4: adc_ch4 = val;  5: adc_ch5 = val;  6: adc_ch6 = val;  7: adc_ch7 = val;
                8: adc_ch8 = val;  9: adc_ch9 = val; 10: adc_ch10 = val; 11: adc_ch11 = val;
                12: adc_ch12 = val; 13: adc_ch13 = val; 14: adc_ch14 = val; 15: adc_ch15 = val;
            endcase
        end
    endtask

    // Правильная генерация плоской волны (фаза только от m)
    task set_plane_wave;
        input real inc_rad;
        input real amplitude;
        input integer k;
        input integer period;
        integer ch, m;
        real phase_shift;
        begin
            for (ch = 0; ch < 16; ch = ch + 1) begin
                m = ch / 4;   // номер строки 0..3
                phase_shift = PI * $itor(m) * $sin(inc_rad);
                sin_v = amplitude * $sin(2.0 * PI * $itor(k) / $itor(period) + phase_shift);
                set_channel(ch, $rtoi(sin_v));
            end
        end
    endtask

    task start_weight_calc;
        input [15:0] th;
        input [15:0] ph;
        begin
            if (weights_ready) begin
                update_weights = 1'b0;
                repeat(10) @(posedge clk_100MHz);
            end
            tw_cnt = 0;
            while (weights_ready && tw_cnt < 80) begin
                @(posedge clk_100MHz);
                tw_cnt = tw_cnt + 1;
            end
            theta = th;
            phi   = ph;
            @(posedge clk_100MHz);
            update_weights = 1'b1;
            tw_cnt = 0;
            while (!weights_ready && tw_cnt < WEIGHT_TIMEOUT) begin
                @(posedge clk_100MHz);
                tw_cnt = tw_cnt + 1;
            end
            if (!weights_ready)
                $display("[TB] ERROR: weight calculation timeout");
        end
    endtask

    task release_weights;
        begin
            update_weights = 1'b0;
            repeat(5) @(posedge clk_100MHz);
        end
    endtask

    task collect_plane_wave;
        input real inc_rad;
        input real amp;
        input integer n_samp;
        input integer period;
        begin
            sum_r = 0.0;
            sum_i_acc = 0.0;
            collected = 0;
            to_cnt = 0;
            sample_num = 0;

            @(posedge clk_50MHz);
            adc_data_valid = 1'b1;

            // Пропускаем первые несколько отсчётов для заполнения конвейера
            repeat(10) @(posedge clk_50MHz);

            while (collected < n_samp && to_cnt < (n_samp + PIPELINE_DEPTH + OUTPUT_TIMEOUT)) begin
                set_plane_wave(inc_rad, amp, sample_num, period);
                @(posedge clk_50MHz);
                if (beam_output_valid) begin
                    sum_r = sum_r + $itor($signed(beam_output_real));
                    sum_i_acc = sum_i_acc + $itor($signed(beam_output_imag));
                    collected = collected + 1;
                end
                sample_num = sample_num + 1;
                to_cnt = to_cnt + 1;
            end

            repeat(PIPELINE_DEPTH + 2) @(posedge clk_50MHz);
            adc_data_valid = 1'b0;
            @(posedge clk_50MHz);

            if (collected > 0) begin
                avg_r = sum_r / $itor(collected);
                avg_i = sum_i_acc / $itor(collected);
            end else begin
                avg_r = 0.0;
                avg_i = 0.0;
            end
        end
    endtask

    // -------------------------------------------------------
    // Основной тест (только TEST 1)
    // -------------------------------------------------------
    initial begin
        fd = $fopen("plane_wave_costeered.csv", "w");
        if (!fd) begin
            $display("ERROR: Cannot open file");
            $stop;
        end
        $fdisplay(fd, "theta_deg,beam_real,beam_imag,beam_abs,beam_abs_dB");

        rst_n = 1'b0;
        update_weights = 1'b0;
        adc_data_valid = 1'b0;
        theta = 16'h0000;
        phi = 16'h0000;
        set_all_channels(16'h0000);

        repeat(20) @(posedge clk_100MHz);
        rst_n = 1'b1;
        repeat(10) @(posedge clk_100MHz);
        $display("[TB] Reset released");

        $display("[TB] TEST 1: Co-steered scan");
        ang_deg = -80;
        res_cnt = 0;
        b_max = 0.0;

        while (ang_deg <= 80) begin
            ang_rad = $itor(ang_deg) * PI / 180.0;
            q88_val = ang_rad * 256.0;
            start_weight_calc($rtoi(q88_val), 16'h0000);
            collect_plane_wave(ang_rad, 512.0, 64, 10);  // 64 отсчёта для усреднения
            release_weights();

            b_abs = $sqrt(avg_r*avg_r + avg_i*avg_i);
            res_real[res_cnt] = avg_r;
            res_imag[res_cnt] = avg_i;
            res_abs[res_cnt] = b_abs;
            res_angle[res_cnt] = ang_deg;
            if (b_abs > b_max) b_max = b_abs;
            $display("theta=%4d  |B|=%9.1f", ang_deg, b_abs);
            res_cnt = res_cnt + 1;
            ang_deg = ang_deg + 5;
        end

        for (wr_i = 0; wr_i < res_cnt; wr_i = wr_i + 1) begin
            if (b_max > 0.0)
                b_abs_db = 20.0 * $log10(res_abs[wr_i] / b_max + 1e-6);
            else
                b_abs_db = -60.0;
            $fdisplay(fd, "%0d,%.2f,%.2f,%.2f,%.2f",
                      res_angle[wr_i], res_real[wr_i], res_imag[wr_i], res_abs[wr_i], b_abs_db);
        end

        $fclose(fd);
        $display("[TB] Simulation complete, max |B| = %.1f", b_max);
        $stop;
    end

endmodule