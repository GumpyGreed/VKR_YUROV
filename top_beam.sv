
module beamforming_system_4x4 (
    input wire clk_100MHz,           
    input wire clk_50MHz,            
    input wire rst_n,
    
    input wire signed [15:0] theta,  
    input wire signed [15:0] phi,    
    input wire update_weights,       
    
    input wire signed [15:0] adc_data [0:15],
    input wire adc_data_valid,       
    
    output wire signed [31:0] beam_output_real, 
    output wire signed [31:0] beam_output_imag, 
    output wire beam_output_valid,              
    output wire weights_ready                   
);

    
    wire signed [15:0] weights_real [0:15];
    wire signed [15:0] weights_imag [0:15];
    wire calc_busy;
    
    wire signed [31:0] beam_real, beam_imag;
    
    
    beamforming_weights_4x4 weight_gen (
        .clk(clk_100MHz),
        .rst_n(rst_n),
        .start_calc(update_weights),
        .theta0(theta),
        .phi0(phi),
        .weights_real(weights_real),
        .weights_imag(weights_imag),
        .weights_ready(weights_ready),
        .calc_busy(calc_busy)
    );
    
    
    beamforming_complex_4x4_balanced beamformer (
        .clk_50MHz(clk_50MHz),
        .rst_n(rst_n),
        .adc_data(adc_data),
        .adc_data_valid(adc_data_valid),
        .weights_real(weights_real),
        .weights_imag(weights_imag),
        .weights_ready(weights_ready),
        .beam_output_real(beam_output_real),
        .beam_output_imag(beam_output_imag),
        .beam_output_valid(beam_output_valid)
    );

endmodule

module beamforming_complex_4x4 (
    input wire clk_50MHz,
    input wire rst_n,
    input wire signed [15:0] adc_data [0:15],
    input wire adc_data_valid,
    input wire signed [15:0] weights_real [0:15],
    input wire signed [15:0] weights_imag [0:15],
    input wire weights_ready,
    output reg signed [31:0] beam_output_real,
    output reg signed [31:0] beam_output_imag,
    output reg beam_output_valid
);

    reg signed [31:0] mult_real [0:15];
    reg signed [31:0] mult_imag [0:15];
    
    reg signed [31:0] sum_real_stage1 [0:7];
    reg signed [31:0] sum_imag_stage1 [0:7];
    reg signed [31:0] sum_real_stage2 [0:3];
    reg signed [31:0] sum_imag_stage2 [0:3];
    reg signed [31:0] sum_real_stage3 [0:1];
    reg signed [31:0] sum_imag_stage3 [0:1];
    
    reg [3:0] valid_pipeline;
    
    always @(posedge clk_50MHz or negedge rst_n) begin
        if (!rst_n) begin
            for (int i = 0; i < 16; i = i + 1) begin
                mult_real[i] <= 0;
                mult_imag[i] <= 0;
            end
            
            for (int i = 0; i < 8; i = i + 1) begin
                sum_real_stage1[i] <= 0;
                sum_imag_stage1[i] <= 0;
            end
            
            for (int i = 0; i < 4; i = i + 1) begin
                sum_real_stage2[i] <= 0;
                sum_imag_stage2[i] <= 0;
            end
            
            for (int i = 0; i < 2; i = i + 1) begin
                sum_real_stage3[i] <= 0;
                sum_imag_stage3[i] <= 0;
            end
            
            beam_output_real <= 0;
            beam_output_imag <= 0;
            beam_output_valid <= 0;
            valid_pipeline <= 0;
            
        end else if (adc_data_valid && weights_ready) begin
            valid_pipeline <= {valid_pipeline[2:0], 1'b1};
            
            for (int i = 0; i < 16; i = i + 1) begin
                mult_real[i] <= adc_data[i] * weights_real[i];
                mult_imag[i] <= adc_data[i] * weights_imag[i];
            end
            
            for (int i = 0; i < 8; i = i + 1) begin
                sum_real_stage1[i] <= mult_real[2*i] + mult_real[2*i + 1];
                sum_imag_stage1[i] <= mult_imag[2*i] + mult_imag[2*i + 1];
            end
            
            for (int i = 0; i < 4; i = i + 1) begin
                sum_real_stage2[i] <= sum_real_stage1[2*i] + sum_real_stage1[2*i + 1];
                sum_imag_stage2[i] <= sum_imag_stage1[2*i] + sum_imag_stage1[2*i + 1];
            end
            
            for (int i = 0; i < 2; i = i + 1) begin
                sum_real_stage3[i] <= sum_real_stage2[2*i] + sum_real_stage2[2*i + 1];
                sum_imag_stage3[i] <= sum_imag_stage2[2*i] + sum_imag_stage2[2*i + 1];
            end
            
            beam_output_real <= sum_real_stage3[0] + sum_real_stage3[1];
            beam_output_imag <= sum_imag_stage3[0] + sum_imag_stage3[1];
            
            beam_output_valid <= valid_pipeline[3];
            
        end else begin
            beam_output_valid <= 0;
            valid_pipeline <= 0;
        end
    end

endmodule

// ============================================================
// Последовательная реализация beamforming с минимальной логикой
// Использует 1 умножитель и 1 аккумулятор
// ============================================================

module beamforming_complex_4x4_minimal_logic (
    input wire clk_50MHz,
    input wire rst_n,
    input wire signed [15:0] adc_data [0:15],
    input wire adc_data_valid,
    input wire signed [15:0] weights_real [0:15],
    input wire signed [15:0] weights_imag [0:15],
    input wire weights_ready,
    output reg signed [31:0] beam_output_real,
    output reg signed [31:0] beam_output_imag,
    output reg beam_output_valid
);

    // Регистры для последовательной обработки
    reg [3:0] state;
    reg [4:0] element_counter;
    reg signed [31:0] accum_real;
    reg signed [31:0] accum_imag;
    
    // Временные регистры для умножения
    reg signed [15:0] adc_data_reg;
    reg signed [15:0] weight_real_reg;
    reg signed [15:0] weight_imag_reg;
    reg signed [31:0] mult_real;
    reg signed [31:0] mult_imag;
    
    // Определение состояний
    localparam IDLE        = 4'h0;
    localparam LOAD_DATA   = 4'h1;
    localparam MULT_REAL   = 4'h2;
    localparam MULT_IMAG   = 4'h3;
    localparam ACCUMULATE  = 4'h4;
    localparam NEXT_ELEM   = 4'h5;
    localparam OUTPUT      = 4'h6;
    
    always @(posedge clk_50MHz or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            element_counter <= 0;
            accum_real <= 0;
            accum_imag <= 0;
            beam_output_real <= 0;
            beam_output_imag <= 0;
            beam_output_valid <= 0;
        end else begin
            case (state)
                IDLE: begin
                    beam_output_valid <= 0;
                    if (adc_data_valid && weights_ready) begin
                        state <= LOAD_DATA;
                        element_counter <= 0;
                        accum_real <= 0;
                        accum_imag <= 0;
                    end
                end
                
                LOAD_DATA: begin
                    // Загружаем данные для текущего элемента
                    adc_data_reg <= adc_data[element_counter];
                    weight_real_reg <= weights_real[element_counter];
                    weight_imag_reg <= weights_imag[element_counter];
                    state <= MULT_REAL;
                end
                
                MULT_REAL: begin
                    // Умножаем real часть
                    mult_real <= adc_data_reg * weight_real_reg;
                    state <= MULT_IMAG;
                end
                
                MULT_IMAG: begin
                    // Умножаем imag часть
                    mult_imag <= adc_data_reg * weight_imag_reg;
                    state <= ACCUMULATE;
                end
                
                ACCUMULATE: begin
                    // Аккумулируем результат
                    accum_real <= accum_real + mult_real;
                    accum_imag <= accum_imag + mult_imag;
                    state <= NEXT_ELEM;
                end
                
                NEXT_ELEM: begin
                    // Переход к следующему элементу
                    if (element_counter < 15) begin
                        element_counter <= element_counter + 1;
                        state <= LOAD_DATA;
                    end else begin
                        state <= OUTPUT;
                    end
                end
                
                OUTPUT: begin
                    // Вывод результата
                    beam_output_real <= accum_real;
                    beam_output_imag <= accum_imag;
                    beam_output_valid <= 1;
                    state <= IDLE;
                end
                
                default: state <= IDLE;
            endcase
        end
    end

endmodule

// ============================================================
// Компромиссная реализация beamforming
// Использует 4 умножителя с конвейерной обработкой
// ============================================================

module beamforming_complex_4x4_balanced (
    input wire clk_50MHz,
    input wire rst_n,
    input wire signed [15:0] adc_data [0:15],
    input wire adc_data_valid,
    input wire signed [15:0] weights_real [0:15],
    input wire signed [15:0] weights_imag [0:15],
    input wire weights_ready,
    output reg signed [31:0] beam_output_real,
    output reg signed [31:0] beam_output_imag,
    output reg beam_output_valid
);

    // Регистры для обработки по 4 элемента за цикл
    reg [2:0] state;
    reg [1:0] group_counter;  // 4 группы по 4 элемента
    reg signed [31:0] group_sum_real [0:3];
    reg signed [31:0] group_sum_imag [0:3];
    
    // Промежуточные регистры умножения
    reg signed [31:0] mult_real_0, mult_real_1, mult_real_2, mult_real_3;
    reg signed [31:0] mult_imag_0, mult_imag_1, mult_imag_2, mult_imag_3;
    
    // Регистры для задержки
    reg [2:0] valid_delay;
    
    // Определение состояний
    localparam IDLE        = 3'h0;
    localparam GROUP_0     = 3'h1;
    localparam GROUP_1     = 3'h2;
    localparam GROUP_2     = 3'h3;
    localparam GROUP_3     = 3'h4;
    localparam SUMMATION   = 3'h5;
	localparam FIN_SUM     = 3'h6;
    localparam OUTPUT      = 3'h7;
    
    always @(posedge clk_50MHz or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            group_counter <= 0;
            beam_output_real <= 0;
            beam_output_imag <= 0;
            beam_output_valid <= 0;
            valid_delay <= 0;
            
            for (int i = 0; i < 4; i = i + 1) begin
                group_sum_real[i] <= 0;
                group_sum_imag[i] <= 0;
            end
        end else begin
            // Сдвиг задержки валидности
            valid_delay <= {valid_delay[1:0], (state == IDLE && adc_data_valid && weights_ready)};
            
            case (state)
                IDLE: begin
                    beam_output_valid <= 0;
                    if (adc_data_valid && weights_ready) begin
                        state <= GROUP_0;
                        group_counter <= 0;
                        
                        // Инициализация групповых сумм
                        for (int i = 0; i < 4; i = i + 1) begin
                            group_sum_real[i] <= 0;
                            group_sum_imag[i] <= 0;
                        end
                    end
                end
                
                GROUP_0: begin
                    // Обработка элементов 0-3
                    mult_real_0 <= adc_data[0] * weights_real[0];
                    mult_imag_0 <= adc_data[0] * weights_imag[0];
                    mult_real_1 <= adc_data[1] * weights_real[1];
                    mult_imag_1 <= adc_data[1] * weights_imag[1];
                    mult_real_2 <= adc_data[2] * weights_real[2];
                    mult_imag_2 <= adc_data[2] * weights_imag[2];
                    mult_real_3 <= adc_data[3] * weights_real[3];
                    mult_imag_3 <= adc_data[3] * weights_imag[3];
                    
                    state <= GROUP_1;
                end
                
                GROUP_1: begin
                    // Суммирование группы 0-3 и обработка элементов 4-7
                    group_sum_real[0] <= mult_real_0 + mult_real_1 + mult_real_2 + mult_real_3;
                    group_sum_imag[0] <= mult_imag_0 + mult_imag_1 + mult_imag_2 + mult_imag_3;
                    
                    mult_real_0 <= adc_data[4] * weights_real[4];
                    mult_imag_0 <= adc_data[4] * weights_imag[4];
                    mult_real_1 <= adc_data[5] * weights_real[5];
                    mult_imag_1 <= adc_data[5] * weights_imag[5];
                    mult_real_2 <= adc_data[6] * weights_real[6];
                    mult_imag_2 <= adc_data[6] * weights_imag[6];
                    mult_real_3 <= adc_data[7] * weights_real[7];
                    mult_imag_3 <= adc_data[7] * weights_imag[7];
                    
                    state <= GROUP_2;
                end
                
                GROUP_2: begin
                    // Суммирование группы 4-7 и обработка элементов 8-11
                    group_sum_real[1] <= mult_real_0 + mult_real_1 + mult_real_2 + mult_real_3;
                    group_sum_imag[1] <= mult_imag_0 + mult_imag_1 + mult_imag_2 + mult_imag_3;
                    
                    mult_real_0 <= adc_data[8] * weights_real[8];
                    mult_imag_0 <= adc_data[8] * weights_imag[8];
                    mult_real_1 <= adc_data[9] * weights_real[9];
                    mult_imag_1 <= adc_data[9] * weights_imag[9];
                    mult_real_2 <= adc_data[10] * weights_real[10];
                    mult_imag_2 <= adc_data[10] * weights_imag[10];
                    mult_real_3 <= adc_data[11] * weights_real[11];
                    mult_imag_3 <= adc_data[11] * weights_imag[11];
                    
                    state <= GROUP_3;
                end
                
                GROUP_3: begin
                    // Суммирование группы 8-11 и обработка элементов 12-15
                    group_sum_real[2] <= mult_real_0 + mult_real_1 + mult_real_2 + mult_real_3;
                    group_sum_imag[2] <= mult_imag_0 + mult_imag_1 + mult_imag_2 + mult_imag_3;
                    
                    mult_real_0 <= adc_data[12] * weights_real[12];
                    mult_imag_0 <= adc_data[12] * weights_imag[12];
                    mult_real_1 <= adc_data[13] * weights_real[13];
                    mult_imag_1 <= adc_data[13] * weights_imag[13];
                    mult_real_2 <= adc_data[14] * weights_real[14];
                    mult_imag_2 <= adc_data[14] * weights_imag[14];
                    mult_real_3 <= adc_data[15] * weights_real[15];
                    mult_imag_3 <= adc_data[15] * weights_imag[15];
                    
                    state <= SUMMATION;
                end
                
                SUMMATION: begin
                    // Суммирование группы 12-15 и финальное суммирование
                    group_sum_real[3] <= mult_real_0 + mult_real_1 + mult_real_2 + mult_real_3;
                    group_sum_imag[3] <= mult_imag_0 + mult_imag_1 + mult_imag_2 + mult_imag_3;
                    
                    state <= FIN_SUM;
                end	 
				
				FIN_SUM: begin
				
					beam_output_real <= group_sum_real[0] + group_sum_real[1] + 
                                       group_sum_real[2] + group_sum_real[3];
                    beam_output_imag <= group_sum_imag[0] + group_sum_imag[1] + 
                                       group_sum_imag[2] + group_sum_imag[3];
                    
                    state <= OUTPUT;
                end
                
                OUTPUT: begin
                    beam_output_valid <= 1;
                    state <= IDLE;
                end
                
                default: state <= IDLE;
            endcase
        end
    end

endmodule

// ============================================================
// Реализация beamforming с минимизацией DSP блоков
// Использует 2 DSP блока с мультиплексированием
// ============================================================

module beamforming_complex_4x4_min_dsp (
    input wire clk_50MHz,
    input wire rst_n,
    input wire signed [15:0] adc_data [0:15],
    input wire adc_data_valid,
    input wire signed [15:0] weights_real [0:15],
    input wire signed [15:0] weights_imag [0:15],
    input wire weights_ready,
    output reg signed [31:0] beam_output_real,
    output reg signed [31:0] beam_output_imag,
    output reg beam_output_valid
);

    // Регистры для мультиплексирования
    reg [4:0] state;
    reg [4:0] elem_index;
    reg signed [31:0] accum_real;
    reg signed [31:0] accum_imag;
    
    // Регистры для работы с DSP блоками
    reg signed [15:0] adc_data_reg;
    reg signed [15:0] weight_reg;
    reg signed [31:0] dsp_result;
    reg dsp_mode;  // 0 - real, 1 - imag
    
    // Определение состояний
    localparam IDLE        = 5'h0;
    localparam LOAD_REAL   = 5'h1;
    localparam MULT_REAL   = 5'h2;
    localparam ACC_REAL    = 5'h3;
    localparam LOAD_IMAG   = 5'h4;
    localparam MULT_IMAG   = 5'h5;
    localparam ACC_IMAG    = 5'h6;
    localparam NEXT_ELEM   = 5'h7;
    localparam OUTPUT      = 5'h8;
    
    // DSP блок - умножитель 16x16 с регистром
    always @(posedge clk_50MHz) begin
        dsp_result <= adc_data_reg * weight_reg;
    end
    
    always @(posedge clk_50MHz or negedge rst_n) begin
        if (!rst_n) begin
            state <= IDLE;
            elem_index <= 0;
            accum_real <= 0;
            accum_imag <= 0;
            beam_output_real <= 0;
            beam_output_imag <= 0;
            beam_output_valid <= 0;
            dsp_mode <= 0;
        end else begin
            case (state)
                IDLE: begin
                    beam_output_valid <= 0;
                    if (adc_data_valid && weights_ready) begin
                        state <= LOAD_REAL;
                        elem_index <= 0;
                        accum_real <= 0;
                        accum_imag <= 0;
                    end
                end
                
                LOAD_REAL: begin
                    // Загружаем данные для умножения реальной части
                    adc_data_reg <= adc_data[elem_index];
                    weight_reg <= weights_real[elem_index];
                    dsp_mode <= 0;
                    state <= MULT_REAL;
                end
                
                MULT_REAL: begin
                    // Ждем результат умножения (1 такт задержки DSP)
                    state <= ACC_REAL;
                end
                
                ACC_REAL: begin
                    // Аккумулируем реальную часть
                    accum_real <= accum_real + dsp_result;
                    state <= LOAD_IMAG;
                end
                
                LOAD_IMAG: begin
                    // Загружаем данные для умножения мнимой части
                    adc_data_reg <= adc_data[elem_index];
                    weight_reg <= weights_imag[elem_index];
                    dsp_mode <= 1;
                    state <= MULT_IMAG;
                end
                
                MULT_IMAG: begin
                    // Ждем результат умножения
                    state <= ACC_IMAG;
                end
                
                ACC_IMAG: begin
                    // Аккумулируем мнимую часть
                    accum_imag <= accum_imag + dsp_result;
                    state <= NEXT_ELEM;
                end
                
                NEXT_ELEM: begin
                    // Переход к следующему элементу
                    if (elem_index < 15) begin
                        elem_index <= elem_index + 1;
                        state <= LOAD_REAL;
                    end else begin
                        state <= OUTPUT;
                    end
                end
                
                OUTPUT: begin
                    // Вывод результата
                    beam_output_real <= accum_real;
                    beam_output_imag <= accum_imag;
                    beam_output_valid <= 1;
                    state <= IDLE;
                end
                
                default: state <= IDLE;
            endcase
        end
    end

endmodule