// ============================================================================
// Full dense-B buffer with tile-column selection at the read ports.
//
// The streamer writes B in row-major order. Each STREAM_WORD_BIT beat fills
// the next word of a B row; for the 32x32 INT8 / 256-bit configuration this is
// exactly one complete 32-byte row per beat.
//
// The 16 MACs only see one 16-column window at a time. col_tile_i selects that
// window without reloading B and without putting tile state in the streamer.
// ============================================================================
module b_buffer #(
    parameter int unsigned DATA_WIDTH      = 8,
    parameter int unsigned NUM_MACS        = 16,
    parameter int unsigned NUM_B_ROWS      = 32,
    parameter int unsigned NUM_B_COLS      = 32,
    parameter int unsigned STREAM_WORD_BIT = 256,
    parameter int unsigned NUM_LANES       = 16,
    parameter bit          USE_LATCHES     = 0
) (
    input  logic clk_i,
    input  logic rst_ni,
    input  logic clear_i,
    input  logic write_en_i,
    input  logic [STREAM_WORD_BIT-1:0] wdata_i,
    input  logic [NUM_LANES-1:0][$clog2(NUM_B_ROWS)-1:0] read_row_addr_i,
    input  logic [((NUM_B_COLS/NUM_MACS > 1) ? $clog2(NUM_B_COLS/NUM_MACS) : 1)-1:0] col_tile_i,
    output logic [NUM_LANES-1:0][NUM_MACS-1:0][DATA_WIDTH-1:0] rdata_b_o
);
    localparam int unsigned ELEMS_PER_WORD = STREAM_WORD_BIT / DATA_WIDTH;
    localparam int unsigned WORDS_PER_ROW = (NUM_B_COLS + ELEMS_PER_WORD - 1) / ELEMS_PER_WORD;
    localparam int unsigned ROW_ADDR_W = (NUM_B_ROWS > 1) ? $clog2(NUM_B_ROWS) : 1;
    localparam int unsigned WORD_ADDR_W = (WORDS_PER_ROW > 1) ? $clog2(WORDS_PER_ROW) : 1;
    localparam int unsigned TILE_COUNT = NUM_B_COLS / NUM_MACS;
    localparam int unsigned TILE_ADDR_W = (TILE_COUNT > 1) ? $clog2(TILE_COUNT) : 1;

    logic [NUM_B_ROWS-1:0][NUM_B_COLS-1:0][DATA_WIDTH-1:0] mem_q;
    logic [ROW_ADDR_W-1:0] write_row_q;
    logic [WORD_ADDR_W-1:0] write_word_q;

    for (genvar lane = 0; lane < NUM_LANES; lane++) begin : gen_read_ports
        for (genvar col = 0; col < NUM_MACS; col++) begin : gen_tile_columns
            assign rdata_b_o[lane][col] =
                mem_q[read_row_addr_i[lane]][(col_tile_i * NUM_MACS) + col];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            write_row_q  <= '0;
            write_word_q <= '0;
        end else if (clear_i) begin
            write_row_q  <= '0;
            write_word_q <= '0;
        end else if (write_en_i) begin
            if (write_word_q == WORDS_PER_ROW-1) begin
                write_word_q <= '0;
                if (write_row_q == NUM_B_ROWS-1)
                    write_row_q <= '0;
                else
                    write_row_q <= write_row_q + 1'b1;
            end else begin
                write_word_q <= write_word_q + 1'b1;
            end
        end
    end

    if (USE_LATCHES) begin : gen_latches
        logic [NUM_B_ROWS-1:0] clk_row;
        for (genvar r = 0; r < NUM_B_ROWS; r++) begin : gen_rows
            tc_clk_gating i_cg (
                .clk_i(clk_i),
                .en_i(((write_en_i && (write_row_q == r)) || clear_i)),
                .test_en_i('0),
                .clk_o(clk_row[r])
            );
            always_latch begin
                if (clk_row[r]) begin
                    if (clear_i)
                        mem_q[r] = '0;
                    else if (write_en_i && (write_row_q == r)) begin
                        for (int e = 0; e < ELEMS_PER_WORD; e++) begin
                            if ((write_word_q * ELEMS_PER_WORD + e) < NUM_B_COLS)
                                mem_q[r][write_word_q * ELEMS_PER_WORD + e] =
                                    wdata_i[e*DATA_WIDTH +: DATA_WIDTH];
                        end
                    end
                end
            end
        end
    end else begin : gen_flip_flops
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if (!rst_ni)
                mem_q <= '0;
            else if (clear_i)
                mem_q <= '0;
            else if (write_en_i) begin
                for (int e = 0; e < ELEMS_PER_WORD; e++) begin
                    if ((write_word_q * ELEMS_PER_WORD + e) < NUM_B_COLS) begin
                        mem_q[write_row_q][write_word_q * ELEMS_PER_WORD + e] <=
                            wdata_i[e*DATA_WIDTH +: DATA_WIDTH];
                    end
                end
            end
        end
    end

    initial begin : p_check_parameters
        if ((NUM_B_COLS % NUM_MACS) != 0)
            $error("NUM_B_COLS must be divisible by NUM_MACS");
        if ((STREAM_WORD_BIT % DATA_WIDTH) != 0)
            $error("STREAM_WORD_BIT must be divisible by DATA_WIDTH");
        if (TILE_COUNT == 0)
            $error("B buffer must contain at least one MAC-width column tile");
    end
endmodule
