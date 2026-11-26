// ============================================================================
// Full dense-B buffer with flat row-major addressing.
//
// B is received as a continuous row-major byte stream from the 256-bit
// streamer. This is intentional: when N=16, one stream beat contains two B
// rows; when N=32, it contains one row; when N=64, it contains half a row.
// The buffer therefore must not assume that a beat starts at a row boundary.
//
// The fixed datapath reads one 16-column window. col_tile_i selects the
// requested window while read_row_addr_i selects the K row.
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
    input  logic [NUM_LANES-1:0][((NUM_B_ROWS > 1) ? $clog2(NUM_B_ROWS) : 1)-1:0] read_row_addr_i,
    input  logic [((NUM_B_COLS/NUM_MACS > 1) ? $clog2(NUM_B_COLS/NUM_MACS) : 1)-1:0] col_tile_i,
    output logic [NUM_LANES-1:0][NUM_MACS-1:0][DATA_WIDTH-1:0] rdata_b_o
);
    localparam int unsigned ELEMS_PER_WORD = STREAM_WORD_BIT / DATA_WIDTH;
    localparam int unsigned B_ELEMENTS     = NUM_B_ROWS * NUM_B_COLS;
    localparam int unsigned B_WORDS        = (B_ELEMENTS + ELEMS_PER_WORD - 1) / ELEMS_PER_WORD;
    localparam int unsigned B_ADDR_W       = (B_ELEMENTS > 1) ? $clog2(B_ELEMENTS) : 1;
    localparam int unsigned WORD_ADDR_W    = (B_WORDS > 1) ? $clog2(B_WORDS) : 1;
    localparam int unsigned TILE_COUNT      = NUM_B_COLS / NUM_MACS;

    // Flat packed storage preserves the exact order of bytes in TCDM beats.
    logic [B_ELEMENTS-1:0][DATA_WIDTH-1:0] mem_q;
    logic [WORD_ADDR_W-1:0] write_word_q;

    for (genvar lane = 0; lane < NUM_LANES; lane++) begin : gen_read_lanes
        for (genvar col = 0; col < NUM_MACS; col++) begin : gen_read_cols
            wire [B_ADDR_W-1:0] flat_addr;
            assign flat_addr = (read_row_addr_i[lane] * NUM_B_COLS)
                             + (col_tile_i * NUM_MACS)
                             + col;
            assign rdata_b_o[lane][col] = mem_q[flat_addr];
        end
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni)
            write_word_q <= '0;
        else if (clear_i)
            write_word_q <= '0;
        else if (write_en_i) begin
            if (write_word_q == B_WORDS-1)
                write_word_q <= '0;
            else
                write_word_q <= write_word_q + 1'b1;
        end
    end

    if (USE_LATCHES) begin : gen_latches
        for (genvar word_idx = 0; word_idx < B_WORDS; word_idx++) begin : gen_words
            logic clk_word;
            tc_clk_gating i_cg (
                .clk_i(clk_i),
                .en_i(((write_en_i && (write_word_q == word_idx)) || clear_i)),
                .test_en_i('0),
                .clk_o(clk_word)
            );

            always_latch begin
                if (clk_word) begin
                    for (int elem = 0; elem < ELEMS_PER_WORD; elem++) begin
                        if ((word_idx * ELEMS_PER_WORD + elem) < B_ELEMENTS) begin
                            if (clear_i)
                                mem_q[word_idx * ELEMS_PER_WORD + elem] = '0;
                            else if (write_en_i && (write_word_q == word_idx))
                                mem_q[word_idx * ELEMS_PER_WORD + elem] =
                                    wdata_i[elem*DATA_WIDTH +: DATA_WIDTH];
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
                for (int elem = 0; elem < ELEMS_PER_WORD; elem++) begin
                    if ((write_word_q * ELEMS_PER_WORD + elem) < B_ELEMENTS)
                        mem_q[write_word_q * ELEMS_PER_WORD + elem] <=
                            wdata_i[elem*DATA_WIDTH +: DATA_WIDTH];
                end
            end
        end
    end

    initial begin : p_check_parameters
        if (DATA_WIDTH == 0 || STREAM_WORD_BIT == 0 || (STREAM_WORD_BIT % DATA_WIDTH) != 0)
            $error("STREAM_WORD_BIT must be a positive multiple of DATA_WIDTH");
        if (NUM_MACS == 0 || NUM_B_ROWS == 0 || NUM_B_COLS == 0)
            $error("B buffer dimensions must be non-zero");
        if ((NUM_B_COLS % NUM_MACS) != 0)
            $error("NUM_B_COLS must be divisible by NUM_MACS");
        if (TILE_COUNT == 0)
            $error("B buffer must contain at least one output-column tile");
    end
endmodule
