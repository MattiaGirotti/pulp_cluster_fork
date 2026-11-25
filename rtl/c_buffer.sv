// ============================================================================
// C buffer for one output tile (NUM_C_ROWS x NUM_MACS).
// The streamer reads one 16-element INT8 output row per write-back transfer.
// ============================================================================
module c_buffer #(
    parameter int unsigned DATA_WIDTH_OUT = 8,
    parameter int unsigned NUM_MACS       = 16,
    parameter int unsigned NUM_C_ROWS     = 16,
    parameter bit          USE_LATCHES    = 0
) (
    input  logic clk_i,
    input  logic rst_ni,
    input  logic clear_i,
    input  logic write_en_i,
    input  logic [NUM_C_ROWS-1:0][NUM_MACS-1:0][DATA_WIDTH_OUT-1:0] wdata_i,
    input  logic [$clog2(NUM_C_ROWS)-1:0] read_row_addr_i,
    output logic [NUM_MACS*DATA_WIDTH_OUT-1:0] rdata_c_o
);
    logic [NUM_C_ROWS-1:0][NUM_MACS-1:0][DATA_WIDTH_OUT-1:0] mem_q;

    assign rdata_c_o = mem_q[read_row_addr_i];

    if (USE_LATCHES) begin : gen_latches
        logic [NUM_C_ROWS-1:0] clk_row;
        for (genvar r = 0; r < NUM_C_ROWS; r++) begin : gen_rows
            tc_clk_gating i_cg (
                .clk_i(clk_i),
                .en_i(write_en_i || clear_i),
                .test_en_i('0),
                .clk_o(clk_row[r])
            );
            always_latch begin
                if (clk_row[r]) begin
                    if (clear_i)
                        mem_q[r] = '0;
                    else if (write_en_i)
                        mem_q[r] = wdata_i[r];
                end
            end
        end
    end else begin : gen_flip_flops
        always_ff @(posedge clk_i or negedge rst_ni) begin
            if (!rst_ni)
                mem_q <= '0;
            else if (clear_i)
                mem_q <= '0;
            else if (write_en_i)
                mem_q <= wdata_i;
        end
    end
endmodule
