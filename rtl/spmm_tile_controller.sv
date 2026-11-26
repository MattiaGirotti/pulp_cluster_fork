// ============================================================================
// Dedicated output-tile controller.
//
// The input streamer loads all matrices once. This FSM then iterates over the
// MxN output tile grid. For each tile it:
//   1) holds m_tile_o/n_tile_o stable and pulses tile_start_o;
//   2) waits for the scheduler/datapath result;
//   3) pulses store_start_o and waits for c_tile_writer to finish;
//   4) advances to the next tile.
//
// With a 16x16 engine, a 16x16 matrix executes one tile, 32x32 executes
// four tiles, and 64x64 executes sixteen tiles. One final HWPE completion
// pulse is generated after the entire configured grid has been stored.
// ============================================================================
module spmm_tile_controller #(
    parameter int unsigned NUM_M_TILES = 2,
    parameter int unsigned NUM_N_TILES = 2
) (
    input  logic clk_i,
    input  logic rst_ni,
    input  logic clear_i,

    input  logic start_i,
    input  logic tile_done_i,
    input  logic store_done_i,

    output logic tile_start_o,
    output logic store_start_o,
    output logic busy_o,
    output logic done_o,
    output logic [((NUM_M_TILES > 1) ? $clog2(NUM_M_TILES) : 1)-1:0] m_tile_o,
    output logic [((NUM_N_TILES > 1) ? $clog2(NUM_N_TILES) : 1)-1:0] n_tile_o
);
    localparam int unsigned M_TILE_W = (NUM_M_TILES > 1) ? $clog2(NUM_M_TILES) : 1;
    localparam int unsigned N_TILE_W = (NUM_N_TILES > 1) ? $clog2(NUM_N_TILES) : 1;

    typedef enum logic [2:0] {
        ST_IDLE,
        ST_START_TILE,
        ST_WAIT_TILE,
        ST_START_STORE,
        ST_WAIT_STORE,
        ST_DONE
    } state_e;

    state_e state_q, state_d;
    logic [M_TILE_W-1:0] m_tile_q, m_tile_d;
    logic [N_TILE_W-1:0] n_tile_q, n_tile_d;

    assign m_tile_o = m_tile_q;
    assign n_tile_o = n_tile_q;

    always_comb begin
        state_d      = state_q;
        m_tile_d     = m_tile_q;
        n_tile_d     = n_tile_q;
        tile_start_o  = 1'b0;
        store_start_o = 1'b0;
        done_o        = 1'b0;
        busy_o        = (state_q != ST_IDLE);

        case (state_q)
            ST_IDLE: begin
                if (start_i) begin
                    m_tile_d = '0;
                    n_tile_d = '0;
                    state_d  = ST_START_TILE;
                end
            end

            ST_START_TILE: begin
                tile_start_o = 1'b1;
                state_d = ST_WAIT_TILE;
            end

            ST_WAIT_TILE: begin
                if (tile_done_i)
                    state_d = ST_START_STORE;
            end

            ST_START_STORE: begin
                store_start_o = 1'b1;
                state_d = ST_WAIT_STORE;
            end

            ST_WAIT_STORE: begin
                if (store_done_i) begin
                    if ((m_tile_q == NUM_M_TILES-1) &&
                        (n_tile_q == NUM_N_TILES-1)) begin
                        state_d = ST_DONE;
                    end else if (n_tile_q == NUM_N_TILES-1) begin
                        n_tile_d = '0;
                        m_tile_d = m_tile_q + 1'b1;
                        state_d  = ST_START_TILE;
                    end else begin
                        n_tile_d = n_tile_q + 1'b1;
                        state_d  = ST_START_TILE;
                    end
                end
            end

            ST_DONE: begin
                done_o = 1'b1;
                state_d = ST_IDLE;
            end

            default: state_d = ST_IDLE;
        endcase
    end

    always_ff @(posedge clk_i or negedge rst_ni) begin
        if (!rst_ni) begin
            state_q  <= ST_IDLE;
            m_tile_q <= '0;
            n_tile_q <= '0;
        end else if (clear_i) begin
            state_q  <= ST_IDLE;
            m_tile_q <= '0;
            n_tile_q <= '0;
        end else begin
            state_q  <= state_d;
            m_tile_q <= m_tile_d;
            n_tile_q <= n_tile_d;
        end
    end

    initial begin : p_check_parameters
        if (NUM_M_TILES == 0 || NUM_N_TILES == 0)
            $error("The tile grid must contain at least one tile in each dimension");
    end
endmodule
