// ============================================================================
// Parametric SpMM accelerator top: fixed 16x16 compute tile, variable full
// matrix dimensions (multiples of the engine tile dimensions).
//
// Data movement is split by responsibility:
//   - streamer: reads complete row_ptr/B/A/col_id arrays from TCDM once;
//   - tile controller: iterates over the output tile grid;
//   - scheduler/datapath: computes one 16x16 output tile per start pulse;
//   - C tile writer: scatters each tile to its global C address with byte
//     enables, without adding tile logic to the input streamer.
// ============================================================================
`include "hci_helpers.svh"

import hci_package::*;
import hwpe_ctrl_package::*;
import spmm_pkg::*;

module spmm_top #(
    parameter int unsigned DATA_WIDTH      = 8,
    parameter int unsigned NUM_MACS        = 16,
    parameter int unsigned NUM_ROWS        = 16,
    // Matrix dimensions: NUM_B_ROWS is K, MATRIX_ROWS is M, MATRIX_COLS is N.
    parameter int unsigned NUM_B_ROWS     = 32,
    parameter int unsigned MATRIX_ROWS    = 32,
    parameter int unsigned MATRIX_COLS    = 32,
    parameter int unsigned TOTAL_NNZ      = MATRIX_ROWS * NUM_B_ROWS,
    parameter int unsigned TOTAL_PTRS     = MATRIX_ROWS + 1,
    parameter int unsigned ROW_PTR_WIDTH  = 16,
    parameter int unsigned STREAM_WORD_BIT= 256,
    parameter int unsigned DATA_WIDTH_OUT = 8,
    parameter int unsigned N_CORES        = 8,
    parameter bit          USE_LATCHES    = 0,
    parameter hci_package::hci_size_parameter_t `HCI_SIZE_PARAM(tcdm_master) = hci_package::DEFAULT_HCI_SIZE
) (
    input  logic clk_i,
    input  logic rst_ni,
    output logic [N_CORES-1:0][1:0] evt_o,
    output logic busy_o,
    hci_core_intf.initiator tcdm_master,
    hwpe_ctrl_intf_periph.slave target
);
    localparam int unsigned NNZ_ADDR_W = (TOTAL_NNZ > 1) ? $clog2(TOTAL_NNZ) : 1;
    localparam int unsigned ROW_PTR_ADDR_W = (TOTAL_PTRS > 2) ? $clog2(TOTAL_PTRS-1) : 1;
    localparam int unsigned B_ROW_ADDR_W = (NUM_B_ROWS > 1) ? $clog2(NUM_B_ROWS) : 1;
    localparam int unsigned M_TILE_COUNT = MATRIX_ROWS / NUM_ROWS;
    localparam int unsigned N_TILE_COUNT = MATRIX_COLS / NUM_MACS;
    localparam int unsigned M_TILE_W = (M_TILE_COUNT > 1) ? $clog2(M_TILE_COUNT) : 1;
    localparam int unsigned N_TILE_W = (N_TILE_COUNT > 1) ? $clog2(N_TILE_COUNT) : 1;
    localparam int unsigned C_ROW_DATA_W = NUM_MACS * DATA_WIDTH_OUT;
    localparam int unsigned C_ROW_ADDR_W = (NUM_ROWS > 1) ? $clog2(NUM_ROWS) : 1;

    // ---------------------------------------------------------------------
    // ECC boundary and two-source TCDM arbitration.
    // Source 0 is the read-only input streamer; source 1 is the C tile writer.
    // They are never active at the same time, so a static 2:1 mux is enough.
    // ---------------------------------------------------------------------
    localparam hci_size_parameter_t `HCI_SIZE_PARAM(tcdm_master_raw) =
        `HCI_SIZE_PARAM(tcdm_master);
    `HCI_INTF(tcdm_master_raw, clk_i);

    hci_core_intf #(
        .DW  (HCI_SIZE_tcdm_master.DW),
        .AW  (HCI_SIZE_tcdm_master.AW),
        .EW  (HCI_SIZE_tcdm_master.EW),
        .EHW (HCI_SIZE_tcdm_master.EHW)
    ) tcdm_sources [0:1] (.clk(clk_i));

    logic [0:0] tcdm_mux_sel;
    logic c_writer_busy;
    assign tcdm_mux_sel[0] = c_writer_busy;

    hci_core_mux_static #(
        .NB_CHAN             (2),
        .`HCI_SIZE_PARAM(in) (`HCI_SIZE_PARAM(tcdm_master_raw))
    ) i_spmm_tcdm_mux (
        .clk_i   (clk_i),
        .rst_ni  (rst_ni),
        .clear_i ('0),
        .sel_i   (tcdm_mux_sel),
        .in      (tcdm_sources),
        .out     (tcdm_master_raw)
    );

    localparam int unsigned TCDM_ECC_CHUNK_SIZE = 32;
    localparam int unsigned TCDM_ECC_N_CHUNKS =
        HCI_SIZE_tcdm_master.DW / TCDM_ECC_CHUNK_SIZE;
    logic [TCDM_ECC_N_CHUNKS-1:0] tcdm_r_data_single_err;
    logic [TCDM_ECC_N_CHUNKS-1:0] tcdm_r_data_multi_err;
    logic tcdm_r_meta_single_err;
    logic tcdm_r_meta_multi_err;

    hci_ecc_enc #(
        .CHUNK_SIZE                       (TCDM_ECC_CHUNK_SIZE),
        .ENABLE_DATA                      (1'b1),
        .`HCI_SIZE_PARAM(tcdm_target)     (`HCI_SIZE_PARAM(tcdm_master_raw)),
        .`HCI_SIZE_PARAM(tcdm_initiator)  (`HCI_SIZE_PARAM(tcdm_master))
    ) i_spmm_tcdm_ecc_enc (
        .r_data_single_err_o(tcdm_r_data_single_err),
        .r_data_multi_err_o (tcdm_r_data_multi_err),
        .r_meta_single_err_o(tcdm_r_meta_single_err),
        .r_meta_multi_err_o (tcdm_r_meta_multi_err),
        .tcdm_target        (tcdm_master_raw),
        .tcdm_initiator     (tcdm_master)
    );

    // ---------------------------------------------------------------------
    // HWPE control / configuration.
    // ---------------------------------------------------------------------
    spmm_config_t accel_config;
    logic accel_config_valid;
    logic target_clear;
    logic streamer_busy, streamer_done;
    logic tile_ctrl_busy, tile_ctrl_done;
    logic tile_start, store_start;
    logic accel_done, store_done;
    logic [M_TILE_W-1:0] m_tile;
    logic [N_TILE_W-1:0] n_tile;

    spmm_target_decoder #(.OpIdWidth(4)) i_spmm_target_decoder (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .target_clear_o(target_clear),
        .config_ready_i(~busy_o),
        .op_done_i(tile_ctrl_done),
        .config_valid_o(accel_config_valid),
        .config_o(accel_config),
        .target(target)
    );

    assign busy_o = streamer_busy | streamer_done | tile_ctrl_busy | c_writer_busy;

    // ---------------------------------------------------------------------
    // Streamer-to-buffer write paths.
    // ---------------------------------------------------------------------
    logic a_write_en, b_write_en, col_id_write_en, row_ptr_write_en;
    logic [STREAM_WORD_BIT-1:0] a_wdata, b_wdata, col_id_wdata, row_ptr_wdata;
    logic [NUM_ROWS-1:0][NNZ_ADDR_W-1:0] a_read_addr, col_id_read_addr;
    logic [NUM_ROWS-1:0][DATA_WIDTH-1:0] a_data, col_id_data;
    logic [NUM_ROWS-1:0][B_ROW_ADDR_W-1:0] b_read_row_addr;
    logic [NUM_ROWS-1:0][NUM_MACS-1:0][DATA_WIDTH-1:0] b_data;
    logic [NUM_ROWS-1:0][ROW_PTR_ADDR_W-1:0] row_ptr_read_addr;
    logic [NUM_ROWS-1:0][ROW_PTR_WIDTH-1:0] row_ptr_start, row_ptr_end;

    logic buffer_clear;
    assign buffer_clear = target_clear | accel_config_valid;

    streamer #(
        .DATA_WIDTH(DATA_WIDTH),
        .TOTAL_NNZ(TOTAL_NNZ),
        .TOTAL_PTRS(TOTAL_PTRS),
        .ROW_PTR_WIDTH(ROW_PTR_WIDTH),
        .STREAM_WORD_BIT(STREAM_WORD_BIT)
    ) i_spmm_streamer (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(target_clear),
        .start_i(accel_config_valid),
        .busy_o(streamer_busy),
        .done_o(streamer_done),
        .a_base_addr_i(accel_config.a_base_addr),
        .col_id_base_addr_i(accel_config.col_id_base_addr),
        .row_ptr_base_addr_i(accel_config.row_ptr_base_addr),
        .b_base_addr_i(accel_config.b_base_addr),
        .row_ptr_num_words_i(accel_config.row_ptr_num_words),
        .b_num_words_i(accel_config.b_num_words),
        .tcdm_master(tcdm_sources[0]),
        .a_write_en_o(a_write_en),
        .a_wdata_o(a_wdata),
        .b_write_en_o(b_write_en),
        .b_wdata_o(b_wdata),
        .col_id_write_en_o(col_id_write_en),
        .col_id_wdata_o(col_id_wdata),
        .row_ptr_write_en_o(row_ptr_write_en),
        .row_ptr_wdata_o(row_ptr_wdata)
    );

    // ---------------------------------------------------------------------
    // Full-matrix input buffers. B stores the entire KxN matrix; n_tile only
    // changes the 16-column window presented to the fixed-width datapath.
    // ---------------------------------------------------------------------
    a_buffer #(
        .DATA_WIDTH(DATA_WIDTH),
        .TOTAL_NNZ(TOTAL_NNZ),
        .STREAM_WORD_BIT(STREAM_WORD_BIT),
        .NUM_LANES(NUM_ROWS),
        .USE_LATCHES(USE_LATCHES)
    ) i_a_buffer (
        .clk_i(clk_i), .rst_ni(rst_ni), .clear_i(buffer_clear),
        .write_en_i(a_write_en), .wdata_i(a_wdata),
        .read_addr_i(a_read_addr), .rdata_a_o(a_data)
    );

    colID_buffer #(
        .DATA_WIDTH(DATA_WIDTH),
        .TOTAL_ID(TOTAL_NNZ),
        .STREAM_WORD_BIT(STREAM_WORD_BIT),
        .NUM_LANES(NUM_ROWS),
        .USE_LATCHES(USE_LATCHES)
    ) i_colID_buffer (
        .clk_i(clk_i), .rst_ni(rst_ni), .clear_i(buffer_clear),
        .write_en_i(col_id_write_en), .wdata_i(col_id_wdata),
        .read_addr_i(col_id_read_addr), .rdata_o(col_id_data)
    );

    b_buffer #(
        .DATA_WIDTH(DATA_WIDTH),
        .NUM_MACS(NUM_MACS),
        .NUM_B_ROWS(NUM_B_ROWS),
        .NUM_B_COLS(MATRIX_COLS),
        .STREAM_WORD_BIT(STREAM_WORD_BIT),
        .NUM_LANES(NUM_ROWS),
        .USE_LATCHES(USE_LATCHES)
    ) i_b_buffer (
        .clk_i(clk_i), .rst_ni(rst_ni), .clear_i(buffer_clear),
        .write_en_i(b_write_en), .wdata_i(b_wdata),
        .read_row_addr_i(b_read_row_addr), .col_tile_i(n_tile),
        .rdata_b_o(b_data)
    );

    for (genvar lane = 0; lane < NUM_ROWS; lane++) begin : gen_row_ptr_addr
        assign row_ptr_read_addr[lane] = (m_tile * NUM_ROWS) + lane;
    end

    row_ptr_buffer #(
        .DATA_WIDTH(ROW_PTR_WIDTH),
        .TOTAL_PTRS(TOTAL_PTRS),
        .STREAM_WORD_BIT(STREAM_WORD_BIT),
        .NUM_READ_PORTS(NUM_ROWS),
        .USE_LATCHES(USE_LATCHES)
    ) i_row_ptr_buffer (
        .clk_i(clk_i), .rst_ni(rst_ni), .clear_i(buffer_clear),
        .write_en_i(row_ptr_write_en), .wdata_i(row_ptr_wdata),
        .read_row_idx_i(row_ptr_read_addr),
        .rdata_start_o(row_ptr_start), .rdata_end_o(row_ptr_end)
    );

    // ---------------------------------------------------------------------
    // Dedicated tile controller and write-back engine.
    // ---------------------------------------------------------------------
    logic [C_ROW_ADDR_W-1:0] c_read_row_addr;
    logic [C_ROW_DATA_W-1:0] c_rdata;

    spmm_tile_controller #(
        .NUM_M_TILES(M_TILE_COUNT),
        .NUM_N_TILES(N_TILE_COUNT)
    ) i_spmm_tile_controller (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(target_clear),
        .start_i(streamer_done),
        .tile_done_i(accel_done),
        .store_done_i(store_done),
        .tile_start_o(tile_start),
        .store_start_o(store_start),
        .busy_o(tile_ctrl_busy),
        .done_o(tile_ctrl_done),
        .m_tile_o(m_tile),
        .n_tile_o(n_tile)
    );

    c_tile_writer #(
        .NUM_ROWS(NUM_ROWS),
        .NUM_MACS(NUM_MACS),
        .MATRIX_COLS(MATRIX_COLS),
        .STREAM_WORD_BIT(STREAM_WORD_BIT),
        .DATA_WIDTH_OUT(DATA_WIDTH_OUT),
        .NUM_M_TILES(M_TILE_COUNT),
        .NUM_N_TILES(N_TILE_COUNT)
    ) i_c_tile_writer (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(target_clear),
        .start_i(store_start),
        .c_base_addr_i(accel_config.c_base_addr),
        .m_tile_i(m_tile),
        .n_tile_i(n_tile),
        .c_rdata_i(c_rdata),
        .c_read_row_addr_o(c_read_row_addr),
        .busy_o(c_writer_busy),
        .done_o(store_done),
        .tcdm_master(tcdm_sources[1])
    );

    // ---------------------------------------------------------------------
    // Scheduler and datapath. Each tile start clears the accumulators; the
    // row-pointer window and B-column window are held stable for that tile.
    // ---------------------------------------------------------------------
    logic [NUM_ROWS-1:0] dp_in_valid, dp_in_ready;
    logic dp_init, dp_all_inputs_done;
    logic dp_out_valid, dp_out_ready;
    logic c_buf_write_en;
    logic [NUM_ROWS-1:0][NUM_MACS-1:0][DATA_WIDTH_OUT-1:0] dp_data_out;
    logic dp_clear;

    assign dp_clear = target_clear | dp_init;

    scheduler #(
        .DATA_WIDTH(DATA_WIDTH),
        .NUM_MACS(NUM_MACS),
        .NUM_ROWS(NUM_ROWS),
        .TOTAL_NNZ(TOTAL_NNZ),
        .TOTAL_PTRS(TOTAL_PTRS),
        .NUM_B_ROWS(NUM_B_ROWS),
        .ROW_PTR_WIDTH(ROW_PTR_WIDTH),
        .DATA_WIDTH_OUT(DATA_WIDTH_OUT)
    ) i_scheduler (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(target_clear),
        .start_i(tile_start),
        .done_o(accel_done),
        .row_ptr_start_i(row_ptr_start),
        .row_ptr_end_i(row_ptr_end),
        .a_read_addr_o(a_read_addr),
        .col_id_read_addr_o(col_id_read_addr),
        .col_id_i(col_id_data),
        .b_read_row_addr_o(b_read_row_addr),
        .dp_in_valid_o(dp_in_valid),
        .dp_in_ready_i(dp_in_ready),
        .dp_init_o(dp_init),
        .dp_all_inputs_done_o(dp_all_inputs_done),
        .dp_out_valid_i(dp_out_valid),
        .dp_out_ready_o(dp_out_ready),
        .c_write_en_o(c_buf_write_en)
    );

    datapath #(
        .DATA_WIDTH(DATA_WIDTH),
        .NUM_MACS(NUM_MACS),
        .NUM_ROWS(NUM_ROWS),
        .DATA_WIDTH_OUT(DATA_WIDTH_OUT)
    ) i_datapath (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(dp_clear),
        .in_valid_i(dp_in_valid),
        .in_ready_o(dp_in_ready),
        .data_a_i(a_data),
        .data_b_i(b_data),
        .all_inputs_done_i(dp_all_inputs_done),
        .out_valid_o(dp_out_valid),
        .out_ready_i(dp_out_ready),
        .data_out_o(dp_data_out)
    );

    c_buffer #(
        .DATA_WIDTH_OUT(DATA_WIDTH_OUT),
        .NUM_MACS(NUM_MACS),
        .NUM_C_ROWS(NUM_ROWS),
        .USE_LATCHES(USE_LATCHES)
    ) i_c_buffer (
        .clk_i(clk_i),
        .rst_ni(rst_ni),
        .clear_i(buffer_clear),
        .write_en_i(c_buf_write_en),
        .wdata_i(dp_data_out),
        .read_row_addr_i(c_read_row_addr),
        .rdata_c_o(c_rdata)
    );

    // One HWPE completion/event only after all tile results have been stored.
    always_comb begin
        evt_o = '0;
        evt_o[0][0] = tile_ctrl_done;
    end

    initial begin : p_check_top_parameters
        if (NUM_ROWS == 0 || NUM_MACS == 0)
            $error("The compute tile dimensions must be non-zero");
        if ((MATRIX_ROWS < NUM_ROWS) || ((MATRIX_ROWS % NUM_ROWS) != 0))
            $error("MATRIX_ROWS must be a positive multiple of NUM_ROWS");
        if ((MATRIX_COLS < NUM_MACS) || ((MATRIX_COLS % NUM_MACS) != 0))
            $error("MATRIX_COLS must be a positive multiple of NUM_MACS");
        if (NUM_B_ROWS == 0)
            $error("The B K dimension must be non-zero");
        if (TOTAL_PTRS != MATRIX_ROWS + 1)
            $error("TOTAL_PTRS must equal MATRIX_ROWS + 1");
        if (TOTAL_NNZ < MATRIX_ROWS * NUM_B_ROWS)
            $error("TOTAL_NNZ must be large enough for the selected dense CSR capacity");
        if (TOTAL_NNZ > ((1 << ROW_PTR_WIDTH) - 1))
            $error("ROW_PTR_WIDTH cannot represent the maximum NNZ capacity");
        if (NUM_B_ROWS > (1 << DATA_WIDTH))
            $error("col_id DATA_WIDTH cannot represent all B row indices");
    end
endmodule
