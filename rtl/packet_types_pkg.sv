`timescale 1ns/1ps
package packet_types_pkg;
    // Local Packet ABI proposal; these are NOT external HLS command numbers.
    localparam int MAX_FRAME_BYTES = 384;
    localparam int FRAME_BITS = MAX_FRAME_BYTES * 8;
    localparam int HEADER_BYTES = 128;
    localparam int STATE_BYTES = 172;
    localparam logic [31:0] PACKET_MAGIC = 32'h32544b50; // wire "PKT2"
    localparam logic [7:0] SRC_IMU=1, SRC_GNSS=2, SRC_MAG=3, SRC_BARO=4;
    localparam logic [7:0] OP_PREDICT=1, OP_GNSS=2, OP_MAG=3, OP_BARO=4,
                           OP_INIT=16, OP_QUERY=17;
    localparam logic [7:0] OUT_DONE_ONLY=0, OUT_COMMIT=1, OUT_REJECT=2,
                           OUT_CONTROL=3, OUT_EXPORT_ERROR=4, OUT_ABORT=5;
    localparam logic [7:0] OBS_IMU=8'h11, OBS_GNSS=8'h12,
                           OBS_MAG=8'h13, OBS_BARO=8'h14;
    localparam logic [7:0] APP_IMU=8'h81, APP_GNSS=8'h82,
                           APP_MAG=8'h83, APP_BARO=8'h84;

    typedef struct packed {
        logic [31:0] work_id, epoch, sample_seq;
        logic [63:0] sample_ticks, accepted_ticks;
        logic [7:0] source, operation, observation_schema, observation_length;
        logic observation_valid, test_mode;
        logic [343:0] observation_bits; // byte 0 is bits[7:0]; max GNSS=43B
    } packet_descriptor_t;

    typedef struct packed {
        logic [31:0] work_id, epoch, sample_seq;
        logic [63:0] sample_ticks;
        logic [7:0] source, operation, outcome;
        logic state_valid, covariance_valid, snapshot_coherent;
        logic used_imu_valid, dt_valid, applied_valid;
        logic [31:0] state_seq, covariance_seq, snapshot_seq;
        logic [63:0] state_ticks, covariance_ticks;
        logic [31:0] used_imu_seq, used_imu_epoch;
        logic [63:0] used_imu_ticks;
        logic [31:0] actual_dt_bits; // IEEE754 seconds; no arithmetic here
        logic [7:0] applied_schema, applied_length;
        logic [287:0] applied_bits; // actual core-applied input, max 36B
        logic [703:0] nominal_bits;
        logic [671:0] covariance_diagonal_bits;
    } packet_result_t;

    typedef struct packed {
        logic [31:0] accept_events, busy_accepts, bad_descriptors;
        logic [31:0] mismatched_results, bad_results, ignored_done;
        logic [31:0] rejected_results, control_results, aborted_results;
        logic [31:0] successful_results, export_errors, frame_attempts;
    } packet_match_stats_t;

    function automatic logic normal_operation(input logic [7:0] source, op);
        case (source)
            SRC_IMU:  return op == OP_PREDICT;
            SRC_GNSS: return op == OP_GNSS;
            SRC_MAG:  return op == OP_MAG;
            SRC_BARO: return op == OP_BARO;
            default: return 0;
        endcase
    endfunction

    function automatic logic [7:0] observation_length(input logic [7:0] source);
        case(source)
            SRC_IMU: return 24; SRC_GNSS: return 43;
            SRC_MAG: return 12; SRC_BARO: return 8;
            default: return 0;
        endcase
    endfunction

    function automatic logic [7:0] applied_length(input logic [7:0] source);
        case(source)
            SRC_IMU: return 24; SRC_GNSS: return 36;
            SRC_MAG: return 12; SRC_BARO: return 4;
            default: return 0;
        endcase
    endfunction

    function automatic logic descriptor_valid(input packet_descriptor_t d);
        if (normal_operation(d.source,d.operation))
            return d.observation_valid &&
                   d.observation_schema == (8'h10+d.source) &&
                   d.observation_length == observation_length(d.source);
        return d.source == 0 && (d.operation == OP_INIT || d.operation == OP_QUERY)
               && !d.observation_valid && d.observation_length == 0 &&
               d.observation_schema == 0;
    endfunction

    function automatic logic result_matches(input packet_descriptor_t d,
                                            input packet_result_t r);
        return d.work_id == r.work_id && d.epoch == r.epoch &&
               d.source == r.source && d.operation == r.operation &&
               d.sample_seq == r.sample_seq && d.sample_ticks == r.sample_ticks;
    endfunction

    function automatic logic snapshot_valid(input packet_descriptor_t d,
                                            input packet_result_t r);
        logic dt_ok, applied_ok, imu_ok;
        dt_ok = (!r.dt_valid || (!r.actual_dt_bits[31] &&
                    r.actual_dt_bits[30:23] != 8'hff)) &&
                (d.source != SRC_IMU ||
                    (r.dt_valid && r.actual_dt_bits[30:0] != 0));
        applied_ok = r.applied_valid ?
            (r.applied_schema == (8'h80+d.source) &&
             r.applied_length == applied_length(d.source)) :
            (r.applied_schema == 0 && r.applied_length == 0);
        imu_ok = r.used_imu_valid && r.used_imu_epoch == d.epoch &&
            (d.source != SRC_IMU ||
                (r.used_imu_seq == d.sample_seq && r.used_imu_ticks == d.sample_ticks));
        return r.state_valid && r.covariance_valid && r.snapshot_coherent &&
               dt_ok && applied_ok && imu_ok;
    endfunction
endpackage
