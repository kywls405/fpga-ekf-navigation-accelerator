`timescale 1ns/1ps
package packet_ekf_engine_pkg;
    import packet_types_pkg::*;
    // c11_b27bb526 interface/ports.json order. Preserve inactive groups too;
    // valid_groups, not their old contents, identifies this call's outputs.
    typedef struct packed {
        logic [703:0] state_bits;
        logic [671:0] pdiag_bits;
        logic [95:0] state_stamp;
        logic [545:0] result;
        logic [320:0] imu_scaled;
        logic [472:0] gps_raw;
        logic [224:0] baro_log;
        logic [128:0] imu_tag, mag_tag;
        logic [537:0] gps_reference;
        logic [193:0] baro_reference;
        logic [257:0] info;
    } ekf_engine_raw_t;
    typedef struct packed {
        packet_descriptor_t descriptor;
        logic init_record;
        logic [31:0] command;
        // Enable only where the request has a defined source/tag echo.
        // Mandatory for a sensor RUN result to qualify as a commit below.
        logic check_echo;
    } ekf_engine_context_t;
    typedef struct packed {
        ekf_engine_context_t request;
        logic [11:0] valid_groups;
        logic [31:0] faults; // Local diagnostics, NOT EKF_ENGINE result.flags.
        ekf_engine_raw_t raw;
    } ekf_engine_snapshot_t;
    localparam logic [11:0] EKF_ENGINE_RUN_GROUPS=12'h07f, EKF_ENGINE_INIT_GROUPS=12'hf87;
    localparam logic [31:0] F_MODE=1, F_COMMAND=2, F_START=4,
        F_DESCRIPTOR=8, F_COMMAND_RANGE=16, F_TAG=32, F_SOURCE=64,
        F_DONE_BEFORE_READY=128, F_ECHO_DISABLED=256,
        F_INIT_PROVENANCE=2048;
    function automatic logic sensor_command(input logic [31:0] command);
        return command >= 1 && command <= 4;
    endfunction
    function automatic logic [31:0] command_source(input logic [31:0] command);
        case(command)
            1:return 1; 2:return 2; 3:return 4; 4:return 3;
            default:return 0;
        endcase
    endfunction
    function automatic logic [7:0] command_operation(input logic [31:0] command);
        case(command)
            1:return OP_PREDICT; 2:return OP_GNSS;
            3:return OP_BARO; 4:return OP_MAG;
            default:return 0;
        endcase
    endfunction
    function automatic logic [128:0] descriptor_tag(input packet_descriptor_t d);
        return {d.observation_valid,d.epoch,d.sample_seq,d.sample_ticks};
    endfunction
    function automatic logic init_final_result(input ekf_engine_context_t c,input ekf_engine_raw_t r);
        return c.init_record && r.info[31:0]==1 && r.info[224:193]==5 && r.info[257];
    endfunction
    // Final INIT describes the last accepted IMU, not the current GNSS request.
    // GNSS request identity/native bytes are bound separately by gps_reference.
    function automatic logic [31:0] init_echo_faults(input ekf_engine_context_t c,input ekf_engine_raw_t r);
        logic [31:0] f;
        logic [128:0] tag;
        f=0;tag=descriptor_tag(c.descriptor);
        if(init_final_result(c,r))begin
            if(c.descriptor.source!=2 || c.descriptor.operation!=19 ||
                c.descriptor.observation_schema!=8'h12 || c.descriptor.observation_length!=43)f|=F_DESCRIPTOR;
            if(c.check_echo !== 1'b1)f|=F_ECHO_DISABLED;
            if(r.info[63:32]!=1)f|=F_SOURCE;
            if(r.info[192:64]!=r.imu_tag || !r.imu_tag[128] ||
                r.imu_tag[127:96]!=c.descriptor.epoch || r.gps_reference[129:1]!=tag)f|=F_TAG;
            if(!c.descriptor.observation_valid || !r.gps_reference[0] ||
                r.gps_reference[473:130]!=c.descriptor.observation_bits)f|=F_INIT_PROVENANCE;
        end else if(c.check_echo)begin
            if(r.info[192:64]!=tag)f|=F_TAG;
            if(r.info[63:32]!={24'b0,c.descriptor.source})f|=F_SOURCE;
        end
        return f;
    endfunction
    function automatic logic [31:0] context_faults(input ekf_engine_context_t c);
        logic [31:0] f;
        f=0;
        if (!c.init_record) begin
            if (c.command > 6) f |= F_COMMAND_RANGE;
            if (sensor_command(c.command)) begin
                if (c.descriptor.source != command_source(c.command) ||
                    c.descriptor.operation != command_operation(c.command)) f |= F_DESCRIPTOR;
                if (!c.check_echo) f |= F_ECHO_DISABLED;
            end
        end
        return f;
    endfunction
endpackage
