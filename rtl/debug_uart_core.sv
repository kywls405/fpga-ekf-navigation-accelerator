`timescale 1ns / 1ps
// Passive taps only. No debug ready signal is connected to the EKF producer.
module debug_uart_core #(
    parameter integer CLK_HZ=100000000, BAUD=2000000,
    parameter integer FIFO_DEPTH=16, INPUT_HISTORY_DEPTH=32, NATIVE_INPUT=0
)(
    input wire aclk, aresetn, enable,
    input wire [63:0] time_ticks,
    input wire ekf_accept,
    input wire [7:0] accept_source,
    input wire [31:0] sensor_seq,
    input wire [63:0] sensor_ticks,
    input wire [(NATIVE_INPUT ? 512 : 320)-1:0] sensor_bits,
    input wire [31:0] sensor_epoch, used_sensor_epoch,
    input wire sensor_valid, time_rebased, commit_dt_valid,
    input wire [31:0] commit_dt_bits,
    input wire state_commit, state_valid, test_mode,
    input wire [7:0] update_source,
    input wire [31:0] used_sensor_seq, state_seq,
    input wire [63:0] used_sensor_ticks, state_ticks,
    input wire [703:0] nominal_bits,
    input wire ekf_reject,
    input wire [7:0] reject_source,
    input wire aux_valid,
    input wire [7:0] aux_type, aux_source, aux_flags,
    input wire [15:0] aux_length,
    input wire [31:0] aux_seq,
    input wire [63:0] aux_sensor_ticks, aux_observe_ticks,
    input wire [2047:0] aux_payload,
    output wire uart_tx, pending, busy, aux_ready,
    output logic tx_start, tx_done,
    output wire [2335:0] tx_snapshot,
    output wire [8:0] tx_length,
    output logic [127:0] accepted_counts, used_counts, rejected_counts,
    output logic [31:0] packet_attempt_count, sent_count, fifo_drop_count,
    output logic [31:0] disabled_count, unmatched_count, bad_source_count,
    output logic [31:0] invalid_state_count, invalid_aux_count, aux_collision_count, commit_conflict_count,
    output logic [$clog2(FIFO_DEPTH+1)-1:0] fifo_level
);
    import debug_uart_pkg::*;
    // FIFO_DEPTH waiting frames plus the existing current-frame slot.
    localparam integer STORAGE_DEPTH=FIFO_DEPTH+1;
    localparam integer QW=$clog2(STORAGE_DEPTH), HW=$clog2(INPUT_HISTORY_DEPTH);
    localparam integer DATA_BITS=NATIVE_INPUT ? 512 : 320;
    wire numeric_commit=state_commit && !(NATIVE_INPUT && time_rebased);
    typedef enum logic [2:0] {IDLE, CRC, LAUNCH, WAIT_BYTE} phase_t;
    phase_t phase;
    logic [7:0] h_source[0:INPUT_HISTORY_DEPTH-1];
    logic [31:0] h_seq[0:INPUT_HISTORY_DEPTH-1];
    logic [63:0] h_ticks[0:INPUT_HISTORY_DEPTH-1],h_use_ticks[0:INPUT_HISTORY_DEPTH-1];
    logic [DATA_BITS-1:0] h_data[0:INPUT_HISTORY_DEPTH-1];
    logic [31:0] h_epoch[0:INPUT_HISTORY_DEPTH-1];
    logic h_sample_valid[0:INPUT_HISTORY_DEPTH-1];
    logic [INPUT_HISTORY_DEPTH-1:0] h_valid;
    logic [HW-1:0] h_wr;
    logic matched;
    logic [DATA_BITS-1:0] matched_data;
    logic matched_sample_valid;
    logic [63:0] matched_use_ticks;
    (* ram_style="block" *) logic [2335:0] queue[0:STORAGE_DEPTH-1];
    logic [8:0] q_length[0:STORAGE_DEPTH-1];
    logic [QW-1:0] q_rd,q_wr;
    logic frame_valid,crc_valid;
    logic [31:0] frame_crc;
    logic [2335:0] candidate,frame;
    // Clock-enabled SDP read output. RAM and this held output have no reset;
    // the existing frame_valid/CRC view supplies the public reset behavior.
    logic [2335:0] frame_raw;
    logic [8:0] candidate_length,frame_length,crc_index,byte_index;
    logic [31:0] crc_state;
    // CRC preparation and serial transmission never read the frame concurrently.
    logic [31:0] crc_lanes;
    wire [8:0] frame_read_index=phase==CRC ? crc_index : byte_index;
    // Read the RAM once, then overlay just the selected CRC byte. The public
    // snapshot still has its complete original view. Unknown/out-of-range
    // selects retain vector-part-select semantics, including a zero reset view.
    function automatic logic [7:0] serial_frame_byte(
        input logic [2335:0] raw,input logic valid_frame,valid_crc,
        input logic [8:0] size,index_,input logic [31:0] lanes);
        localparam logic [291:0] ZERO_BYTES='0;
        logic [7:0] result_;
        result_=valid_frame ? raw[index_*8+:8] : {8{ZERO_BYTES[index_]}};
        if(index_<9'd292 && valid_frame && valid_crc &&
           index_+9'd4>=size && index_<size)
            result_=lanes[index_[1:0]*8+:8];
        return result_;
    endfunction
    wire [7:0] frame_byte=serial_frame_byte(frame_raw,frame_valid,crc_valid,
        frame_length,frame_read_index,crc_lanes);
    wire [31:0] crc_next=crc_byte(crc_state,frame_byte);
    wire [31:0] crc_word=frame_crc;
    wire accept_ok=source_valid(accept_source);
    wire update_ok=source_valid(update_source);
    wire main_candidate=numeric_commit && state_valid && update_ok && matched;
    wire aux_candidate=aux_valid && aux_type_valid(aux_type) && aux_length<=MAX_PAYLOAD_BYTES;
    wire candidate_valid=main_candidate || aux_candidate;
    wire pop=phase==IDLE && enable && fifo_level!=0;
    wire enqueue=enable && candidate_valid && (fifo_level<FIFO_DEPTH || pop);
    // Observation-only credit. Never connects to sensor/EKF ready or commands.
    // Legacy pulse producers retain their existing collision/drop semantics.
    assign aux_ready=aresetn && enable && !main_candidate && (fifo_level<FIFO_DEPTH || pop);
    wire byte_start=phase==LAUNCH;
    wire byte_busy,byte_done;
    debug_uart_tx_8n1 #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) u_tx(
        .aclk(aclk),.aresetn(aresetn),.start(byte_start),
        .data(frame_byte),.tx(uart_tx),.busy(byte_busy),.done(byte_done));
    assign pending=aresetn && (phase!=IDLE || fifo_level!=0);
    assign busy=aresetn && phase!=IDLE;
    assign tx_snapshot=frame;
    assign tx_length=frame_length;
    initial begin
        if(NATIVE_INPUT!=0 && NATIVE_INPUT!=1) $fatal(1,"NATIVE_INPUT must be 0 or 1");
        if(FIFO_DEPTH<2 || FIFO_DEPTH>256) $fatal(1,"FIFO_DEPTH must be 2..256");
        if(INPUT_HISTORY_DEPTH<2 || INPUT_HISTORY_DEPTH>256) $fatal(1,"INPUT_HISTORY_DEPTH must be 2..256");
    end
    // One shared byte rotation, instead of a separate four-way CRC data mux
    // on every byte of the 2336-bit frame register.
    always_comb begin: crc_byte_lanes
        crc_lanes=crc_word;
        case(frame_length[1:0])
            2'd1:crc_lanes={crc_word[23:0],crc_word[31:24]};
            2'd2:crc_lanes={crc_word[15:0],crc_word[31:16]};
            2'd3:crc_lanes={crc_word[7:0],crc_word[31:8]};
            default: ;
        endcase
    end
    // The held SDP output changes at the same pop edge as frame_length and
    // frame_valid. FIFO_DEPTH waiting credits plus current1 are unchanged.
    // The spare ring slot keeps write/read addresses distinct on full+pop.
    always_comb begin: current_frame_view
        frame=frame_valid ? frame_raw : '0;
        if(frame_valid && crc_valid)begin
            for(int b=0;b<292;b++)begin
                case(frame_length)
                    9'($unsigned(b+4)),9'($unsigned(b+3)),
                    9'($unsigned(b+2)),9'($unsigned(b+1)):
                        frame[b*8+:8]=crc_lanes[(b%4)*8+:8];
                    default: ;
                endcase
            end
        end
    end
    always_comb begin
        matched=0;matched_data=0;matched_use_ticks=0;matched_sample_valid=0;
        for(int i=0;i<INPUT_HISTORY_DEPTH;i++) begin
            if(h_valid[i] && h_source[i]==update_source && h_seq[i]==used_sensor_seq && h_ticks[i]==used_sensor_ticks &&
               (!NATIVE_INPUT || h_epoch[i]==used_sensor_epoch)) begin
                matched=1;matched_data=h_data[i];matched_use_ticks=h_use_ticks[i];
                matched_sample_valid=h_sample_valid[i];
            end
        end
        // Includes zero-latency result producers without reading a newer sample.
        if(ekf_accept && accept_ok && accept_source==update_source && sensor_seq==used_sensor_seq && sensor_ticks==used_sensor_ticks &&
           (!NATIVE_INPUT || sensor_epoch==used_sensor_epoch)) begin
            matched=1;matched_data=sensor_bits;matched_use_ticks=time_ticks;
            matched_sample_valid=NATIVE_INPUT ? sensor_valid : 1'b1;
        end
        candidate=0;candidate_length=0;
        candidate[0+:16]=16'h5aa5;
        candidate[2*8+:8]=1;
        candidate[8*8+:32]=packet_attempt_count+1'b1;
        if(main_candidate) begin
            candidate[3*8+:8]=update_source==SOURCE_IMU ? TYPE_PREDICT : TYPE_UPDATE;
            candidate[4*8+:8]=update_source;
            candidate[5*8+:8]={6'b0,test_mode,1'b1};
            candidate[6*8+:16]=16'(NATIVE_INPUT ? 116+native_sensor_bytes(update_source) : 104+sensor_bytes(update_source));
            candidate[12*8+:32]=used_sensor_seq;
            candidate[16*8+:64]=used_sensor_ticks;
            candidate[24*8+:64]=matched_use_ticks;
            candidate[32*8+:32]=used_counts[(update_source-1)*32+:32]+1'b1;
            candidate[36*8+:32]=state_seq;
            candidate[40*8+:64]=state_ticks;
            if(NATIVE_INPUT) begin
                candidate[2*8+:8]=2; // new main version; old v1 is never reinterpreted
                candidate[48*8+:32]=used_sensor_epoch;
                candidate[52*8+:8]=8'h90+update_source;
                candidate[53*8+:8]={6'b0,(commit_dt_valid && update_source==SOURCE_IMU),matched_sample_valid};
                candidate[54*8+:16]=16'(native_sensor_bytes(update_source));
                if(commit_dt_valid && update_source==SOURCE_IMU) candidate[56*8+:32]=commit_dt_bits;
                for(int b=0;b<64;b++)
                    if(b<native_sensor_bytes(update_source)) candidate[(60+b)*8+:8]=matched_data[b*8+:8];
                case(update_source)
                    SOURCE_IMU:candidate[84*8+:704]=nominal_bits;
                    SOURCE_GNSS:candidate[103*8+:704]=nominal_bits;
                    SOURCE_MAG:candidate[72*8+:704]=nominal_bits;
                    SOURCE_BARO:candidate[68*8+:704]=nominal_bits;
                    default: ;
                endcase
                candidate_length=9'(152+native_sensor_bytes(update_source));
            end else begin
                for(int b=0;b<40;b++)
                    if(b<sensor_bytes(update_source)) candidate[(48+b)*8+:8]=matched_data[b*8+:8];
                case(update_source)
                    SOURCE_IMU:candidate[76*8+:704]=nominal_bits;
                    SOURCE_GNSS:candidate[88*8+:704]=nominal_bits;
                    SOURCE_MAG:candidate[60*8+:704]=nominal_bits;
                    SOURCE_BARO:candidate[52*8+:704]=nominal_bits;
                    default: ;
                endcase
                candidate_length=9'(140+sensor_bytes(update_source));
            end
        end else begin
            // Data is sampled only on enqueue. An invalid AUX request still has
            // no enqueue/attempt credit; avoid gating all 2048 payload bits here.
            candidate[3*8+:8]=aux_type;candidate[4*8+:8]=aux_source;
            candidate[5*8+:8]=aux_flags;candidate[6*8+:16]=aux_length;
            candidate[12*8+:32]=aux_seq;
            candidate[16*8+:64]=aux_sensor_ticks;
            candidate[24*8+:64]=aux_observe_ticks;
            candidate[32*8+:2048]=aux_payload;
            candidate_length=9'(36+aux_length);
        end
    end
    // Single-clock simple-dual-port template: one enabled write and one
    // enabled synchronous read, without resetting RAM or the read output.
    // Keep the controller's procedural reset qualification (including X/Z
    // simulation semantics); no memory clear or extra pipeline stage is added.
    always_ff @(posedge aclk) begin: frame_ram_write
        if(!aresetn)begin end
        else if(enqueue)queue[q_wr]<=candidate;
    end
    always_ff @(posedge aclk) begin: frame_ram_read
        if(!aresetn)begin end
        else if(pop)frame_raw<=queue[q_rd];
    end

    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            h_valid<=0;h_wr<=0;q_rd<=0;q_wr<=0;fifo_level<=0;
            accepted_counts<=0;used_counts<=0;rejected_counts<=0;
            packet_attempt_count<=0;sent_count<=0;fifo_drop_count<=0;disabled_count<=0;
            unmatched_count<=0;bad_source_count<=0;invalid_state_count<=0;
            invalid_aux_count<=0;aux_collision_count<=0;
            commit_conflict_count<=0;
            phase<=IDLE;frame_length<=0;crc_state<='1;
            frame_valid<=0;crc_valid<=0;frame_crc<=0;
            crc_index<=0;byte_index<=0;tx_start<=0;tx_done<=0;
        end else begin
            tx_start<=0;tx_done<=0;
            if(ekf_accept && accept_ok) begin
                h_source[h_wr]<=accept_source;h_seq[h_wr]<=sensor_seq;
                h_ticks[h_wr]<=sensor_ticks;h_use_ticks[h_wr]<=time_ticks;h_data[h_wr]<=sensor_bits;
                h_epoch[h_wr]<=NATIVE_INPUT ? sensor_epoch : 0;
                h_sample_valid[h_wr]<=NATIVE_INPUT ? sensor_valid : 1'b1;
                h_valid[h_wr]<=1;h_wr<=h_wr==INPUT_HISTORY_DEPTH-1 ? 0 : h_wr+1'b1;
            end
            for(int s=0;s<4;s++) begin
                if(ekf_accept && accept_source==s+1) accepted_counts[s*32+:32]<=accepted_counts[s*32+:32]+1'b1;
                // Successful use is counted even when debug is disabled/full/unmatched.
                if(numeric_commit && state_valid && update_source==s+1) used_counts[s*32+:32]<=used_counts[s*32+:32]+1'b1;
                if(ekf_reject && reject_source==s+1) rejected_counts[s*32+:32]<=rejected_counts[s*32+:32]+1'b1;
            end
            bad_source_count<=bad_source_count+32'(ekf_accept && !accept_ok)+
                32'(numeric_commit && !update_ok)+32'(ekf_reject && !source_valid(reject_source));
            if(NATIVE_INPUT && state_commit && time_rebased) commit_conflict_count<=commit_conflict_count+1'b1;
            if(numeric_commit && update_ok && !state_valid) invalid_state_count<=invalid_state_count+1'b1;
            if(numeric_commit && state_valid && update_ok && !matched) unmatched_count<=unmatched_count+1'b1;
            if(aux_valid && !aux_candidate) invalid_aux_count<=invalid_aux_count+1'b1;
            packet_attempt_count<=packet_attempt_count+32'(main_candidate)+32'(aux_candidate);
            if(!enable) disabled_count<=disabled_count+32'(main_candidate)+32'(aux_candidate);
            if(enable && main_candidate && aux_candidate) aux_collision_count<=aux_collision_count+1'b1;
            if(enable && candidate_valid && !enqueue) fifo_drop_count<=fifo_drop_count+1'b1;
            if(enqueue) begin
                q_length[q_wr]<=candidate_length;
                q_wr<=q_wr==STORAGE_DEPTH-1 ? 0 : q_wr+1'b1;
            end
            if(pop) begin
                frame_length<=q_length[q_rd];
                frame_valid<=1;crc_valid<=0;
                q_rd<=q_rd==STORAGE_DEPTH-1 ? 0 : q_rd+1'b1;
            end
            case({enqueue,pop})
                2'b10: fifo_level<=fifo_level+1'b1;
                2'b01: fifo_level<=fifo_level-1'b1;
                default: ;
            endcase
            case(phase)
                IDLE: if(pop) begin phase<=CRC;crc_index<=2;crc_state<='1;end
                CRC: begin
                    crc_state<=crc_next;
                    if(crc_index==frame_length-5) begin
                        frame_crc<=~crc_next;crc_valid<=1;
                        byte_index<=0;tx_start<=1;phase<=LAUNCH;
                    end else crc_index<=crc_index+1'b1;
                end
                LAUNCH: phase<=WAIT_BYTE;
                WAIT_BYTE: if(byte_done) begin
                    if(byte_index==frame_length-1) begin
                        sent_count<=sent_count+1'b1;tx_done<=1;phase<=IDLE;
                    end else begin byte_index<=byte_index+1'b1;phase<=LAUNCH;end
                end
                default: phase<=IDLE;
            endcase
        end
    end
endmodule
