`timescale 1ns/1ps
// Local UART probe ABI, not an external EKF port definition or Packet IP ABI.
// Pulse inputs are observed without backpressure. Only the UART credit drains
// this bounded queue; overload drops observations, never sensor/EKF work.
module debug_uart_observation_tap #(
    parameter integer FIFO_DEPTH=4, NATIVE_INPUT=0, IP_ONLY=0
)(
    input wire aclk, aresetn,
    input wire [63:0] time_ticks,
    input wire test_mode, ip_trace_enable, accept_trace_enable, extra_trace_enable,
    input wire ip_sample,
    input wire [7:0] ip_source,
    input wire [31:0] ip_seq, ip_epoch,
    input wire [63:0] ip_ticks,
    input wire ip_valid, ip_record_mode,
    input wire [1023:0] ip_bits,
    input wire ekf_accept,
    input wire [7:0] accept_source,
    input wire [31:0] sensor_seq, accept_epoch,
    input wire [63:0] sensor_ticks,
    input wire [(NATIVE_INPUT ? 512 : 320)-1:0] sensor_bits,
    input wire accept_sample_valid,
    // UART-local semantic event. TOP maps actual external status once confirmed.
    input wire time_rebased, rebase_trace_enable, rebase_trigger_valid,
    input wire [7:0] rebase_source,
    input wire [31:0] rebase_seq, rebase_epoch, rebase_state_seq,
    input wire [63:0] rebase_ticks, rebase_state_ticks, rebase_cov_ticks,
    input wire [31:0] rebase_imu_seq, rebase_imu_epoch,
    input wire [63:0] rebase_imu_ticks,
    input wire rebase_imu_valid,
    // Existing opaque aux producers, including the legacy NAV1 STM tap.
    input wire extra_valid,
    input wire [7:0] extra_type, extra_source, extra_flags,
    input wire [15:0] extra_length,
    input wire [31:0] extra_seq,
    input wire [63:0] extra_sensor_ticks, extra_observe_ticks,
    input wire [2047:0] extra_payload,
    input wire aux_ready,
    output wire aux_valid,
    output wire [7:0] aux_type, aux_source, aux_flags,
    output wire [15:0] aux_length,
    // Internal observer credit lookahead; no external UART wrapper port changes.
    output wire [9:0] head_wire_cost, head_status_cost,
    output wire [31:0] aux_seq,
    output wire [63:0] aux_sensor_ticks, aux_observe_ticks,
    output wire [2047:0] aux_payload,
    output wire pending,
    output logic [$clog2(FIFO_DEPTH+1)-1:0] fifo_level,
    output logic [31:0] ip_events, accept_events, extra_events,
    output logic [31:0] ip_drops, accept_drops, extra_drops,
    output logic [31:0] ip_skipped, accept_skipped, extra_skipped,
    output logic [31:0] bad_ip_source, bad_accept_source, bad_extra,
    output logic [31:0] forwarded,
    output logic [31:0] rebase_events, rebase_drops, rebase_skipped, bad_rebase
);
    import debug_uart_pkg::*;
    localparam integer PW=$clog2(FIFO_DEPTH);
    // No blanket RAM/FF override: shallow, up-to-three-write probe queue.
    // Actual inference/resource/timing is a later user synthesis check.
    typedef struct packed {
        logic [7:0] kind, source, flags;
        logic [15:0] length;
        logic [31:0] seq;
        logic [63:0] sample_ticks, observe_ticks;
        logic [2047:0] payload;
    } record_t;
    record_t records[0:FIFO_DEPTH-1];
    record_t head_record;
    // IP_ONLY is an internal binding for the EKF observer's tied-low B/extra/rebase
    // inputs. The default generic mode retains all original multi-source behavior.
    record_t ip_record, accept_record, extra_record, rebase_record;
    logic [PW-1:0] rd, wr;
    wire pop=aresetn && aux_ready && fifo_level!=0;
    assign aux_valid=pop; // one accepted aux pulse, no repeated UART attempts
    assign pending=aresetn && fifo_level!=0;
    assign aux_type=head_record.kind;
    assign aux_source=head_record.source;
    assign aux_flags=head_record.flags;
    assign aux_length=head_record.length;
    assign aux_seq=head_record.seq;
    assign aux_sensor_ticks=head_record.sample_ticks;
    assign aux_observe_ticks=head_record.observe_ticks;
    assign aux_payload=head_record.payload;

    function automatic integer native_bytes(input logic [7:0] source);
        case(source)
            SOURCE_IMU:return 24; SOURCE_GNSS:return 43;
            SOURCE_MAG:return 12; SOURCE_BARO:return 8;
            default:return 0;
        endcase
    endfunction
    function automatic integer accepted_bytes(input logic [7:0] source);
        case(source)
            SOURCE_IMU:return 24; SOURCE_GNSS:return 40;
            SOURCE_MAG:return 12; SOURCE_BARO:return 4;
            default:return 0;
        endcase
    endfunction
    function automatic logic [PW-1:0] next_ptr(input logic [PW-1:0] p);
        return p==FIFO_DEPTH-1 ? 0 : p+1'b1;
    endfunction
    function automatic record_t observation(
        input logic accepted, input logic [7:0] source,
        input logic [31:0] seq, epoch, input logic [63:0] ticks,
        input logic valid_sample, full_record, input logic [1023:0] data_bits
    );
        record_t r;
        integer n;
        r='0;
        n=accepted ? (NATIVE_INPUT ? native_sensor_bytes(source) : accepted_bytes(source)) :
            full_record ? (source==SOURCE_GNSS ? 128 : 64) : native_bytes(source);
        r.kind=accepted ? TYPE_EKF_INPUT : TYPE_SENSOR_OUTPUT;
        r.source=source; r.flags={6'b0,test_mode,1'b1};
        r.length=16'(20+n); r.seq=seq;
        r.sample_ticks=ticks; r.observe_ticks=time_ticks;
        r.payload[0+:32]=32'h3153424f; // little endian "OBS1"
        r.payload[4*8+:8]=1;
        r.payload[5*8+:8]=accepted ? 2 : 1;
        r.payload[6*8+:8]=(accepted ? (NATIVE_INPUT ? 8'h90 : 8'h80) : full_record ? 8'h30 : 8'h10)+source;
        r.payload[7*8+:8]={6'b0,(accepted && !NATIVE_INPUT && source==SOURCE_IMU),valid_sample};
        r.payload[8*8+:32]=epoch;
        r.payload[12*8+:16]=16'(n);
        // Offset14 reserved. IMU dt is operation metadata, not an IP sample.
        if(accepted && !NATIVE_INPUT && source==SOURCE_IMU)
            r.payload[16*8+:32]=data_bits[192+:32];
        for(int b=0;b<128;b++)
            if(b<n) r.payload[(20+b)*8+:8]=data_bits[b*8+:8];
        return r;
    endfunction
    always_comb begin
        ip_record=observation(0,ip_source,ip_seq,ip_epoch,ip_ticks,ip_valid,ip_record_mode,ip_bits);
        accept_record=observation(1,accept_source,sensor_seq,accept_epoch,
                                  sensor_ticks,NATIVE_INPUT ? accept_sample_valid : 1'b1,1'b0,
                                  {{(1024-(NATIVE_INPUT ? 512 : 320)){1'b0}},sensor_bits});
        rebase_record='0;
        rebase_record.kind=TYPE_TIME_REBASE; rebase_record.source=rebase_source;
        rebase_record.flags={6'b0,test_mode,1'b1}; rebase_record.length=52;
        rebase_record.seq=rebase_seq; rebase_record.sample_ticks=rebase_ticks;
        rebase_record.observe_ticks=time_ticks;
        rebase_record.payload[0+:32]=32'h31425254; // "TRB1"
        rebase_record.payload[32+:8]=1;
        rebase_record.payload[40+:8]={7'b0,rebase_trigger_valid};
        rebase_record.payload[64+:32]=rebase_epoch;
        rebase_record.payload[96+:32]=rebase_state_seq;
        rebase_record.payload[128+:64]=rebase_state_ticks;
        rebase_record.payload[192+:64]=rebase_cov_ticks;
        rebase_record.payload[256+:32]=rebase_imu_epoch;
        rebase_record.payload[288+:32]=rebase_imu_seq;
        rebase_record.payload[320+:64]=rebase_imu_ticks;
        rebase_record.payload[384+:8]={7'b0,rebase_imu_valid};
        extra_record='0;
        extra_record.kind=extra_type; extra_record.source=extra_source;
        extra_record.flags=extra_flags; extra_record.length=extra_length;
        extra_record.seq=extra_seq; extra_record.sample_ticks=extra_sensor_ticks;
        extra_record.observe_ticks=extra_observe_ticks; extra_record.payload=extra_payload;
    end
    initial if(FIFO_DEPTH<2 || FIFO_DEPTH>32) $fatal(1,"trace FIFO_DEPTH must be 2..32");
    generate if(IP_ONLY!=0)begin: ip_single_write
        (* ram_style="distributed" *) record_t ip_records[0:FIFO_DEPTH-1];
        wire ip_push=aresetn && ip_sample && source_valid(ip_source) &&
            ip_trace_enable && (fifo_level<FIFO_DEPTH || pop);
        assign head_record=ip_records[rd];
        logic [9:0] current_wire_cost,current_status_cost;
        assign head_wire_cost=current_wire_cost;
        assign head_status_cost=current_status_cost;
        // Prepare the next head's cost at the same edge as pointer advancement.
        // An empty->push or single-entry pop+push bypasses the RAM write.
        always_ff @(posedge aclk)begin
            if(!aresetn)begin current_wire_cost<=0;current_status_cost<=0;end
            else if(ip_push && (fifo_level==0 || (pop && fifo_level==1)))begin
                current_wire_cost<=10'd36+10'(ip_record.length);
                current_status_cost<=10'd320+10'(ip_record.length);
            end else if(pop && fifo_level>1)begin
                current_wire_cost<=10'd36+10'(ip_records[next_ptr(rd)].length);
                current_status_cost<=10'd320+10'(ip_records[next_ptr(rd)].length);
            end else if(pop)begin current_wire_cost<=0;current_status_cost<=0;end
        end
        always_ff @(posedge aclk)begin
            if(ip_push)ip_records[wr]<=ip_record;
        end
        always_ff @(posedge aclk)begin
            if(!aresetn)begin

            rd<=0; wr<=0; fifo_level<=0;
            ip_events<=0; accept_events<=0; extra_events<=0;
            ip_drops<=0; accept_drops<=0; extra_drops<=0;
            ip_skipped<=0; accept_skipped<=0; extra_skipped<=0;
            bad_ip_source<=0; bad_accept_source<=0; bad_extra<=0; forwarded<=0;
            rebase_events<=0;rebase_drops<=0;rebase_skipped<=0;bad_rebase<=0;
            end else begin
                if(ip_sample)begin
                    ip_events<=ip_events+1'b1;
                    if(!source_valid(ip_source))bad_ip_source<=bad_ip_source+1'b1;
                    else if(!ip_trace_enable)ip_skipped<=ip_skipped+1'b1;
                    else if(fifo_level==FIFO_DEPTH && !pop)ip_drops<=ip_drops+1'b1;
                end
                if(ip_push)wr<=next_ptr(wr);
                if(pop)begin rd<=next_ptr(rd);forwarded<=forwarded+1'b1;end
                case({ip_push,pop})
                    2'b10:fifo_level<=fifo_level+1'b1;
                    2'b01:fifo_level<=fifo_level-1'b1;
                    default: ;
                endcase
            end
        end
    end else begin: generic_multi_source
        assign head_record=records[rd];
        assign head_wire_cost=10'd36+10'(head_record.length);
        assign head_status_cost=10'd320+10'(head_record.length);
    always_ff @(posedge aclk) begin : capture
        integer free_slots, added;
        logic [PW-1:0] cursor;
        if(!aresetn) begin
            rd<=0; wr<=0; fifo_level<=0;
            ip_events<=0; accept_events<=0; extra_events<=0;
            ip_drops<=0; accept_drops<=0; extra_drops<=0;
            ip_skipped<=0; accept_skipped<=0; extra_skipped<=0;
            bad_ip_source<=0; bad_accept_source<=0; bad_extra<=0; forwarded<=0;
            rebase_events<=0;rebase_drops<=0;rebase_skipped<=0;bad_rebase<=0;
        end else begin
            free_slots=FIFO_DEPTH-int'(fifo_level)+(pop ? 1 : 0);
            added=0; cursor=wr;
            // Admission: B, A, time-rebase notice, then opaque extra.
            if(ekf_accept) begin
                accept_events<=accept_events+1'b1;
                if(!source_valid(accept_source)) bad_accept_source<=bad_accept_source+1'b1;
                else if(!accept_trace_enable) accept_skipped<=accept_skipped+1'b1;
                else if(free_slots==0) accept_drops<=accept_drops+1'b1;
                else begin
                    records[cursor]<=accept_record;
                    cursor=next_ptr(cursor); free_slots--; added++;
                end
            end
            if(ip_sample) begin
                ip_events<=ip_events+1'b1;
                if(!source_valid(ip_source)) bad_ip_source<=bad_ip_source+1'b1;
                else if(!ip_trace_enable) ip_skipped<=ip_skipped+1'b1;
                else if(free_slots==0) ip_drops<=ip_drops+1'b1;
                else begin
                    records[cursor]<=ip_record;
                    cursor=next_ptr(cursor); free_slots--; added++;
                end
            end
            if(NATIVE_INPUT && time_rebased) begin
                rebase_events<=rebase_events+1'b1;
                if(rebase_source!=SOURCE_IMU) bad_rebase<=bad_rebase+1'b1;
                else if(!rebase_trace_enable) rebase_skipped<=rebase_skipped+1'b1;
                else if(free_slots==0) rebase_drops<=rebase_drops+1'b1;
                else begin
                    records[cursor]<=rebase_record;
                    cursor=next_ptr(cursor); free_slots--; added++;
                end
            end
            if(extra_valid) begin
                extra_events<=extra_events+1'b1;
                if(!aux_type_valid(extra_type) || extra_length>MAX_PAYLOAD_BYTES)
                    bad_extra<=bad_extra+1'b1;
                else if(!extra_trace_enable) extra_skipped<=extra_skipped+1'b1;
                else if(free_slots==0) extra_drops<=extra_drops+1'b1;
                else begin
                    records[cursor]<=extra_record;
                    cursor=next_ptr(cursor); free_slots--; added++;
                end
            end
            wr<=cursor;
            fifo_level<=$clog2(FIFO_DEPTH+1)'(int'(fifo_level)+added-(pop ? 1 : 0));
            if(pop) begin rd<=next_ptr(rd); forwarded<=forwarded+1'b1; end
        end
    end
    end endgenerate

endmodule
