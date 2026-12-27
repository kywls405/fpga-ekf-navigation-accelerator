`timescale 1ns/1ps
// Byte stream parser: input byte pulses are never backpressured. Packet data
// becomes visible only after BOTH checksum bytes pass. Payload byte 0 is [7:0].
module max_m10s_ubx_rx #(
    parameter int MAX_PAYLOAD=512,
    parameter int MAX_WIRE_PAYLOAD=4096,
    parameter int GAP_CYCLES=10_000_000
)(
    input logic clk, resetn, abort_stream,
    input logic byte_valid,
    input logic [7:0] byte_data,
    input logic [63:0] time_ticks,
    output logic packet_valid,
    output logic [7:0] packet_class, packet_id,
    output logic [15:0] packet_len,
    output logic [MAX_PAYLOAD*8-1:0] packet_payload,
    output logic [63:0] packet_start_ticks,packet_done_ticks,
    output logic [31:0] checksum_errors,length_errors,gap_errors,
    output wire busy,
    output logic sat_valid,
    output logic [31:0] sat_itow,
    output logic [7:0] sat_list_mask,sat_track_mask,sat_used_mask,sat_num_svs,sat_used_svs
);
    typedef enum logic [3:0] {SYNC1,SYNC2,CLASS,ID,LEN0,LEN1,PAYLOAD,CKA,CKB} state_t;
    state_t state;
    logic [7:0] ca,cb,cls,mid,lenlo;
    logic [15:0] length;
    // A retained packet can contain at most MAX_WIRE_PAYLOAD bytes and index
    // stops at length-1. Keep the original 16-bit range for unbounded/negative
    // parameter values; public lengths and all counters/timestamps stay full.
    localparam int INDEX_BITS=(MAX_WIRE_PAYLOAD>0 && MAX_WIRE_PAYLOAD<=65536) ?
        (MAX_WIRE_PAYLOAD>1?$clog2(MAX_WIRE_PAYLOAD):1):16;
    localparam int GAP_BITS=GAP_CYCLES>1?$clog2(GAP_CYCLES):(GAP_CYCLES==1?1:32);
    logic [INDEX_BITS-1:0] index;
    logic ck_a_ok;
    logic [MAX_PAYLOAD*8-1:0] work_payload;
    logic [63:0] start_ticks;
    logic [GAP_BITS-1:0] gap;
    logic [3:0] sat_pos;
    logic [7:0] sat_gnss,work_num_svs,work_sat_version,work_list,work_track,work_used,work_used_count;
    assign busy=(state!=SYNC1);
    // The two full payload images are intentional: the published image must
    // remain unchanged while even a malformed next packet changes the work
    // image. All bytes, including the retained tail of short packets, matter.
    // Express capture as static byte enables instead of a variable update of
    // a MAX_PAYLOAD*8-bit vector. This exposes the shared address decode and
    // eight-bit write data without a wide read/modify/write selection network.
    // The all-byte publication below still happens on the original CKB edge.
    logic payload_write;
    always_comb begin
        payload_write=0;
        // Keep the original procedural priority, including X-valued aborts.
        if(abort_stream) payload_write=0;
        else if(byte_valid && state==PAYLOAD && index<MAX_PAYLOAD) payload_write=1;
    end
    for(genvar p=0;p<MAX_PAYLOAD;p++) begin : g_payload_byte
        always_ff @(posedge clk) begin
            if(!resetn) work_payload[p*8+:8]<=0;
            else if(payload_write && index==p) work_payload[p*8+:8]<=byte_data;
        end
    end
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=SYNC1;ca<=0;cb<=0;cls<=0;mid<=0;lenlo<=0;length<=0;index<=0;
            ck_a_ok<=0;packet_payload<=0;packet_class<=0;packet_id<=0;
            packet_len<=0;start_ticks<=0;packet_start_ticks<=0;packet_done_ticks<=0;
            packet_valid<=0;checksum_errors<=0;length_errors<=0;gap_errors<=0;gap<=0;
            sat_valid<=0;sat_itow<=0;sat_list_mask<=0;sat_track_mask<=0;sat_used_mask<=0;
            sat_num_svs<=0;sat_used_svs<=0;sat_pos<=0;sat_gnss<=0;work_num_svs<=0;
            work_sat_version<=0;work_list<=0;work_track<=0;work_used<=0;work_used_count<=0;
        end else begin
            packet_valid<=0;
            sat_valid<=0;
            if(abort_stream) begin state<=SYNC1;gap<=0; end
            else if(byte_valid) begin
                gap<=0;
                case(state)
                  SYNC1: if(byte_data==8'hb5) begin state<=SYNC2;start_ticks<=time_ticks;end
                  SYNC2: if(byte_data==8'h62) begin state<=CLASS;ca<=0;cb<=0;end
                         else if(byte_data==8'hb5) start_ticks<=time_ticks;
                         else state<=SYNC1;
                  CLASS: begin cls<=byte_data;ca<=byte_data;cb<=byte_data;state<=ID;end
                  ID: begin mid<=byte_data;ca<=ca+byte_data;cb<=cb+ca+byte_data;state<=LEN0;end
                  LEN0: begin lenlo<=byte_data;ca<=ca+byte_data;cb<=cb+ca+byte_data;state<=LEN1;end
                  LEN1: begin
                      length<={byte_data,lenlo};index<=0;
                      sat_pos<=0;work_list<=0;work_track<=0;work_used<=0;work_used_count<=0;
                      ca<=ca+byte_data;cb<=cb+ca+byte_data;
                      if({byte_data,lenlo}>MAX_WIRE_PAYLOAD) begin
                          length_errors<=length_errors+1;state<=SYNC1;
                      end else if({byte_data,lenlo}==0) state<=CKA;
                      else state<=PAYLOAD;
                  end
                  PAYLOAD: begin
                      // Long NAV-SAT messages are reduced while streaming; only
                      // the first MAX_PAYLOAD bytes are retained for other users.
                      if(cls==1 && mid==8'h35) begin
                          if(index==4) work_sat_version<=byte_data;
                          if(index==5) work_num_svs<=byte_data;
                          if(index>=8) begin
                              if(sat_pos==0) sat_gnss<=byte_data;
                              if(sat_pos==8 && sat_gnss<8) begin
                                  work_list[sat_gnss]<=1;
                                  if(byte_data[2:0]>=2) work_track[sat_gnss]<=1;
                                  if(byte_data[3]) begin work_used[sat_gnss]<=1;work_used_count<=work_used_count+1;end
                              end
                              sat_pos<=sat_pos==11?0:sat_pos+1'b1;
                          end
                      end
                      ca<=ca+byte_data;cb<=cb+ca+byte_data;
                      if(index==length-1) state<=CKA;else index<=index+1;
                  end
                  CKA: begin ck_a_ok<=byte_data==ca;state<=CKB;end
                  CKB: begin
                      state<=SYNC1;
                      if(ck_a_ok && byte_data==cb) begin
                          packet_valid<=1;packet_class<=cls;packet_id<=mid;packet_len<=length;
                          packet_payload<=work_payload;packet_start_ticks<=start_ticks;
                          packet_done_ticks<=time_ticks;
                          if(cls==1 && mid==8'h35 && work_sat_version==1 && length==8+12*work_num_svs) begin
                              sat_valid<=1;sat_itow<=work_payload[31:0];sat_num_svs<=work_num_svs;
                              sat_list_mask<=work_list;sat_track_mask<=work_track;sat_used_mask<=work_used;
                              sat_used_svs<=work_used_count;
                          end
                      end else checksum_errors<=checksum_errors+1;
                  end
                  default: state<=SYNC1;
                endcase
            end else if(state!=SYNC1) begin
                if(gap>=GAP_CYCLES-1) begin state<=SYNC1;gap<=0;gap_errors<=gap_errors+1;end
                else gap<=gap+1;
            end else gap<=0;
        end
    end
endmodule
