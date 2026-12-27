`timescale 1ns/1ps
package packet_frame_fields_pkg;
    import packet_ekf_engine_pkg::*;

    function automatic logic [1023:0] v3_header(
        input ekf_engine_snapshot_t response,
        input logic [63:0] session_id,
        input logic [31:0] frame_id,faults,
        input logic [15:0] length,
        input logic [7:0] kind,obs_schema,obs_count,aux_schema,aux_count
    );
        packet_types_pkg::packet_descriptor_t descriptor;
        logic [1023:0] header;
        descriptor=response.request.descriptor;
        header='0;
        header[0+:32]=32'h32544b50;header[32+:8]=3;header[40+:8]=kind;
        header[48+:16]=128;header[64+:16]=length;header[80+:8]=8'hc1;
        header[88+:8]={5'b0,descriptor.test_mode,response.request.check_echo,response.request.init_record};
        header[96+:64]=session_id;header[160+:32]=frame_id;
        header[192+:32]=descriptor.work_id;header[224+:32]=descriptor.epoch;
        header[256+:32]=response.request.command;header[288+:8]=obs_schema;header[296+:8]=obs_count;
        header[304+:8]=aux_schema;header[312+:8]=aux_count;header[320+:32]=faults;
        header[352+:96]=response.raw.state_stamp;
        if(response.request.init_record)header[448+:258]=response.raw.info;
        else header[448+:546]=response.raw.result;
        header[1000+:8]=descriptor.source;header[1008+:8]=descriptor.operation;
        return header;
    endfunction

    function automatic logic [2462:0] v3_initial_payload(input ekf_engine_raw_t raw);
        return {raw.baro_reference,raw.gps_reference,raw.mag_tag,raw.imu_tag,raw.pdiag_bits,
            raw.state_bits,raw.state_stamp,raw.info[257]};
    endfunction
endpackage

// Combinational covered-byte image; final CRC is written once in the active lease.
// Core selects this only for snapshots produced by its protected capture.
// Standalone formatter retains all independent checks by default.
module packet_formatter #(parameter bit CAPTURE_CHECKS_COMPLETE=0)(
    input packet_ekf_engine_pkg::ekf_engine_snapshot_t response,
    input wire [63:0] session_id,seal_ticks,
    input wire [31:0] frame_id,
    output logic [packet_pkg::V3_FRAME_BITS-1:0] frame,
    output logic [15:0] length,
    output logic [7:0] kind,
    output logic [31:0] faults,status,
    output wire [7:0] obs_schema,aux_schema,
    output wire [5:0] obs_bytes,
    output wire [4:0] aux_bytes,
    output wire [191:0] aux_payload
);
    import packet_types_pkg::*;
    import packet_ekf_engine_pkg::*;
    import packet_pkg::*;
    import packet_frame_fields_pkg::*;
    packet_descriptor_t d;
    ekf_engine_raw_t r;
    logic mode, sensor, commit_result, final_init;
    logic [31:0] command,flags;
    logic [128:0] tag;
    logic [191:0] aux;
    logic [2462:0] initial_bits;
    logic [319:0] aux_tail;
    logic [663:0] body_payload;
    logic [7:0] os,aschema;
    logic [5:0] n;
    logic [4:0] a;
    assign obs_schema=os;
    assign aux_schema=aschema;
    assign obs_bytes=6'(n);
    assign aux_bytes=5'(a);
    assign aux_payload=aux;
    always_comb begin
        d=response.request.descriptor;r=response.raw;mode=response.request.init_record;
        command=response.request.command;faults=response.faults;
        status=mode ? r.info[31:0] : r.result[31:0];flags=r.result[63:32];
        sensor=!mode && command>=1 && command<=4;
        commit_result=sensor && status==1 && flags[3];
        tag=descriptor_tag(d);n=0;a=0;os=0;aschema=0;aux='0;
        if(response.valid_groups!=(mode ? EKF_ENGINE_INIT_GROUPS:EKF_ENGINE_RUN_GROUPS))faults|=V3_LAYOUT_FAULT;
        case(d.source)
            1:begin n=24;os=8'h11;end 2:begin n=43;os=8'h12;end
            3:begin n=12;os=8'h13;end 4:begin n=8;os=8'h14;end
            default:if(d.source!=0 || d.observation_length!=0 || d.observation_schema!=0 || d.observation_valid)
                faults|=V3_LAYOUT_FAULT;
        endcase
        if(n!=0 && (d.observation_length!=n || d.observation_schema!=os))faults|=V3_LAYOUT_FAULT;
        if(!CAPTURE_CHECKS_COMPLETE)begin
        if(sensor)begin
            if(d.source!=command_source(command) || d.operation!=command_operation(command))faults|=F_DESCRIPTOR;
            if(!response.request.check_echo)faults|=F_ECHO_DISABLED;
        end
        if(mode)faults|=init_echo_faults(response.request,r);
        else if(response.request.check_echo)begin
            if(r.result[384:256]!=tag)faults|=F_TAG;
            if(r.result[127:96]!={24'b0,d.source})faults|=F_SOURCE;
        end
        if(!mode && command>6)faults|=F_COMMAND_RANGE;
        end
        if(!mode && (command==0 || command==5 || command==6))begin
            if(d.source!=0 || (command==0 && d.operation!=16) ||
               (command==5 && d.operation!=17) || (command==6 && d.operation!=18))faults|=V3_LAYOUT_FAULT;
        end
        if(sensor && command==1 && (r.imu_scaled!='0 || commit_result))begin
            if(r.imu_scaled[128:0]!=tag)faults|=V3_AUX_FAULT;
            a=24;aschema=8'h21;aux=r.imu_scaled[320:129];
        end
        if(sensor && command==2 && r.gps_raw!={d.observation_bits,tag})faults|=V3_AUX_FAULT;
        if(sensor && command==3 && (r.baro_log!='0 || commit_result))begin
            if(r.baro_log[192:0]!={d.observation_bits[63:0],tag})faults|=V3_AUX_FAULT;
            a=4;aschema=8'h24;aux[31:0]=r.baro_log[224:193];
        end
        initial_bits=v3_initial_payload(r);
        final_init=mode && d.operation==19 && status==1 && r.info[224:193]==5 && r.info[257];
        kind=faults!=0 ? V3_ERROR : final_init ? V3_INIT : commit_result ? V3_RUN : V3_CONTROL;
        // Each supported layout is fixed wiring. Keeping the small payload
        // separate avoids repeated variable writes into the 6152-bit frame.
        case(a)
            4:aux_tail={160'b0,seal_ticks,d.accepted_ticks,aux[31:0]};
            24:aux_tail={seal_ticks,d.accepted_ticks,aux};
            default:aux_tail={192'b0,seal_ticks,d.accepted_ticks};
        endcase
        case(n)
            8:body_payload={280'b0,aux_tail,d.observation_bits[63:0]};
            12:body_payload={248'b0,aux_tail,d.observation_bits[95:0]};
            24:body_payload={152'b0,aux_tail,d.observation_bits[191:0]};
            43:body_payload={aux_tail,d.observation_bits};
            default:body_payload={344'b0,aux_tail};
        endcase
        frame='0;
        length=(mode ? 16'd148 : 16'd320)+16'(n)+16'(a);
        if(kind==V3_ERROR)begin
            length=16'd769;frame[128*8+:4965]=response;n=0;a=0;os=0;aschema=0;
            frame[749*8+:64]=d.accepted_ticks;frame[757*8+:64]=seal_ticks;
        end else if(kind==V3_INIT)begin
            length=16'd456;frame[128*8+:2463]=initial_bits;n=0;a=0;os=0;aschema=0;
            frame[436*8+:64]=d.accepted_ticks;frame[444*8+:64]=seal_ticks;
        end else begin
            if(!mode)begin
                frame[128*8+:704]=r.state_bits;frame[216*8+:672]=r.pdiag_bits;
                frame[300*8+:664]=body_payload;
            end else frame[128*8+:664]=body_payload;
        end
        frame[0+:1024]=v3_header(response,session_id,frame_id,faults,length,kind,os,8'(n),aschema,8'(a));
    end
endmodule

// First select within each fixed 16-byte bank, then select one bank.
module packet_frame_byte_bank #(parameter int BYTES=16)(
    input wire aclk,
    input wire [9:0] index,
    input wire [BYTES*8-1:0] bits,
    output logic [7:0] byte_q
);
    localparam int BANKS=(BYTES+15)/16;
    localparam int BANK_WIDTH=BANKS>1 ? $clog2(BANKS) : 1;
    wire [BANKS*128-1:0] padded={{(BANKS*128-BYTES*8){1'b0}},bits};
    logic [7:0] selected[0:BANKS-1];
    logic [BANK_WIDTH-1:0] bank_q;
    for(genvar bank=0;bank<BANKS;bank++)begin : bank_mux
        wire [127:0] bank_bits=padded[bank*128+:128];
        always_ff @(posedge aclk)selected[bank]<=bank_bits[index[3:0]*8+:8];
    end
    always_ff @(posedge aclk)begin
        bank_q<=index[4+:BANK_WIDTH];
        byte_q<=selected[BANKS==1 ? '0 : bank_q];
    end
endmodule

// The capture and frame identity remain stable from start through commit.
// The output is one RAM write each clock after the selector pipeline fills.
module packet_frame_ram_writer(
    input wire aclk,aresetn,start,
    input packet_ekf_engine_pkg::ekf_engine_snapshot_t response,
    input wire [63:0] session_id,seal_ticks,
    input wire [31:0] frame_id,
    input wire [15:0] layout_length,
    input wire [7:0] layout_kind,layout_obs_schema,layout_aux_schema,
    input wire [5:0] layout_obs_bytes,
    input wire [4:0] layout_aux_bytes,
    input wire [191:0] layout_aux_payload,
    input wire [31:0] layout_faults,layout_status,
    output logic [15:0] frame_length,
    output logic [31:0] frame_faults,frame_status,frame_crc,
    output wire write_enable,
    output logic [9:0] write_index,
    output wire [7:0] write_data,
    output wire commit
);
    import packet_pkg::*;
    import packet_frame_fields_pkg::*;
    typedef enum logic [2:0] {HEADER,ERROR_BODY,INIT_BODY,RUN_BODY,OBS,AUX,TICKS} section_t;
    typedef enum logic [1:0] {IDLE,PREPARE,COVERED,FOOTER} writer_state_t;
    writer_state_t state;
    logic [7:0] kind,obs_schema,aux_schema;
    logic [5:0] obs_bytes;
    logic [4:0] aux_bytes;
    logic [191:0] aux_payload;
    logic [9:0] body_end,obs_end,ticks_begin,covered_length;
    wire [9:0] payload_end=kind==V3_ERROR ? 10'd749 :
        kind==V3_INIT ? 10'd436 : response.request.init_record ? 10'd128 : 10'd300;
    logic [9:0] issue_index,local_index,local_index_q;
    wire issue=state==COVERED && issue_index<covered_length;
    section_t section,section_q,section_a,section_b;
    always_comb begin
        if(issue_index<128)begin section=HEADER;local_index=issue_index;end
        else if(issue_index<body_end)begin
            section=kind==V3_ERROR ? ERROR_BODY : kind==V3_INIT ? INIT_BODY : RUN_BODY;
            local_index=issue_index-10'd128;
        end else if(issue_index<obs_end)begin section=OBS;local_index=issue_index-body_end;end
        else if(issue_index<ticks_begin)begin section=AUX;local_index=issue_index-obs_end;end
        else begin section=TICKS;local_index=issue_index-ticks_begin;end
    end

    wire [1023:0] header=v3_header(response,session_id,frame_id,frame_faults,frame_length,
        kind,obs_schema,{2'b0,obs_bytes},aux_schema,{3'b0,aux_bytes});
    wire [7:0] header_byte,error_byte,init_byte,run_byte,obs_byte,aux_byte,tick_byte;
    packet_frame_byte_bank #(.BYTES(128)) header_bank(aclk,local_index_q,header,header_byte);
    packet_frame_byte_bank #(.BYTES(621)) error_bank(aclk,local_index_q,{3'b0,response},error_byte);
    packet_frame_byte_bank #(.BYTES(308)) init_bank(aclk,local_index_q,
        {1'b0,v3_initial_payload(response.raw)},init_byte);
    packet_frame_byte_bank #(.BYTES(172)) run_bank(aclk,local_index_q,
        {response.raw.pdiag_bits,response.raw.state_bits},run_byte);
    packet_frame_byte_bank #(.BYTES(43)) obs_bank(aclk,local_index_q,response.request.descriptor.observation_bits,obs_byte);
    packet_frame_byte_bank #(.BYTES(24)) aux_bank(aclk,local_index_q,aux_payload,aux_byte);
    packet_frame_byte_bank #(.BYTES(16)) ticks_bank(aclk,local_index_q,
        {seal_ticks,response.request.descriptor.accepted_ticks},tick_byte);

    logic [3:0] valid_pipe;
    logic [7:0] payload_byte;
    always_ff @(posedge aclk)begin
        if(!aresetn)valid_pipe<=0;
        else valid_pipe<={valid_pipe[2:0],issue};
        local_index_q<=local_index;
        section_q<=section;section_a<=section_q;section_b<=section_a;
        case(section_b)
            HEADER:payload_byte<=header_byte;
            ERROR_BODY:payload_byte<=error_byte;
            INIT_BODY:payload_byte<=init_byte;
            RUN_BODY:payload_byte<=run_byte;
            OBS:payload_byte<=obs_byte;
            AUX:payload_byte<=aux_byte;
            default:payload_byte<=tick_byte;
        endcase
    end

    logic [31:0] crc_state;
    wire [31:0] crc_next=v3_crc_byte(crc_state,payload_byte);
    logic [1:0] footer_index;
    wire write_covered=state==COVERED && valid_pipe[3];
    assign write_enable=aresetn && (write_covered || state==FOOTER);
    assign write_data=state==FOOTER ? frame_crc[footer_index*8+:8] : payload_byte;
    assign commit=aresetn && state==FOOTER && footer_index==3;
    always_ff @(posedge aclk)begin
        if(!aresetn)state<=IDLE;
        else if(start)begin
            state<=PREPARE;issue_index<=0;write_index<=0;crc_state<=32'hffffffff;
            frame_length<=layout_length;frame_faults<=layout_faults;frame_status<=layout_status;
            kind<=layout_kind;obs_schema<=layout_obs_schema;aux_schema<=layout_aux_schema;
            obs_bytes<=layout_obs_bytes;aux_bytes<=layout_aux_bytes;aux_payload<=layout_aux_payload;
        end else begin
            // Decode offsets from the registered layout before issuing any RAM bytes.
            if(state==PREPARE)begin
                body_end<=payload_end;obs_end<=payload_end+10'(obs_bytes);
                ticks_begin<=frame_length[9:0]-10'd20;covered_length<=frame_length[9:0]-10'd4;
                state<=COVERED;
            end
            if(issue)issue_index<=issue_index+1'b1;
            if(write_enable)write_index<=write_index+1'b1;
            if(write_covered)begin
                crc_state<=crc_next;
                if(write_index==covered_length-1'b1)begin
                    frame_crc<=~crc_next;footer_index<=0;state<=FOOTER;
                end
            end
            if(state==FOOTER)begin
                footer_index<=footer_index+1'b1;
                if(commit)state<=IDLE;
            end
        end
    end
endmodule
