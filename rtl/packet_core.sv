`timescale 1ns/1ps
// U63 Packet boundary. PHY port names match fpga_stm_link.v (directions reversed).
// response_ready belongs to the control TOP: copy INIT/Load context before retiring.
module packet_core #(
    parameter int QUEUE_DEPTH=2,
    parameter int ACK_POLL_LIMIT=4,
    parameter int RETRY_LIMIT=3,
    parameter int LINK_TIMEOUT_CYCLES=1000000,
    parameter int POLL_INTERVAL_CYCLES=100,
    parameter int TX_ONLY=0,
    parameter bit LEASE_IMAGE=1
)(
    input wire aclk,aresetn,enable,
    input wire [63:0] time_ticks,
    input wire session_load_valid,
    output wire session_load_ready,
    input wire [63:0] session_load_id,
    output wire session_confirmed,peer_lost,link_fault,
    input wire link_resume,
    input wire job_reserve_valid,
    output wire job_reserve_ready,
    input packet_ekf_engine_pkg::ekf_engine_context_t job_context,
    input wire job_init_imu_tag_valid,
    input wire [128:0] job_init_imu_tag,
    input wire ekf_engine_ap_start,ekf_engine_ap_ready,ekf_engine_ap_done,ekf_engine_init_record,
    input wire [31:0] ekf_engine_command,
    input packet_ekf_engine_pkg::ekf_engine_raw_t ekf_engine_outputs,
    output wire ekf_engine_ap_continue,
    output wire response_valid,
    input wire response_ready,
    output packet_ekf_engine_pkg::ekf_engine_snapshot_t response_snapshot,
    output wire [2462:0] initial_record,
    output wire initial_record_available,init_complete,numeric_commit,load_applied,
    output wire request_event,terminal_event,
    output packet_ekf_engine_pkg::ekf_engine_context_t request_context,
    output wire [5:0] owner_event_valid,
    output wire [2303:0] owner_event_data,
    input wire abandon_valid,
    output wire abandon_ready,
    input wire [63:0] abandon_session,
    input wire [31:0] abandon_frame_id,abandon_reason,
    output wire pending,admission_fault,
    output logic [31:0] queue_occupied,reserved_count,enqueued_count,released_count,abandoned_count,
    output wire [31:0] generation,attempt_count,link_error_count,
    output wire lease_valid,
    output wire [63:0] lease_session,
    output wire [31:0] lease_frame_id,
    output wire [15:0] lease_length,
    output wire [31:0] lease_crc,
    output wire [packet_pkg::V3_FRAME_BITS-1:0] lease_snapshot,
    output wire tx_cmd_valid,
    input wire tx_cmd_ready,
    output wire [31:0] tx_transfer_id,tx_generation,
    output wire [15:0] tx_length,
    output wire tx_byte_valid,
    input wire tx_byte_ready,
    output wire [7:0] tx_byte_data,
    output wire tx_byte_last,
    input wire tx_fault_valid,
    output wire tx_fault_ready,
    input wire [31:0] tx_fault_id,tx_fault_generation,
    input wire [7:0] tx_fault_status,
    input wire [15:0] tx_fault_length,
    output wire tx_cancel_valid,
    input wire tx_cancel_ready,
    output wire [31:0] tx_cancel_id,tx_cancel_generation,
    input wire tx_cancelled_valid,
    output wire tx_cancelled_ready,
    input wire [31:0] tx_cancelled_id,tx_cancelled_generation,
    input wire tx_start,tx_done_pulse,
    input wire [31:0] tx_done_id,tx_done_generation,
    input wire [7:0] tx_done_status,
    input wire [15:0] tx_done_clocked_length,
    input wire tx_done_wire_quiescent,
    input wire rx_meta_valid,
    output wire rx_meta_ready,
    input wire [31:0] rx_transfer_id,rx_generation,
    input wire [15:0] rx_request_length,rx_length,
    input wire [7:0] rx_status,
    input wire rx_byte_valid,
    output wire rx_byte_ready,
    input wire [7:0] rx_byte_data,
    input wire rx_byte_last,
    output wire rx_discard_valid,
    input wire rx_discard_ready,
    output wire [31:0] rx_discard_id,rx_discard_generation,
    output wire phy_resync_valid,
    input wire phy_resync_ready,phy_resync_done,phy_pending,wire_active
);
    import packet_ekf_engine_pkg::*;
    import packet_pkg::*;
    // The active lease holds one RAM slot until local PHY release or abandon.
    localparam int SLOT_COUNT=QUEUE_DEPTH+(TX_ONLY ? 1 : 0);
    localparam int PW=SLOT_COUNT>1 ? $clog2(SLOT_COUNT) : 1;
    // A reservation counts until its committed slot becomes the active lease.
    localparam int OCCUPIED_WIDTH=TX_ONLY ? PW : 32;
    logic [OCCUPIED_WIDTH-1:0] occupied_q;
    assign queue_occupied=32'(occupied_q);
    logic [SLOT_COUNT-1:0] committed;
    logic [PW-1:0] rd,wr,reserved_slot;
    typedef enum logic [2:0] {R_IDLE,R_WAIT,R_FORMAT,R_SERIALIZE,R_TOP} record_phase_t;
    record_phase_t record_phase;
    logic [31:0] next_frame_id,reserved_frame_id,last_work_id;
    logic [63:0] session_q,seal_ticks;
    logic launch_seen;
    ekf_engine_context_t request_q;
    wire cap_ready,cap_busy,cap_fault,cap_pop,cap_valid;
    wire cap_initial_available,cap_init_complete,cap_numeric_commit,cap_load_applied;
    logic response_taken,active_loaded;
    wire [31:0] capture_count,cap_ack_count,cap_pop_count,cap_errors;
    logic [31:0] observed_capture_count;
    wire ram_commit;
    wire format_prepare=aresetn && TX_ONLY && record_phase==R_FORMAT;
    wire frame_commit=aresetn && (TX_ONLY ? ram_commit : record_phase==R_FORMAT);
    assign response_valid=cap_valid && (!TX_ONLY || !response_taken);
    wire response_take=response_valid && response_ready;
    // Keep the capture while the RAM writer is using it, even after TOP takes its view.
    wire record_retire=(record_phase==R_TOP || (TX_ONLY && frame_commit)) && cap_valid &&
        (response_take || (TX_ONLY && response_taken));
    assign initial_record_available=cap_initial_available && (!TX_ONLY || response_valid);
    assign init_complete=cap_init_complete && (!TX_ONLY || response_valid);
    assign numeric_commit=cap_numeric_commit && (!TX_ONLY || response_valid);
    assign load_applied=cap_load_applied && (!TX_ONLY || response_valid);
    wire fifo_pop=aresetn && !active_loaded && committed[rd];
    wire capacity=(occupied_q<OCCUPIED_WIDTH'(QUEUE_DEPTH) || fifo_pop);
    wire record_available=record_phase==R_IDLE || record_retire;
    wire work_ok=job_context.descriptor.work_id!=0 && job_context.descriptor.work_id>last_work_id;
    wire link_admit,controller_empty,session_fire;
    // A local rekey and its ID reset take precedence over any new reservation.
    wire reservation_allowed=!TX_ONLY || !session_fire;
    wire reserve_aux_ready=enable && session_confirmed && !link_fault && !peer_lost && link_admit &&
        capacity && record_available && work_ok && next_frame_id!=0 && reservation_allowed;
    assign job_reserve_ready=aresetn && reserve_aux_ready && cap_ready;
    wire job_fire=job_reserve_valid && job_reserve_ready;
    assign cap_pop=record_retire;
    assign admission_fault=aresetn && reservation_allowed && job_reserve_valid && (!work_ok || next_frame_id==0);
    assign request_context=request_q;
    assign request_event=aresetn && record_phase!=R_IDLE && !launch_seen && ekf_engine_ap_start;
    assign terminal_event=aresetn && cap_valid && capture_count!=observed_capture_count;
    packet_ekf_engine_capture capture(
        .clk(aclk),.resetn(aresetn),.reserve_valid(job_reserve_valid && reserve_aux_ready),
        .reserve_ready(cap_ready),.reserve_context(job_context),
        .reserve_init_imu_tag_valid(job_init_imu_tag_valid),.reserve_init_imu_tag(job_init_imu_tag),
        .ekf_engine_ap_start(ekf_engine_ap_start),.ekf_engine_ap_ready(ekf_engine_ap_ready),.ekf_engine_ap_done(ekf_engine_ap_done),
        .ekf_engine_init_record(ekf_engine_init_record),.ekf_engine_command(ekf_engine_command),.ekf_engine_outputs(ekf_engine_outputs),
        .ekf_engine_ap_continue(ekf_engine_ap_continue),.snapshot_valid(cap_valid),.snapshot_ready(cap_pop),
        .snapshot(response_snapshot),.initial_record(initial_record),.initial_record_available(cap_initial_available),
        .init_complete(cap_init_complete),.numeric_commit(cap_numeric_commit),.load_applied(cap_load_applied),
        .producer_busy(cap_busy),.faulted(cap_fault),.capture_count(capture_count),.ack_count(cap_ack_count),
        .pop_count(cap_pop_count),.protocol_error_count(cap_errors)
    );
    wire [V3_FRAME_BITS-1:0] formatted,link_frame;
    wire [15:0] formatted_length,writer_length;
    wire [7:0] formatted_kind,obs_schema,aux_schema;
    wire [5:0] obs_bytes;
    wire [4:0] aux_bytes;
    wire [191:0] aux_payload;
    wire [31:0] formatted_faults,formatted_status,writer_faults,writer_status;
    wire [15:0] commit_length=TX_ONLY ? writer_length : formatted_length;
    wire [31:0] commit_faults=TX_ONLY ? writer_faults : formatted_faults;
    wire [31:0] commit_status=TX_ONLY ? writer_status : formatted_status;
    wire [31:0] lease_epoch,lease_work,lease_imu_sequence;
    wire lease_is_init;
    wire ram_read_enable;
    wire [9:0] ram_read_index;
    wire [7:0] ram_read_data;
    packet_formatter #(.CAPTURE_CHECKS_COMPLETE(1)) formatter(.response(response_snapshot),.session_id(session_q),
        .seal_ticks(seal_ticks),.frame_id(reserved_frame_id),.frame(formatted),.length(formatted_length),
        .kind(formatted_kind),.faults(formatted_faults),.status(formatted_status),
        .obs_schema(obs_schema),.aux_schema(aux_schema),.obs_bytes(obs_bytes),.aux_bytes(aux_bytes),
        .aux_payload(aux_payload));

    generate
        if(TX_ONLY)begin : byte_storage
            typedef struct packed {
                logic [63:0] session_id;
                logic [31:0] frame_id,work_id,epoch,imu_sequence,crc;
                logic [15:0] length;
                logic is_init;
            } frame_info_t;
            frame_info_t frame_info[0:SLOT_COUNT-1],active_info;
            logic [PW-1:0] active_slot;
            wire [31:0] writer_crc;
            wire write_enable;
            wire [9:0] write_index;
            wire [7:0] write_data;
            packet_frame_ram_writer writer(.aclk(aclk),.aresetn(aresetn),.start(format_prepare),
                .response(response_snapshot),.session_id(session_q),.seal_ticks(seal_ticks),.frame_id(reserved_frame_id),
                .layout_length(formatted_length),.layout_kind(formatted_kind),.layout_obs_schema(obs_schema),
                .layout_aux_schema(aux_schema),.layout_obs_bytes(obs_bytes),.layout_aux_bytes(aux_bytes),
                .layout_aux_payload(aux_payload),.layout_faults(formatted_faults),.layout_status(formatted_status),
                .frame_length(writer_length),.frame_faults(writer_faults),.frame_status(writer_status),
                .frame_crc(writer_crc),.write_enable(write_enable),.write_index(write_index),.write_data(write_data),
                .commit(ram_commit));

            (* ram_style="block" *) logic [7:0] frame_ram[0:SLOT_COUNT*1024-1];
            logic [7:0] read_byte;
            always_ff @(posedge aclk)begin
                if(write_enable)frame_ram[{reserved_slot,write_index}]<=write_data;
                if(ram_read_enable)read_byte<=frame_ram[{active_slot,ram_read_index}];
            end
            always_ff @(posedge aclk)begin
                if(frame_commit)frame_info[reserved_slot]<={session_q,reserved_frame_id,
                    response_snapshot.request.descriptor.work_id,response_snapshot.request.descriptor.epoch,
                    response_snapshot.raw.result[95:64],writer_crc,writer_length,response_snapshot.request.init_record};
                if(!aresetn)begin active_info<='0;active_slot<='0;end
                else if(fifo_pop)begin active_info<=frame_info[rd];active_slot<=rd;end
            end

            assign ram_read_data=read_byte;
            assign lease_valid=aresetn && active_loaded;
            assign lease_length=active_info.length;
            assign lease_session=active_info.session_id;
            assign lease_frame_id=active_info.frame_id;
            assign lease_crc=active_info.crc;
            assign lease_epoch=active_info.epoch;
            assign lease_work=active_info.work_id;
            assign lease_imu_sequence=active_info.imu_sequence;
            assign lease_is_init=active_info.is_init;
            // The link's event records only read epoch and work ID from this legacy port.
            assign link_frame={{(V3_FRAME_BITS-256){1'b0}},lease_epoch,lease_work,192'b0};

            if(LEASE_IMAGE)begin : inspection_view
                logic [V3_FRAME_BITS-1:0] images[0:SLOT_COUNT-1];
                always_ff @(posedge aclk)begin
                    if(job_fire)images[wr]<='0;
                    if(write_enable)images[reserved_slot][write_index*8+:8]<=write_data;
                end
                assign lease_snapshot=active_loaded ? images[active_slot] : '0;
            end else begin : no_inspection_view
                assign lease_snapshot='0;
            end
        end else begin : wide_storage
            localparam FIFO_RAM_STYLE=QUEUE_DEPTH<=4 ? "registers" : "distributed";
            (* ram_style=FIFO_RAM_STYLE *) logic [V3_FRAME_BITS-1:0] fifo[0:QUEUE_DEPTH-1];
            logic [15:0] fifo_length[0:QUEUE_DEPTH-1],active_length,crc_index;
            logic [31:0] crc_state,crc_value;
            logic crc_done;
            localparam int BRAM_SLICE_LO=456*8,BRAM_SLICE_BITS=144*8;
            logic [V3_FRAME_BITS-1:0] active_frame_ff;
            wire [V3_FRAME_BITS-1:0] active_frame;
            wire [31:0] crc_next=v3_crc_byte(crc_state,active_frame[crc_index*8+:8]);
            if(QUEUE_DEPTH==2)begin : partial_bram
                (* ram_style="block" *) logic [BRAM_SLICE_BITS-1:0] tail_fifo[0:QUEUE_DEPTH-1];
                logic [BRAM_SLICE_BITS-1:0] tail_active;
                always_ff @(posedge aclk)begin
                    if(frame_commit)tail_fifo[reserved_slot]<=formatted[BRAM_SLICE_LO+:BRAM_SLICE_BITS];
                    if(!aresetn)tail_active<='0;
                    else if(fifo_pop)tail_active<=tail_fifo[rd];
                end
                assign active_frame={active_frame_ff[V3_FRAME_BITS-1:BRAM_SLICE_LO+BRAM_SLICE_BITS],
                    tail_active,active_frame_ff[BRAM_SLICE_LO-1:0]};
            end else begin : original_fifo_depth
                assign active_frame=active_frame_ff;
            end

            assign ram_commit=1'b0;
            assign ram_read_data=8'b0;
            assign writer_length=16'b0;
            assign writer_faults=32'b0;
            assign writer_status=32'b0;
            assign lease_valid=aresetn && active_loaded && crc_done;
            assign lease_snapshot=active_frame;
            assign lease_length=active_length;
            assign lease_session=active_frame[96+:64];
            assign lease_frame_id=active_frame[160+:32];
            assign lease_crc=crc_value;
            assign lease_epoch=active_frame[224+:32];
            assign lease_work=active_frame[192+:32];
            assign lease_imu_sequence=active_frame[512+:32];
            assign lease_is_init=active_frame[88];
            assign link_frame=active_frame;
            always_ff @(posedge aclk)begin
                if(!aresetn)begin
                    crc_done<=0;active_frame_ff<='0;active_length<=0;crc_index<=0;
                    crc_state<=32'hffffffff;crc_value<=0;
                end else begin
                    if(frame_commit)begin
                        fifo[reserved_slot]<=formatted;fifo_length[reserved_slot]<=formatted_length;
                    end
                    if(fifo_pop)begin
                        active_frame_ff<=fifo[rd];active_length<=fifo_length[rd];crc_done<=0;
                        crc_index<=0;crc_state<=32'hffffffff;
                    end else if(active_loaded && !crc_done)begin
                        crc_state<=crc_next;
                        if(crc_index==active_length-5)begin
                            case(lease_length)
                                16'd148:active_frame_ff[144*8+:32]<=~crc_next;
                                16'd152:active_frame_ff[148*8+:32]<=~crc_next;
                                16'd156:active_frame_ff[152*8+:32]<=~crc_next;
                                16'd160:active_frame_ff[156*8+:32]<=~crc_next;
                                16'd164:active_frame_ff[160*8+:32]<=~crc_next;
                                16'd172:active_frame_ff[168*8+:32]<=~crc_next;
                                16'd176:active_frame_ff[172*8+:32]<=~crc_next;
                                16'd180:active_frame_ff[176*8+:32]<=~crc_next;
                                16'd184:active_frame_ff[180*8+:32]<=~crc_next;
                                16'd191:active_frame_ff[187*8+:32]<=~crc_next;
                                16'd195:active_frame_ff[191*8+:32]<=~crc_next;
                                16'd196:active_frame_ff[192*8+:32]<=~crc_next;
                                16'd215:active_frame_ff[211*8+:32]<=~crc_next;
                                16'd320:active_frame_ff[316*8+:32]<=~crc_next;
                                16'd324:active_frame_ff[320*8+:32]<=~crc_next;
                                16'd328:active_frame_ff[324*8+:32]<=~crc_next;
                                16'd332:active_frame_ff[328*8+:32]<=~crc_next;
                                16'd336:active_frame_ff[332*8+:32]<=~crc_next;
                                16'd344:active_frame_ff[340*8+:32]<=~crc_next;
                                16'd348:active_frame_ff[344*8+:32]<=~crc_next;
                                16'd352:active_frame_ff[348*8+:32]<=~crc_next;
                                16'd356:active_frame_ff[352*8+:32]<=~crc_next;
                                16'd363:active_frame_ff[359*8+:32]<=~crc_next;
                                16'd367:active_frame_ff[363*8+:32]<=~crc_next;
                                16'd368:active_frame_ff[364*8+:32]<=~crc_next;
                                16'd387:active_frame_ff[383*8+:32]<=~crc_next;
                                16'd456:active_frame_ff[452*8+:32]<=~crc_next;
                                16'd769:active_frame_ff[765*8+:32]<=~crc_next;
                                default:begin
                                    // synthesis translate_off
                                    $fatal(1,"Unsupported internal V3 frame length %0d",lease_length);
                                    // synthesis translate_on
                                end
                            endcase
                            crc_value<=~crc_next;crc_done<=1;
                        end else crc_index<=crc_index+1;
                    end
                    if(release_fire || abandon_fire)crc_done<=0;
                end
            end
        end
    endgenerate
    wire release_valid,release_ready,controller_abandon_ready;
    wire [7:0] release_status;
    wire [15:0] release_detail;
    wire [63:0] release_session;
    wire [31:0] release_frame_id;
    wire release_fire=release_valid && release_ready;
    assign release_ready=lease_valid && release_session==lease_session && release_frame_id==lease_frame_id;
    assign abandon_ready=lease_valid && controller_abandon_ready && !release_valid &&
        abandon_session==lease_session && abandon_frame_id==lease_frame_id;
    wire abandon_fire=abandon_valid && abandon_ready;
    wire session_id_known=((^session_load_id) === 1'b0) || ((^session_load_id) === 1'b1);
    assign session_load_ready=aresetn && (!TX_ONLY || session_id_known) &&
        session_load_id!=0 && session_load_id!=session_q &&
        queue_occupied==0 && !active_loaded && record_phase==R_IDLE && !response_valid && !cap_busy && controller_empty;
    assign session_fire=session_load_valid && session_load_ready;
    assign pending=aresetn && (queue_occupied!=0 || active_loaded || record_phase!=R_IDLE || cap_busy || !controller_empty);
    wire [5:0] link_events;
    wire [2303:0] link_event_data;
    logic [5:0] packet_events;
    logic [2303:0] packet_event_data;
    assign owner_event_valid=link_events|packet_events;
    assign owner_event_data=link_event_data|packet_event_data;
    always_comb begin
        packet_events='0;packet_event_data='0;
        if(frame_commit)begin
            packet_events[0]=1;
            packet_event_data[0+:384]=v3_event(response_snapshot.request.descriptor.epoch,
                response_snapshot.request.descriptor.work_id,reserved_frame_id,0,commit_status,commit_faults,
                commit_length,1,response_snapshot.request.init_record?8'h77:8'hf7,
                response_snapshot.request.init_record?32'b0:response_snapshot.raw.result[95:64],session_q,0,1);
        end
        if(release_fire || abandon_fire)begin
            packet_events[1]=1;
            packet_event_data[384+:384]=v3_event(lease_epoch,lease_work,lease_frame_id,
                0,release_fire?{24'b0,release_status}:32'hffffffff,
                release_fire?{16'b0,release_detail}:abandon_reason,lease_length,release_fire?8'd2:8'd3,
                lease_is_init?8'h77:8'hf7,lease_is_init?32'b0:lease_imu_sequence,lease_session,0,1);
        end
    end
    packet_link_controller #(.ACK_POLL_LIMIT(ACK_POLL_LIMIT),.RETRY_LIMIT(RETRY_LIMIT),
        .LINK_TIMEOUT_CYCLES(LINK_TIMEOUT_CYCLES),.POLL_INTERVAL_CYCLES(POLL_INTERVAL_CYCLES),
        .TX_ONLY(TX_ONLY),.LEASE_FROM_RAM(TX_ONLY!=0)) link(
        .aclk(aclk),.aresetn(aresetn),.enable(enable),.session_load(session_fire),.session_id(session_load_id),
        .session_confirmed(session_confirmed),.peer_lost(peer_lost),.fault_pending(link_fault),.resume(link_resume),
        .can_admit(link_admit),.controller_empty(controller_empty),.lease_valid(lease_valid),
        .lease_session(lease_session),.lease_id(lease_frame_id),.lease_length(lease_length),.lease_crc(lease_crc),
        .lease_frame(link_frame),.lease_ram_read_enable(ram_read_enable),
        .lease_ram_read_index(ram_read_index),.lease_ram_read_data(ram_read_data),.release_valid(release_valid),.release_ready(release_ready),
        .release_session(release_session),.release_id(release_frame_id),.release_status(release_status),
        .release_detail(release_detail),.abandon_fire(abandon_fire),.abandon_ready(controller_abandon_ready),
        .generation(generation),.attempt_count(attempt_count),.error_count(link_error_count),
        .owner_event_valid(link_events),.owner_event_data(link_event_data),
        .tx_cmd_valid(tx_cmd_valid),.tx_cmd_ready(tx_cmd_ready),.tx_transfer_id(tx_transfer_id),.tx_generation(tx_generation),.tx_length(tx_length),
        .tx_byte_valid(tx_byte_valid),.tx_byte_ready(tx_byte_ready),.tx_byte_data(tx_byte_data),.tx_byte_last(tx_byte_last),
        .tx_fault_valid(tx_fault_valid),.tx_fault_ready(tx_fault_ready),.tx_fault_id(tx_fault_id),.tx_fault_generation(tx_fault_generation),
        .tx_fault_status(tx_fault_status),.tx_fault_length(tx_fault_length),.tx_cancel_valid(tx_cancel_valid),.tx_cancel_ready(tx_cancel_ready),
        .tx_cancel_id(tx_cancel_id),.tx_cancel_generation(tx_cancel_generation),.tx_cancelled_valid(tx_cancelled_valid),
        .tx_cancelled_ready(tx_cancelled_ready),.tx_cancelled_id(tx_cancelled_id),.tx_cancelled_generation(tx_cancelled_generation),
        .tx_start(tx_start),.tx_done_pulse(tx_done_pulse),.tx_done_id(tx_done_id),.tx_done_generation(tx_done_generation),
        .tx_done_status(tx_done_status),.tx_done_clocked_length(tx_done_clocked_length),.tx_done_wire_quiescent(tx_done_wire_quiescent),
        .rx_meta_valid(rx_meta_valid),.rx_meta_ready(rx_meta_ready),.rx_transfer_id(rx_transfer_id),.rx_generation(rx_generation),
        .rx_request_length(rx_request_length),.rx_length(rx_length),.rx_status(rx_status),.rx_byte_valid(rx_byte_valid),
        .rx_byte_ready(rx_byte_ready),.rx_byte_data(rx_byte_data),.rx_byte_last(rx_byte_last),.rx_discard_valid(rx_discard_valid),
        .rx_discard_ready(rx_discard_ready),.rx_discard_id(rx_discard_id),.rx_discard_generation(rx_discard_generation),
        .phy_resync_valid(phy_resync_valid),.phy_resync_ready(phy_resync_ready),.phy_resync_done(phy_resync_done),
        .phy_pending(phy_pending),.wire_active(wire_active)
    );
    initial if(QUEUE_DEPTH<1)$fatal(1,"QUEUE_DEPTH must be positive");
    always_ff @(posedge aclk)begin
        if(!aresetn)begin
            rd<=0;wr<=0;reserved_slot<=0;committed<='0;occupied_q<='0;
            record_phase<=R_IDLE;next_frame_id<=1;reserved_frame_id<=0;last_work_id<=0;
            session_q<=0;seal_ticks<=0;launch_seen<=0;request_q<='0;observed_capture_count<=0;
            active_loaded<=0;response_taken<=0;
            reserved_count<=0;enqueued_count<=0;released_count<=0;abandoned_count<=0;
        end else begin
            observed_capture_count<=capture_count;
            if(TX_ONLY && response_take)response_taken<=1;
            if(request_event)launch_seen<=1;
            if(session_fire)begin session_q<=session_load_id;next_frame_id<=1;last_work_id<=0;end
            if(record_phase==R_WAIT && cap_valid)begin seal_ticks<=time_ticks;record_phase<=R_FORMAT;end
            if(format_prepare)record_phase<=R_SERIALIZE;
            if(frame_commit)begin
                committed[reserved_slot]<=1;record_phase<=R_TOP;enqueued_count<=enqueued_count+1;
            end
            if(record_retire)begin record_phase<=R_IDLE;response_taken<=0;end
            if(job_fire)begin
                reserved_slot<=wr;wr<=wr==SLOT_COUNT-1?'0:wr+1'b1;
                reserved_frame_id<=next_frame_id;
                next_frame_id<=(next_frame_id==32'hffffffff) ? 32'b0 : next_frame_id+1'b1;
                last_work_id<=job_context.descriptor.work_id;request_q<=job_context;launch_seen<=0;
                record_phase<=R_WAIT;reserved_count<=reserved_count+1;
            end
            case({job_fire,fifo_pop})
                2'b10:occupied_q<=occupied_q+1'b1;
                2'b01:occupied_q<=occupied_q-1'b1;
                default:;
            endcase
            if(fifo_pop)begin
                active_loaded<=1;committed[rd]<=0;rd<=rd==SLOT_COUNT-1?'0:rd+1'b1;
            end
            if(release_fire || abandon_fire)begin
                active_loaded<=0;
                if(release_fire)released_count<=released_count+1;
                else abandoned_count<=abandoned_count+1;
            end
        end
    end
endmodule
