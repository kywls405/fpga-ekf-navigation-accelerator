`timescale 1ns/1ps
// One opaque PHY transaction at a time. Application ACKs never equal PHY done.
module packet_link_controller #(
    parameter int ACK_POLL_LIMIT=4,RETRY_LIMIT=3,LINK_TIMEOUT_CYCLES=1000000,POLL_INTERVAL_CYCLES=100,
    parameter int TX_ONLY=0,
    parameter bit LEASE_FROM_RAM=0
)(
    input wire aclk,aresetn,enable,session_load,
    input wire [63:0] session_id,
    output logic session_confirmed,peer_lost,fault_pending,
    input wire resume,
    output wire can_admit,controller_empty,
    input wire lease_valid,
    input wire [63:0] lease_session,
    input wire [31:0] lease_id,
    input wire [15:0] lease_length,
    input wire [31:0] lease_crc,
    input wire [packet_pkg::V3_FRAME_BITS-1:0] lease_frame,
    output wire release_valid,
    input wire release_ready,
    output wire [63:0] release_session,
    output wire [31:0] release_id,
    output logic [7:0] release_status,
    output logic [15:0] release_detail,
    input wire abandon_fire,
    output wire abandon_ready,
    output logic [31:0] generation,attempt_count,error_count,
    output logic [5:0] owner_event_valid,
    output logic [2303:0] owner_event_data,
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
    input wire phy_resync_ready,phy_resync_done,phy_pending,wire_active,
    output wire lease_ram_read_enable,
    output wire [9:0] lease_ram_read_index,
    input wire [7:0] lease_ram_read_data
);
    wire [31:0] timer_inc;
    packet_dsp_increment dsp_timer(.clk(aclk),.value(timer),.next_value(timer_inc));
    wire [31:0] poll_count_inc;
    packet_dsp_increment dsp_poll_count(.clk(aclk),.value(poll_count),.next_value(poll_count_inc));
    wire [31:0] retry_count_inc;
    packet_dsp_increment dsp_retry_count(.clk(aclk),.value(retry_count),.next_value(retry_count_inc));
    wire [31:0] delay_count_inc;
    packet_dsp_increment dsp_delay_count(.clk(aclk),.value(delay_count),.next_value(delay_count_inc));
    import packet_pkg::*;
    typedef enum logic [3:0] {IDLE,CTRL_CRC,COMMAND,BYTES,WAIT_END,PARSE,DELAY_POLL,
        CANCEL_REQ,CANCEL_WAIT,RESYNC_REQ,RESYNC_WAIT,RELEASE,FAULT} state_t;
    state_t state;
    localparam logic [2:0] K_PREPARE=1,K_POLL=2,K_SESSION=3,K_DATA=4;
    logic [2:0] current_kind;
    logic [63:0] session_q,target_session;
    logic [31:0] next_t,current_t,current_generation,target_f,target_crc;
    logic [15:0] target_n,current_n,tx_index,ctrl_index;
    logic [255:0] control_bytes,ack_bytes;
    logic [31:0] control_crc,rx_crc;
    logic provisioned,ever_confirmed,issued,prefetched,done_seen,done_failed,rx_done,cancel_seen;
    logic rx_active,rx_match,rx_protocol_ok,rx_have_ack,discard_pending;
    logic [31:0] rx_t,rx_g;
    logic [15:0] rx_expected,rx_index;
    logic [31:0] timer,poll_count,retry_count,delay_count;
    wire matching_fault=issued && tx_fault_id==current_t && tx_fault_generation==current_generation;
    wire matching_done=issued && tx_done_id==current_t && tx_done_generation==current_generation;
    wire matching_cancel=issued && tx_cancelled_id==current_t && tx_cancelled_generation==current_generation;
    wire matching_meta=issued && rx_transfer_id==current_t && rx_generation==current_generation &&
        rx_request_length==current_n && rx_length<=rx_request_length;
    wire [7:0] ack_status=ack_bytes[40+:8];
    wire [63:0] ack_s=ack_bytes[64+:64];
    wire [31:0] ack_f=ack_bytes[128+:32],ack_crc=ack_bytes[192+:32];
    wire [15:0] ack_n=ack_bytes[160+:16],ack_detail=ack_bytes[176+:16];
    wire ack_format=rx_have_ack && rx_protocol_ok && ack_bytes[0+:32]==32'h334b4341 &&
        ack_bytes[32+:8]==3 && ack_bytes[48+:16]==32 && ack_status>=1 && ack_status<=4 &&
        (~rx_crc)==ack_bytes[224+:32] && (!(ack_status==1 || ack_status==2) || ack_detail==0);
    wire ack_target=ack_s==target_session && ack_f==target_f && ack_n==target_n && ack_crc==target_crc;
    wire ack_positive=ack_format && ack_target && (ack_status==1 || ack_status==2);
    wire ack_session_lost=ack_format && ack_status==ACK_REJECT && ack_detail==SESSION_POLICY &&
        ((ack_s==0 && ack_f==0 && ack_n==0 && ack_crc==0) || ack_target);
    wire physical_idle=TX_ONLY ? (phy_pending === 1'b0) && (wire_active === 1'b0) :
        !phy_pending && !wire_active && !rx_active && !discard_pending;
    wire local_session_known=((^session_id) === 1'b0) || ((^session_id) === 1'b1);
    wire tx_only_sending=state==COMMAND || state==BYTES || state==WAIT_END;
    // Sample completion with its qualifiers, then wait for local PHY ownership to end.
    wire tx_only_done=state==WAIT_END && prefetched && (tx_done_pulse === 1'b1) &&
        (matching_done === 1'b1) && (tx_done_status === 8'd0) &&
        ((tx_done_clocked_length==current_n) === 1'b1) &&
        (tx_done_wire_quiescent === 1'b1) && (wire_active === 1'b0);
    wire tx_only_drained=(done_seen || tx_only_done) && physical_idle;
    wire tx_only_bad_reply=(tx_fault_valid !== 1'b0) || (tx_cancelled_valid !== 1'b0) ||
        ((tx_done_pulse !== 1'b0) && !done_seen && !tx_only_done);
    wire tx_only_timeout=timer>=LINK_TIMEOUT_CYCLES &&
        ((state==COMMAND && tx_cmd_ready !== 1'b1) ||
         (state==BYTES && (tx_byte_ready && tx_byte_last) !== 1'b1) ||
         (state==WAIT_END && !tx_only_drained));
    assign controller_empty=aresetn && (state==IDLE || state==FAULT) && !issued && physical_idle;
    assign can_admit=aresetn && session_confirmed && !peer_lost && !fault_pending &&
        next_t!=0 && next_t<32'hffffff00 && generation!=32'hffffffff;
    assign tx_cmd_valid=aresetn && state==COMMAND;
    assign tx_transfer_id=current_t;
    assign tx_generation=current_generation;
    assign tx_length=current_n;
    assign tx_byte_valid=aresetn && state==BYTES;
    // Fetch byte zero on command acceptance and the next byte on each transfer.
    // The registered RAM output stays put when PHY applies backpressure.
    assign lease_ram_read_enable=LEASE_FROM_RAM && aresetn &&
        ((state==COMMAND && tx_cmd_ready) || (state==BYTES && tx_byte_ready && !tx_byte_last));
    assign lease_ram_read_index=state==COMMAND ? 10'd0 : tx_index[9:0]+1'b1;
    assign tx_byte_data=LEASE_FROM_RAM ? lease_ram_read_data :
        current_kind==K_DATA ? lease_frame[tx_index*8+:8] : control_bytes[tx_index*8+:8];
    assign tx_byte_last=tx_index==current_n-1;
    assign tx_fault_ready=aresetn;
    assign tx_cancel_valid=aresetn && state==CANCEL_REQ && issued && (!TX_ONLY || !physical_idle);
    assign tx_cancel_id=current_t;
    assign tx_cancel_generation=current_generation;
    assign tx_cancelled_ready=aresetn;
    assign rx_meta_ready=!TX_ONLY && aresetn && !rx_active && !discard_pending;
    assign rx_byte_ready=!TX_ONLY && aresetn && rx_active && !discard_pending;
    assign rx_discard_valid=!TX_ONLY && aresetn && discard_pending;
    assign rx_discard_id=TX_ONLY ? 32'b0 : rx_t;
    assign rx_discard_generation=TX_ONLY ? 32'b0 : rx_g;
    assign phy_resync_valid=!TX_ONLY && aresetn && state==RESYNC_REQ && physical_idle;
    assign release_valid=aresetn && state==RELEASE && physical_idle &&
        (TX_ONLY ? issued && done_seen && !tx_only_bad_reply : !issued);
    assign release_session=target_session;
    assign release_id=target_f;
    assign abandon_ready=aresetn && state==FAULT && !issued && physical_idle;

    task automatic begin_transaction(input logic [2:0] kind);
        logic [31:0] f,c;
        logic [15:0] n;
        begin
            f=(kind==K_SESSION || !session_confirmed)?32'b0:lease_id;
            n=(kind==K_SESSION || !session_confirmed)?16'b0:lease_length;
            c=(kind==K_SESSION || !session_confirmed)?32'b0:lease_crc;
            if(next_t==0)begin fault_pending<=1;state<=FAULT;end
            else begin
                current_kind<=kind;current_t<=next_t;current_generation<=generation;
                next_t<=(next_t==32'hffffffff) ? 32'b0 : next_t+1'b1;
                attempt_count<=attempt_count+1;
                target_session<=session_q;target_f<=f;target_n<=n;target_crc<=c;
                current_n<=kind==K_DATA?n:16'd32;tx_index<=0;issued<=0;prefetched<=0;
                done_seen<=0;done_failed<=0;rx_done<=0;rx_have_ack<=0;cancel_seen<=0;
                ack_bytes<='0;rx_crc<=32'hffffffff;timer<=0;
                if(kind==K_DATA)state<=COMMAND;
                else begin
                    control_bytes<=v3_control({5'b0,kind},session_q,f,n,c);
                    ctrl_index<=0;control_crc<=32'hffffffff;state<=CTRL_CRC;
                end
            end
        end
    endtask
    // Events use only keys actually associated with this PHY transaction/reply.
    always_comb begin
        owner_event_valid='0;owner_event_data='0;
        if(aresetn && tx_start && issued)begin
            owner_event_valid[2]=1;
            owner_event_data[2*384+:384]=v3_event(target_f!=0?lease_frame[224+:32]:32'b0,
                target_f!=0?lease_frame[192+:32]:32'b0,target_f,current_t,0,{29'b0,current_kind},current_n,4,
                target_f!=0?8'h7f:8'h78,0,target_session,current_generation,3);
        end
        if(aresetn && tx_done_pulse)begin
            owner_event_valid[3]=1;
            owner_event_data[3*384+:384]=v3_event(matching_done && target_f!=0?lease_frame[224+:32]:32'b0,
                matching_done && target_f!=0?lease_frame[192+:32]:32'b0,matching_done?target_f:32'b0,
                tx_done_id,{24'b0,tx_done_status},{31'b0,!matching_done},tx_done_clocked_length,
                tx_done_status==3?8'd6:tx_done_status!=0?8'd7:8'd5,matching_done && target_f!=0?8'h7f:8'h78,
                0,matching_done?target_session:64'b0,tx_done_generation,matching_done?8'd3:8'd2);
        end
        if(aresetn && state==PARSE)begin
            owner_event_valid[4]=1;
            owner_event_data[4*384+:384]=v3_event(0,0,ack_format?ack_f:32'b0,current_t,
                ack_format?{24'b0,ack_status}:32'hffffffff,ack_format?{16'b0,ack_detail}:32'h80000001,
                ack_format?ack_n:rx_expected,ack_positive && target_f!=0?8'd9:ack_format && ack_target?8'd8:8'd10,
                ack_format?8'h7c:8'h78,0,ack_format?ack_s:64'b0,current_generation,ack_format?8'd3:8'd2);
        end
    end
    always_ff @(posedge aclk)begin
        if(!aresetn)begin
            state<=IDLE;current_kind<=0;session_q<=0;target_session<=0;next_t<=1;current_t<=0;
            current_generation<=0;generation<=0;target_f<=0;target_crc<=0;target_n<=0;current_n<=0;
            tx_index<=0;ctrl_index<=0;control_bytes<='0;ack_bytes<='0;control_crc<=32'hffffffff;rx_crc<=32'hffffffff;
            provisioned<=0;ever_confirmed<=0;session_confirmed<=0;peer_lost<=0;fault_pending<=0;
            issued<=0;prefetched<=0;done_seen<=0;done_failed<=0;rx_done<=0;cancel_seen<=0;
            rx_active<=0;rx_match<=0;rx_protocol_ok<=0;rx_have_ack<=0;discard_pending<=0;
            rx_t<=0;rx_g<=0;rx_expected<=0;rx_index<=0;timer<=0;poll_count<=0;retry_count<=0;delay_count<=0;
            release_status<=0;release_detail<=0;attempt_count<=0;error_count<=0;
        end else if(TX_ONLY)begin
            if((enable || wire_active) && tx_only_sending)timer<=timer_inc;
            case(state)
                IDLE:begin
                    timer<=0;
                    if(enable && !session_load && session_confirmed && !fault_pending && physical_idle && lease_valid)begin
                        if(lease_session==session_q)begin_transaction(K_DATA);
                        else begin fault_pending<=1;state<=FAULT;error_count<=error_count+1;end
                    end
                end
                COMMAND:if(tx_cmd_ready)begin issued<=1;tx_index<=0;state<=BYTES;timer<=0;end
                BYTES:if(tx_byte_ready)begin
                    if(tx_byte_last)begin prefetched<=1;state<=WAIT_END;timer<=0;end
                    else tx_index<=tx_index+1;
                end
                WAIT_END:begin
                    if(tx_only_done)done_seen<=1;
                    if(tx_only_drained)begin
                        release_status<=8'd0;release_detail<=16'd0;state<=RELEASE;
                    end
                end
                RELEASE:if(release_valid && release_ready)begin issued<=0;state<=IDLE;end
                CANCEL_REQ,CANCEL_WAIT:begin
                    if(physical_idle)begin issued<=0;state<=FAULT;end
                    else if(tx_cancel_valid && tx_cancel_ready)state<=CANCEL_WAIT;
                end
                FAULT:begin end // Preserve the lease for explicit abandon or a coordinated reset.
                default:begin fault_pending<=1;state<=FAULT;end
            endcase
            // A fault or cancel report takes precedence even when a done pulse is present.
            if(((tx_only_sending || state==RELEASE) && tx_only_bad_reply) || tx_only_timeout)begin
                fault_pending<=1;error_count<=error_count+1;state<=CANCEL_REQ;timer<=0;
            end
            if(session_load && controller_empty && local_session_known && session_id!=0)begin
                session_q<=session_id;session_confirmed<=1;fault_pending<=0;
                generation<=generation+1;next_t<=1;state<=IDLE;
            end
        end else begin
            if((enable || wire_active || rx_active) && state!=IDLE && state!=FAULT)timer<=timer_inc;
            if(rx_meta_valid && rx_meta_ready)begin
                rx_t<=rx_transfer_id;rx_g<=rx_generation;rx_expected<=rx_length;rx_index<=0;
                rx_match<=matching_meta;rx_protocol_ok<=matching_meta && rx_status<=3;rx_active<=rx_length!=0;
                rx_crc<=32'hffffffff;ack_bytes<='0;rx_have_ack<=0;
                if(matching_meta && rx_length==0)rx_done<=1;
                if(!matching_meta)error_count<=error_count+1;
                if(rx_length>V3_MAX_BYTES)begin discard_pending<=1;rx_active<=0;end
            end
            if(rx_byte_valid && rx_byte_ready)begin
                if(rx_index<32)ack_bytes[rx_index*8+:8]<=rx_byte_data;
                if(rx_index<28)rx_crc<=v3_crc_byte(rx_crc,rx_byte_data);
                rx_index<=rx_index+1;
                if(rx_byte_last || rx_index==rx_expected-1)begin
                    rx_active<=0;
                    if(rx_match)begin
                        rx_done<=1;rx_have_ack<=rx_expected>=32;
                        if(rx_byte_last!=(rx_index==rx_expected-1))begin
                            rx_protocol_ok<=0;error_count<=error_count+1;
                            if(!rx_byte_last)discard_pending<=1;
                        end
                    end
                end
            end
            if(discard_pending && rx_discard_ready)begin
                discard_pending<=0;rx_active<=0;rx_protocol_ok<=0;rx_have_ack<=0;
                if(rx_match)rx_done<=1;
            end
            if(tx_done_pulse)begin
                if(matching_done && prefetched && tx_done_wire_quiescent && !wire_active && !done_seen)begin
                    done_seen<=1;done_failed<=tx_done_status!=0 || tx_done_clocked_length!=current_n;
                end else error_count<=error_count+1;
            end
            if(tx_cancelled_valid)begin
                if(matching_cancel)cancel_seen<=1;else error_count<=error_count+1;
            end
            case(state)
                IDLE:begin
                    timer<=0;
                    if(enable && provisioned && physical_idle)begin
                        if(!session_confirmed && !fault_pending)begin_transaction(K_SESSION);
                        else if(session_confirmed && lease_valid)begin
                            if(lease_session!=session_q)begin fault_pending<=1;state<=FAULT;end
                            else begin poll_count<=0;retry_count<=0;begin_transaction(K_PREPARE);end
                        end
                    end
                end
                CTRL_CRC:begin
                    control_crc<=v3_crc_byte(control_crc,control_bytes[ctrl_index*8+:8]);
                    if(ctrl_index==27)begin
                        control_bytes[224+:32]<=~v3_crc_byte(control_crc,control_bytes[ctrl_index*8+:8]);
                        state<=COMMAND;timer<=0;
                    end else ctrl_index<=ctrl_index+1;
                end
                COMMAND:begin
                    if(tx_cmd_ready)begin issued<=1;tx_index<=0;state<=BYTES;timer<=0;end
                    else if(timer>=LINK_TIMEOUT_CYCLES)begin state<=CANCEL_REQ;end
                end
                BYTES:begin
                    if(tx_byte_ready)begin
                        if(tx_byte_last)begin prefetched<=1;state<=WAIT_END;timer<=0;end
                        else tx_index<=tx_index+1;
                    end
                    if(timer>=LINK_TIMEOUT_CYCLES)state<=CANCEL_REQ;
                end
                WAIT_END:begin
                    if(done_seen && rx_done && physical_idle)begin issued<=0;state<=PARSE;timer<=0;end
                    else if(timer>=LINK_TIMEOUT_CYCLES)begin
                        if(rx_active)discard_pending<=1;
                        state<=CANCEL_REQ;
                    end
                end
                PARSE:begin
                    timer<=0;
                    if(current_kind==K_SESSION)begin delay_count<=0;state<=DELAY_POLL;end
                    else if(ack_positive)begin
                        if(target_f==0)begin
                            session_confirmed<=1;ever_confirmed<=1;fault_pending<=0;peer_lost<=0;retry_count<=0;state<=IDLE;
                        end else begin release_status<=ack_status;release_detail<=ack_detail;state<=RELEASE;end
                    end else if(ack_session_lost)begin
                        peer_lost<=1;session_confirmed<=0;fault_pending<=1;state<=FAULT;
                    end else if(done_failed)begin state<=RESYNC_REQ;end
                    else if(current_kind==K_PREPARE)begin_transaction(K_DATA);
                    else if(current_kind==K_DATA)begin poll_count<=0;delay_count<=0;state<=DELAY_POLL;end
                    else if(ack_format && ack_target && ack_status==ACK_REJECT)begin
                        if(ack_detail==NOT_APPLIED && session_confirmed)begin
                            if(retry_count>=RETRY_LIMIT)begin fault_pending<=1;state<=FAULT;end
                            else begin retry_count<=retry_count_inc;begin_transaction(K_PREPARE);end
                        end
                        else begin fault_pending<=1;state<=FAULT;end
                    end else begin
                        if(!ack_format || !ack_target)error_count<=error_count+1;
                        if(poll_count_inc>=ACK_POLL_LIMIT)begin poll_count<=0;state<=RESYNC_REQ;end
                        else begin poll_count<=poll_count_inc;delay_count<=0;state<=DELAY_POLL;end
                    end
                end
                DELAY_POLL:if(enable && physical_idle)begin
                    if(delay_count>=POLL_INTERVAL_CYCLES)begin_transaction(K_POLL);
                    else delay_count<=delay_count_inc;
                end
                CANCEL_REQ:begin
                    if(!issued && physical_idle)begin state<=RESYNC_REQ;timer<=0;end
                    else if(tx_cancel_valid && tx_cancel_ready)begin state<=CANCEL_WAIT;timer<=0;end
                    else if(physical_idle)begin issued<=0;state<=RESYNC_REQ;timer<=0;end
                end
                CANCEL_WAIT:begin
                    if(cancel_seen && physical_idle)begin issued<=0;state<=RESYNC_REQ;timer<=0;end
                    else if(timer>=LINK_TIMEOUT_CYCLES && physical_idle)begin
                        issued<=0;state<=RESYNC_REQ;timer<=0;error_count<=error_count+1;
                    end
                end
                RESYNC_REQ:if(phy_resync_valid && phy_resync_ready)begin state<=RESYNC_WAIT;timer<=0;end
                RESYNC_WAIT:begin
                    if(phy_resync_done)begin
                        if(retry_count>=RETRY_LIMIT || generation==32'hffffffff)begin fault_pending<=1;state<=FAULT;end
                        else begin
                            generation<=generation+1;retry_count<=retry_count_inc;poll_count<=0;issued<=0;
                            delay_count<=0;state<=DELAY_POLL;
                        end
                    end else if(timer>=LINK_TIMEOUT_CYCLES)begin fault_pending<=1;state<=FAULT;end
                end
                RELEASE:if(release_valid && release_ready)begin retry_count<=0;poll_count<=0;state<=IDLE;end
                FAULT:begin
                    if(resume && !peer_lost && physical_idle)begin fault_pending<=0;state<=RESYNC_REQ;retry_count<=0;end
                end
                default:begin fault_pending<=1;state<=FAULT;end
            endcase
            // A prefetch fault has no fake wire completion. Cancel confirms stop.
            if(tx_fault_valid && tx_fault_ready)begin
                if(matching_fault)begin state<=CANCEL_REQ;timer<=0;end
                else error_count<=error_count+1;
            end
            if(session_load && controller_empty)begin
                session_q<=session_id;provisioned<=1;session_confirmed<=0;ever_confirmed<=0;peer_lost<=0;fault_pending<=0;
                generation<=generation+1;next_t<=1;issued<=0;retry_count<=0;poll_count<=0;state<=IDLE;
            end
        end
    end
endmodule

// Combinational modulo-32 increment; all original registers and priorities remain.
module packet_dsp_increment(input wire clk,input wire [31:0] value,output wire [31:0] next_value);
    wire [47:0] p;
    DSP48E1 #(.AREG(0),.ACASCREG(0),.BREG(0),.BCASCREG(0),.CREG(0),
        .DREG(0),.ADREG(0),.MREG(0),.PREG(0),.ALUMODEREG(0),.OPMODEREG(0),
        .CARRYINREG(0),.CARRYINSELREG(0),.INMODEREG(0),
        .USE_MULT("NONE"),.USE_DPORT("FALSE"),.USE_SIMD("ONE48")) inc (
        .CLK(clk),.A({16'b0,value[31:18]}),.B(value[17:0]),.C(48'd1),.D(25'b0),
        .ACIN(30'b0),.BCIN(18'b0),.PCIN(48'b0),.MULTSIGNIN(1'b0),
        .OPMODE(7'b0110011),.ALUMODE(4'b0000),.INMODE(5'b00000),
        .CARRYIN(1'b0),.CARRYINSEL(3'b000),.CARRYCASCIN(1'b0),
        .CEA1(1'b0),.CEA2(1'b0),.CEB1(1'b0),.CEB2(1'b0),.CEC(1'b0),.CED(1'b0),
        .CEAD(1'b0),.CEALUMODE(1'b0),.CECTRL(1'b0),.CEINMODE(1'b0),
        .CECARRYIN(1'b0),.CEM(1'b0),.CEP(1'b0),
        .RSTA(1'b0),.RSTB(1'b0),.RSTC(1'b0),.RSTD(1'b0),.RSTM(1'b0),.RSTP(1'b0),
        .RSTALLCARRYIN(1'b0),.RSTALUMODE(1'b0),.RSTCTRL(1'b0),.RSTINMODE(1'b0),
        .P(p));
    assign next_value=p[31:0];
endmodule
