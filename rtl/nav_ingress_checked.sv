`timescale 1ns/1ps
// Additional bounded ingress. Existing sensor FIFO depths are unchanged.
module nav_ingress_checked #(
    parameter integer DEPTH=16
)(
    input wire aclk,aresetn,enable,
    input wire [1023:0] s_data,
    input wire [127:0] s_keep,
    input wire [7:0] s_source,
    input wire s_valid,s_last,
    output wire s_ready,
    input wire [3:0] pop,
    output wire [3:0] head_valid,
    output wire [3:0] head_format_valid,head_sample_valid,
    output wire [255:0] head_source_ticks,
    output wire [63:0] head_baro_acquisition,
    output wire [4095:0] head_data,
    output wire [511:0] head_keep,
    output wire [3:0] head_last,
    output wire [127:0] levels,
    output logic [127:0] accepted_counts,popped_counts,blocked_cycles,
    output logic [31:0] unknown_source_count
);
    import sensor_hub_pkg::*;
    localparam integer AW=DEPTH>1?$clog2(DEPTH):1;
    logic [AW-1:0] rd[0:3],wr[0:3];
    logic [31:0] count[0:3];
    wire known=s_source>=1 && s_source<=4;
    wire [1:0] index=s_source[1:0]-1'b1;
    wire [3:0] lane_room;
    assign s_ready=aresetn && enable && (!known || lane_room[index]);
    wire take=s_valid && s_ready;
    // Keep the padding reduction local to short groups across the stream buffer.
    (* keep="true" *) wire [15:0] padding_zero;
    for(genvar chunk=0;chunk<16;chunk++)begin : payload_padding
        assign padding_zero[chunk]=s_data[512+chunk*32+:32]==32'b0;
    end
    for(genvar g=0;g<4;g++)begin:lane
        // Each lane is one independent asynchronous-read memory bank.
        (* ram_style="distributed" *) logic [1154:0] records[0:DEPTH-1];
        wire local_room=(count[g]<DEPTH) || pop[g];
        assign lane_room[g]=local_room;
        logic push;
        // Exact known IDs use only their selected lane. Unknown/other IDs retain the original expression.
        always_comb begin
            case(s_source)
                8'd1:push=(g==0) && aresetn && enable && s_valid && local_room;
                8'd2:push=(g==1) && aresetn && enable && s_valid && local_room;
                8'd3:push=(g==2) && aresetn && enable && s_valid && local_room;
                8'd4:push=(g==3) && aresetn && enable && s_valid && local_room;
                default:push=take && known && index==g;
            endcase
        end
        wire incoming_format=format_ok(8'(g+1),{512'b0,s_data[511:0]},s_keep,s_last) &&
            (g==1 || (&padding_zero));
        wire incoming_sample=incoming_format && native_valid(8'(g+1),s_data);
        wire remove=pop[g] && count[g]!=0;
        // Compute both complete32-bit results before late push/remove selection.
        (* keep="true" *) wire [31:0] count_increment=count[g]+1;
        (* keep="true" *) wire [31:0] count_decrement=count[g]-1;
        assign head_valid[g]=count[g]!=0;
        // Read the fixed wrapped successor before the late pop/remove selection.
        (* keep="true" *) wire [AW-1:0] peek_rd=rd[g]==DEPTH-1 ? '0 : rd[g]+1'b1;
        // This final pointer is used only for write-bypass identity, never as a RAM read address.
        // Preserve the original procedural update, including if(X) taking the false branch.
        logic [AW-1:0] next_rd;
        always_comb begin
            next_rd=rd[g];
            if(!aresetn)next_rd='0;
            else if(remove)next_rd=peek_rd;
        end
        // The payload bank keeps its original single asynchronous head read.
        // Only narrow timestamp/validity fields are stored in this companion bank.
        localparam integer META_WIDTH=g==3 ? 130 : 66;
        (* ram_style="distributed" *) logic [META_WIDTH-1:0] meta_records[0:DEPTH-1];
        wire [META_WIDTH-1:0] incoming_meta;
        if(g==3)begin:baro_meta_input
            assign incoming_meta={s_data[255:192],incoming_format,incoming_sample,source_timestamp(8'(g+1),s_data)};
        end else begin:other_meta_input
            assign incoming_meta={incoming_format,incoming_sample,source_timestamp(8'(g+1),s_data)};
        end
        // One read address: reset retains word0; otherwise fixed successor, never late remove.
        // Procedural if intentionally preserves the original reset-X/Z false branch.
        logic [AW-1:0] meta_read_addr;
        always_comb begin
            meta_read_addr=peek_rd;
            if(!aresetn)meta_read_addr='0;
        end
        wire [META_WIDTH-1:0] peek_meta=meta_records[meta_read_addr];
        // Pointer identity is ready before the late remove decision.
        (* keep="true" *) wire head_write_current=(wr[g]<DEPTH) && (wr[g]==rd[g]);
        (* keep="true" *) wire head_write_peek=(wr[g]<DEPTH) && (wr[g]==peek_rd);
        logic [65:0] head_meta_q;
        // 4*(64 timestamp + 2 validity) + BARO64 = exactly328 metadata FF bits.
        // Keep the current metadata when the head is unchanged. Reset reads retained RAM0.
        always_ff @(posedge aclk)begin
            if(!aresetn)
                head_meta_q<=peek_meta[65:0];
            else if(remove)begin
                head_meta_q<=peek_meta[65:0];
                // Same-edge valid write retains priority, using the precomputed successor identity.
                if(aresetn && push)begin
                    if(head_write_peek)
                        head_meta_q<={incoming_format,incoming_sample,source_timestamp(8'(g+1),s_data)};
                end
            end else begin
                // if(remove) with X/Z takes this original false branch and retains rd.
                if(aresetn && push)begin
                    if(head_write_current)
                        head_meta_q<={incoming_format,incoming_sample,source_timestamp(8'(g+1),s_data)};
                end
            end
        end
        assign {head_format_valid[g],head_sample_valid[g],head_source_ticks[g*64+:64]}=head_meta_q;
        if(g==3)begin:baro_meta
            logic [63:0] acquisition_q;
            always_ff @(posedge aclk)begin
                if(!aresetn)acquisition_q<=peek_meta[66+:64];
                else if(remove)begin
                    acquisition_q<=peek_meta[66+:64];
                    if(aresetn && push)begin
                        if(head_write_peek)acquisition_q<=s_data[255:192];
                    end
                end else begin
                    if(aresetn && push)begin
                        if(head_write_current)acquisition_q<=s_data[255:192];
                    end
                end
            end
            assign head_baro_acquisition=acquisition_q;
        end
        assign {head_data[g*1024+:1024],head_keep[g*128+:128],head_last[g]}=records[rd[g]][1152:0];
        assign levels[g*32+:32]=count[g];
        always_ff @(posedge aclk)begin
            if(aresetn && push)begin
                records[wr[g]]<={incoming_format,incoming_sample,s_data,s_keep,s_last};
                meta_records[wr[g]]<=incoming_meta;
            end
        end
        always_ff @(posedge aclk)begin
            if(!aresetn)begin
                rd[g]<=0;wr[g]<=0;count[g]<=0;
                accepted_counts[g*32+:32]<=0;popped_counts[g*32+:32]<=0;blocked_cycles[g*32+:32]<=0;
            end else begin
                if(push)begin
                    wr[g]<=wr[g]==DEPTH-1 ? '0 : wr[g]+1'b1;
                    accepted_counts[g*32+:32]<=accepted_counts[g*32+:32]+1;
                end
                if(remove)begin
                    rd[g]<=rd[g]==DEPTH-1 ? '0 : rd[g]+1'b1;
                    popped_counts[g*32+:32]<=popped_counts[g*32+:32]+1;
                end
                case({push,remove})
                    2'b10:count[g]<=count_increment;
                    2'b01:count[g]<=count_decrement;
                    default:;
                endcase
                if(enable && s_valid && known && index==g && !s_ready)
                    blocked_cycles[g*32+:32]<=blocked_cycles[g*32+:32]+1;
            end
        end
    end
    always_ff @(posedge aclk)begin
        if(!aresetn)unknown_source_count<=0;
        else if(take && !known)unknown_source_count<=unknown_source_count+1;
    end
    initial if(DEPTH<1)$fatal(1,"NAV_INGRESS_DEPTH");
endmodule

// Isolate the sensor HUB from combinational admission and fault decisions.
// Popping changes only the read pointer, so it never rewrites the wide payload.
module nav_ingress_stream_cut #(parameter int PAYLOAD_WIDTH=1161)(
    input wire aclk,aresetn,
    input wire [PAYLOAD_WIDTH-1:0] s_payload,
    input wire s_valid,
    output wire s_ready,
    output wire [PAYLOAD_WIDTH-1:0] m_payload,
    output wire m_valid,
    input wire m_ready
);
    logic [PAYLOAD_WIDTH-1:0] slots[0:1];
    logic read_slot,write_slot;
    logic [1:0] occupied;
    assign s_ready=aresetn && occupied<2;
    assign m_valid=aresetn && occupied!=0;
    assign m_payload=slots[read_slot];
    wire push=s_ready && (s_valid===1'b1);
    wire pop=m_valid && (m_ready===1'b1);

    always_ff @(posedge aclk)begin
        if(!aresetn)begin
            occupied<=0;read_slot<=0;write_slot<=0;
        end else begin
            if(push)begin slots[write_slot]<=s_payload;write_slot<=~write_slot;end
            if(pop)read_slot<=~read_slot;
            case({push,pop})
                2'b10:occupied<=occupied+1'b1;
                2'b01:occupied<=occupied-1'b1;
                default:;
            endcase
        end
    end
endmodule
