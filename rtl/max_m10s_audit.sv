`timescale 1ns/1ps
// Read-only discovery by default. Opt-in 10 Hz profile uses RAM VALSET only,
// checks ACK and every value, changes FPGA baud after a wire-drain guard,
// then repeats the RAM audit. A failure is latched until reset.
module max_m10s_audit #(
    parameter int CLK_HZ=100_000_000,
    parameter int BOOT_CYCLES=20_000_000,
    parameter int RESPONSE_CYCLES=150_000_000,
    parameter int POLL_CYCLES=100_000_000,
    parameter bit PROFILE_10HZ=0,
    parameter int BAUD_SETTLE_CYCLES=CLK_HZ/20
)(
    input logic clk,resetn,
    output wire baud_valid,
    output logic [15:0] baud_divisor,
    input logic baud_ready,baud_done,
    output logic parser_clear,
    output logic tx_start,
    output logic [7:0] tx_class,tx_id,
    output logic [15:0] tx_len,
    output logic [127:0] tx_payload,
    input logic tx_busy,tx_done,
    input logic packet_valid,
    input logic [7:0] packet_class,packet_id,
    input logic [15:0] packet_len,
    input logic [4095:0] packet_payload,
    output logic link_found,audit_complete,
    output logic [31:0] detected_baud,scan_count,query_timeouts,
    output logic [319:0] version_text,
    output logic [239:0] firmware_text,protocol_text,
    output logic [767:0] config_values,
    output logic [23:0] config_valid,
    output logic [7:0] profile_status,profile_step,profile_error,
    output logic cfg_event,
    output logic [4:0] cfg_event_index,
    output logic [31:0] cfg_event_value,
    output logic cfg_event_ok
);
    import max_m10s_pkg::*;
    typedef enum logic [4:0] {BOOT,BAUD,BAUD_WAIT,MON_SEND,MON_TX,MON_WAIT,
        CFG_SEND,CFG_TX,CFG_WAIT,RUN_WAIT,PVT_SEND,PVT_TX,SAT_SEND,SAT_TX,
        SET_SEND,SET_TX,SET_ACK,SET_DRAIN,SET_BAUD,SET_BAUD_WAIT,
        VERIFY_SEND,VERIFY_TX,VERIFY_WAIT,PROFILE_FAIL} state_t;
    state_t state;
    logic [1:0] scan_index;
    logic [4:0] query_index;
    logic [31:0] timer;
    logic [31:0] last_pvt_age;
    logic [2:0] sat_divider;
    logic [31:0] silence;
    logic configured_once;
    function automatic [32:0] desired_value(input logic [31:0] key);
        desired_value=0;
        for(int i=0;i<PROFILE_COUNT;i++)
            if(profile_key(i)==key) desired_value={1'b1,profile_value(i)};
    endfunction
    // Elaboration-time composition of the two constant key tables. Runtime
    // selection uses the five-bit query index directly instead of decoding a
    // 32-bit cfg_key result through seventeen profile-key comparisons again.
    // The original desired_value function still defines duplicate-key priority.
    function automatic [32:0] desired_query_value(input logic [4:0] query);
        case(query)
          5'd0:desired_query_value=desired_value(cfg_key(0));
          5'd1:desired_query_value=desired_value(cfg_key(1));
          5'd2:desired_query_value=desired_value(cfg_key(2));
          5'd3:desired_query_value=desired_value(cfg_key(3));
          5'd4:desired_query_value=desired_value(cfg_key(4));
          5'd5:desired_query_value=desired_value(cfg_key(5));
          5'd6:desired_query_value=desired_value(cfg_key(6));
          5'd7:desired_query_value=desired_value(cfg_key(7));
          5'd8:desired_query_value=desired_value(cfg_key(8));
          5'd9:desired_query_value=desired_value(cfg_key(9));
          5'd10:desired_query_value=desired_value(cfg_key(10));
          5'd11:desired_query_value=desired_value(cfg_key(11));
          5'd12:desired_query_value=desired_value(cfg_key(12));
          5'd13:desired_query_value=desired_value(cfg_key(13));
          5'd14:desired_query_value=desired_value(cfg_key(14));
          5'd15:desired_query_value=desired_value(cfg_key(15));
          5'd16:desired_query_value=desired_value(cfg_key(16));
          5'd17:desired_query_value=desired_value(cfg_key(17));
          5'd18:desired_query_value=desired_value(cfg_key(18));
          5'd19:desired_query_value=desired_value(cfg_key(19));
          5'd20:desired_query_value=desired_value(cfg_key(20));
          5'd21:desired_query_value=desired_value(cfg_key(21));
          5'd22:desired_query_value=desired_value(cfg_key(22));
          5'd23:desired_query_value=desired_value(cfg_key(23));
          5'd24:desired_query_value=desired_value(cfg_key(24));
          5'd25:desired_query_value=desired_value(cfg_key(25));
          5'd26:desired_query_value=desired_value(cfg_key(26));
          5'd27:desired_query_value=desired_value(cfg_key(27));
          5'd28:desired_query_value=desired_value(cfg_key(28));
          5'd29:desired_query_value=desired_value(cfg_key(29));
          5'd30:desired_query_value=desired_value(cfg_key(30));
          5'd31:desired_query_value=desired_value(cfg_key(31));
          default:desired_query_value=0;
        endcase
    endfunction
    function automatic [31:0] reply_value(input int size);
        case(size)
          1:reply_value={24'd0,packet_payload[64+:8]};
          2:reply_value={16'd0,packet_payload[64+:16]};
          default:reply_value=packet_payload[64+:32];
        endcase
    endfunction
    wire [31:0] active_key=profile_key(int'(profile_step));
    wire [32:0] audit_target=desired_query_value(query_index);
    wire set_ack=packet_valid && packet_class==5 && packet_id==1 && packet_len==2 && packet_payload[15:0]==16'h8a06;
    wire set_nak=packet_valid && packet_class==5 && packet_id==0 && packet_len==2 && packet_payload[15:0]==16'h8a06;
    wire verify_reply=packet_valid && packet_class==6 && packet_id==8'h8b &&
        packet_len==8+cfg_size(active_key) && packet_payload[31:0]==32'h00000001 &&
        packet_payload[63:32]==active_key;
    wire mon_ok=packet_valid && packet_class==10 && packet_id==4 && packet_len>=40;
    wire pvt_ok=packet_valid && packet_class==1 && packet_id==7 && packet_len==92;
    wire cfg_reply=packet_valid && packet_class==6 && packet_id==8'h8b &&
        packet_len==8+cfg_size(cfg_key(query_index)) && packet_payload[31:0]==32'h00000001 &&
        packet_payload[63:32]==cfg_key(query_index);
    wire cfg_nak=packet_valid && packet_class==5 && packet_id==0 && packet_len==2 && packet_payload[15:0]==16'h8b06;
    // MON-VER has at most fifteen complete 30-byte extension records here.
    // A balanced, right-priority tree keeps the original last-match-wins rule
    // and the same publication clock, without a fifteen-deep priority chain.
    wire [31:1] mon_fw_hit,mon_protocol_hit;
    // A selected record necessarily contains its exact 6/8-byte prefix.
    // Select only the variable tails; reconstruct each constant prefix once
    // at publication. The four-level tree and its X/last-match behavior stay
    // unchanged, but 112 prefix bits no longer traverse every data mux node.
    wire [191:0] mon_fw_tail[1:31];
    wire [175:0] mon_protocol_tail[1:31];
    function automatic [191:0] mon_select_fw_right(input logic right_hit,
        input logic [191:0] left_text,right_text);
        // Procedural if also preserves the old treatment of unknown matches.
        if(right_hit) mon_select_fw_right=right_text;
        else mon_select_fw_right=left_text;
    endfunction
    function automatic [175:0] mon_select_protocol_right(input logic right_hit,
        input logic [175:0] left_text,right_text);
        if(right_hit) mon_select_protocol_right=right_text;
        else mon_select_protocol_right=left_text;
    endfunction
    for(genvar k=0;k<16;k++) begin : g_mon_leaf
        if(k<15) begin : g_extension
            localparam int OFFSET=(40+k*30)*8;
            wire complete_extension=packet_len>=16'(40+(k+1)*30);
            assign mon_fw_hit[16+k]=complete_extension &&
                packet_payload[OFFSET+:48]==48'h3d5245565746;
            assign mon_protocol_hit[16+k]=complete_extension &&
                packet_payload[OFFSET+:64]==64'h3d524556544f5250;
            assign mon_fw_tail[16+k]=packet_payload[OFFSET+48+:192];
            assign mon_protocol_tail[16+k]=packet_payload[OFFSET+64+:176];
        end else begin : g_padding
            assign mon_fw_hit[16+k]=1'b0;
            assign mon_protocol_hit[16+k]=1'b0;
            assign mon_fw_tail[16+k]=192'd0;
            assign mon_protocol_tail[16+k]=176'd0;
        end
    end
    for(genvar n=1;n<16;n++) begin : g_mon_select
        assign mon_fw_hit[n]=mon_fw_hit[2*n] | mon_fw_hit[2*n+1];
        assign mon_protocol_hit[n]=mon_protocol_hit[2*n] | mon_protocol_hit[2*n+1];
        assign mon_fw_tail[n]=mon_select_fw_right(mon_fw_hit[2*n+1],
            mon_fw_tail[2*n],mon_fw_tail[2*n+1]);
        assign mon_protocol_tail[n]=mon_select_protocol_right(mon_protocol_hit[2*n+1],
            mon_protocol_tail[2*n],mon_protocol_tail[2*n+1]);
    end
    assign baud_valid=resetn && (state==BAUD || state==SET_BAUD);
    always_comb begin
        if(state==SET_BAUD || state==SET_BAUD_WAIT)
            baud_divisor=16'((CLK_HZ+230400*8)/(230400*16));
        else case(scan_index)
          0:baud_divisor=16'((CLK_HZ+9600*8)/(9600*16));
          1:baud_divisor=16'((CLK_HZ+38400*8)/(38400*16));
          default:baud_divisor=16'((CLK_HZ+230400*8)/(230400*16));
        endcase
    end
    task automatic send_poll(input logic [7:0] c,input logic [7:0] i);
        begin tx_class<=c;tx_id<=i;tx_len<=0;tx_payload<=0;tx_start<=1;end
    endtask
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=BOOT;timer<=0;scan_index<=0;query_index<=0;tx_start<=0;tx_class<=0;tx_id<=0;
            tx_len<=0;tx_payload<=0;parser_clear<=0;link_found<=0;audit_complete<=0;
            detected_baud<=0;scan_count<=0;query_timeouts<=0;version_text<=0;firmware_text<=0;protocol_text<=0;config_values<=0;
            config_valid<=0;cfg_event<=0;cfg_event_index<=0;cfg_event_value<=0;cfg_event_ok<=0;
            profile_status<=PROFILE_10HZ?8'd1:8'd0;profile_step<=0;profile_error<=0;configured_once<=0;
            last_pvt_age<=32'hffffffff;sat_divider<=4;silence<=0;
        end else begin
            tx_start<=0;parser_clear<=0;cfg_event<=0;
            if(packet_valid) silence<=0;else if(silence<CLK_HZ*10) silence<=silence+1;
            if(pvt_ok) last_pvt_age<=0;
            else if(last_pvt_age!=32'hffffffff) last_pvt_age<=last_pvt_age+1;
            case(state)
              BOOT: if(timer>=BOOT_CYCLES-1) begin timer<=0;state<=BAUD;end else timer<=timer+1;
              BAUD: if(baud_ready) begin parser_clear<=1;state<=BAUD_WAIT;end
              BAUD_WAIT: if(baud_done) begin timer<=0;state<=MON_SEND;end
              MON_SEND: if(!tx_busy) begin send_poll(10,4);state<=MON_TX;scan_count<=scan_count+1;end
              MON_TX: if(tx_done) begin timer<=0;state<=MON_WAIT;end
              MON_WAIT: if(mon_ok) begin
                  link_found<=1;version_text<=packet_payload[319:0];query_index<=0;state<=CFG_SEND;
                  firmware_text<=0;protocol_text<=0;
                  if(mon_fw_hit[1]) firmware_text<={mon_fw_tail[1],48'h3d5245565746};
                  if(mon_protocol_hit[1]) protocol_text<={mon_protocol_tail[1],64'h3d524556544f5250};
                  case(scan_index) 0:detected_baud<=9600;1:detected_baud<=38400;default:detected_baud<=230400;endcase
              end else if(timer>=RESPONSE_CYCLES-1) begin
                  scan_index<=scan_index==2?0:scan_index+1'b1;state<=BAUD;timer<=0;
              end else timer<=timer+1;
              CFG_SEND: if(!tx_busy) begin
                  tx_class<=6;tx_id<=8'h8b;tx_len<=8;
                  tx_payload<={64'd0,cfg_key(query_index),32'd0};tx_start<=1;state<=CFG_TX;
              end
              CFG_TX: if(tx_done) begin timer<=0;state<=CFG_WAIT;end
              CFG_WAIT: if(cfg_reply || cfg_nak || timer>=RESPONSE_CYCLES-1) begin
                  cfg_event<=1;cfg_event_index<=query_index;cfg_event_ok<=cfg_reply;cfg_event_value<=0;
                  if(cfg_reply) begin
                      config_valid[query_index]<=1;
                      case(cfg_size(cfg_key(query_index)))
                        1:begin config_values[query_index*32+:32]<={24'd0,packet_payload[64+:8]};cfg_event_value<={24'd0,packet_payload[64+:8]};end
                        2:begin config_values[query_index*32+:32]<={16'd0,packet_payload[64+:16]};cfg_event_value<={16'd0,packet_payload[64+:16]};end
                        default:begin config_values[query_index*32+:32]<=packet_payload[64+:32];cfg_event_value<=packet_payload[64+:32];end
                      endcase
                  end else query_timeouts<=query_timeouts+1;
                  if(PROFILE_10HZ && configured_once && audit_target[32] &&
                     (!cfg_reply || reply_value(cfg_size(cfg_key(query_index)))!=audit_target[31:0])) begin
                      profile_status<=4;profile_error<=4;state<=PROFILE_FAIL;
                  end else if(query_index==CFG_COUNT-1) begin
                      timer<=0;
                      if(PROFILE_10HZ && !configured_once) begin
                          profile_status<=2;profile_step<=0;state<=SET_SEND;
                      end else begin
                          audit_complete<=1;if(PROFILE_10HZ) profile_status<=3;state<=PVT_SEND;
                      end
                  end else begin query_index<=query_index+1;state<=CFG_SEND;end
              end else timer<=timer+1;
              SET_SEND: if(!tx_busy) begin
                  tx_class<=6;tx_id<=8'h8a;tx_len<=16'(8+cfg_size(active_key));
                  tx_payload<=0;tx_payload[31:0]<=32'h00000100; // v0, RAM layer only
                  tx_payload[63:32]<=active_key;tx_payload[95:64]<=profile_value(int'(profile_step));
                  tx_start<=1;state<=SET_TX;
              end
              SET_TX:if(tx_done) begin timer<=0;state<=profile_step==15?SET_DRAIN:SET_ACK;end
              SET_ACK:if(set_nak || timer>=RESPONSE_CYCLES-1) begin
                  profile_status<=4;profile_error<=set_nak?1:2;state<=PROFILE_FAIL;
              end else if(set_ack) begin timer<=0;state<=VERIFY_SEND;end
              else timer<=timer+1;
              // The baud-write ACK may be emitted at either rate. Its acceptance
              // is established by VALGET at the NEW rate, not by assuming ACK timing.
              SET_DRAIN:if(set_nak) begin profile_status<=4;profile_error<=1;state<=PROFILE_FAIL;end
              else if(timer>=BAUD_SETTLE_CYCLES-1) begin timer<=0;state<=SET_BAUD;end
              else timer<=timer+1;
              SET_BAUD:if(baud_ready) begin parser_clear<=1;state<=SET_BAUD_WAIT;end
              SET_BAUD_WAIT:if(baud_done) begin detected_baud<=230400;scan_index<=2;state<=VERIFY_SEND;end
              VERIFY_SEND:if(!tx_busy) begin
                  tx_class<=6;tx_id<=8'h8b;tx_len<=8;
                  tx_payload<={64'd0,active_key,32'd0};tx_start<=1;state<=VERIFY_TX;
              end
              VERIFY_TX:if(tx_done) begin timer<=0;state<=VERIFY_WAIT;end
              VERIFY_WAIT:if(verify_reply || cfg_nak || timer>=RESPONSE_CYCLES-1) begin
                  if(!verify_reply || reply_value(cfg_size(active_key))!=profile_value(int'(profile_step))) begin
                      profile_status<=4;profile_error<=verify_reply?3:(cfg_nak?1:2);state<=PROFILE_FAIL;
                  end else if(profile_step==PROFILE_COUNT-1) begin
                      configured_once<=1;query_index<=0;config_valid<=0;state<=CFG_SEND;
                  end else begin profile_step<=profile_step+1;state<=SET_SEND;end
              end else timer<=timer+1;
              PROFILE_FAIL:begin audit_complete<=0;end
              RUN_WAIT: if(timer>=POLL_CYCLES-1) begin timer<=0;state<=PVT_SEND;end else timer<=timer+1;
              PVT_SEND: if(!tx_busy) begin
                  // Suppress extra PVT polls when a periodic message arrived recently.
                  if(!PROFILE_10HZ && last_pvt_age>=POLL_CYCLES/2) begin send_poll(1,7);state<=PVT_TX;end
                  else state<=SAT_SEND;
              end
              PVT_TX: if(tx_done) state<=SAT_SEND;
              SAT_SEND: if(!tx_busy) begin
                  if(sat_divider==4) begin send_poll(1,8'h35);state<=SAT_TX;sat_divider<=0;end
                  else begin sat_divider<=sat_divider+1;timer<=0;state<=RUN_WAIT;end
              end
              SAT_TX: if(tx_done) begin timer<=0;state<=RUN_WAIT;end
              default:state<=BOOT;
            endcase
            if(link_found && state==RUN_WAIT && silence>=CLK_HZ*10) begin
                link_found<=0;audit_complete<=0;config_valid<=0;parser_clear<=1;state<=BAUD;timer<=0;
                configured_once<=0;profile_status<=PROFILE_10HZ?1:0;profile_step<=0;profile_error<=0;
            end
        end
    end
endmodule
