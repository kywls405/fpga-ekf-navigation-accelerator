`timescale 1ns/1ps
// Serialize one UBX packet, holding each byte stable until accepted.
module max_m10s_ubx_tx # (parameter int MAX_PAYLOAD=16)(
    input logic clk,resetn,start,
    input logic [7:0] msg_class,msg_id,
    input logic [15:0] msg_len,
    input logic [MAX_PAYLOAD*8-1:0] msg_payload,
    output wire busy,byte_valid,
    input logic byte_ready,
    output logic [7:0] byte_data,
    output logic done
);
    logic active;
    logic [15:0] pos,length;
    logic [7:0] cls,mid,ca,cb;
    logic [MAX_PAYLOAD*8-1:0] payload;
    assign busy=active;
    assign byte_valid=active && resetn;
    always_comb begin
        byte_data=0;
        case(pos)
          0:byte_data=8'hb5;1:byte_data=8'h62;2:byte_data=cls;3:byte_data=mid;
          4:byte_data=length[7:0];5:byte_data=length[15:8];
          default: if(pos<length+6) byte_data=payload[(pos-6)*8+:8];
                   else if(pos==length+6) byte_data=ca;else byte_data=cb;
        endcase
    end
    always_ff @(posedge clk) begin
        if(!resetn) begin active<=0;pos<=0;length<=0;cls<=0;mid<=0;payload<=0;ca<=0;cb<=0;done<=0;end
        else begin
            done<=0;
            if(!active) begin
                if(start && msg_len<=MAX_PAYLOAD) begin
                    active<=1;pos<=0;length<=msg_len;cls<=msg_class;mid<=msg_id;
                    payload<=msg_payload;ca<=0;cb<=0;
                end
            end else if(byte_ready) begin
                if(pos>=2 && pos<length+6) begin ca<=ca+byte_data;cb<=cb+ca+byte_data;end
                if(pos==length+7) begin active<=0;done<=1;end else pos<=pos+1;
            end
        end
    end
endmodule
