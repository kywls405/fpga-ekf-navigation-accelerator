`timescale 1ns/1ps
module bmp585_acquisition #(
    parameter int POWER_WAIT_CYCLES=500_000, RESET_WAIT_CYCLES=400_000,
        STANDBY_WAIT_CYCLES=300_000, SAMPLE_PERIOD_CYCLES=1_300_000,
        CONVERSION_TIMEOUT_CYCLES=1_000_000, NVM_TIMEOUT_CYCLES=300_000,
        RETRY_WAIT_CYCLES=1_000_000
)(
    input logic clk,resetn,enable,drdy_event,
    input logic [63:0] time_ticks,
    output logic req_valid,
    input logic req_ready,
    output logic [4:0] req_length,
    output logic [127:0] req_tx,
    input logic transport_done,
    input logic [7:0] transport_error,
    input logic [127:0] rx_bytes,
    output logic initialized,result_pulse,
    output wire busy,
    output logic [31:0] success_count,error_count,missed_slots,
    output logic [511:0] latest_record
);
    import bmp585_pkg::*;
    typedef enum logic [5:0] {POWER_WAIT,DUMMY0,ID0,ID0_CHECK,SOFT_RESET,
        RESET_WAIT,DUMMY1,ID1,ID1_CHECK,NVM_START,NVM_READ,NVM_CHECK,
        POR_READ,POR_CHECK,STANDBY_WRITE,STANDBY_WAIT,CONFIG_WRITE,
        CONFIG_READ,CONFIG_CHECK,EFFECTIVE_READ,EFFECTIVE_CHECK,
        CLEAR_STATUS,INIT_DONE,IDLE,FORCE,FORCE_DONE,WAIT_READY,
        STATUS_READ,STATUS_CHECK,DATA_READ,DATA_CHECK,RETRY,CMD,RESP} state_t;
    state_t state,continuation;
    // Loads are CYCLES-1 and these two countdowns stop at zero.
    // Preserve the original modulo-32 behavior for zero/negative parameters.
    localparam int WAIT_MAX_A = POWER_WAIT_CYCLES > RESET_WAIT_CYCLES ?
        POWER_WAIT_CYCLES : RESET_WAIT_CYCLES;
    localparam int WAIT_MAX_B = STANDBY_WAIT_CYCLES > RETRY_WAIT_CYCLES ?
        STANDBY_WAIT_CYCLES : RETRY_WAIT_CYCLES;
    localparam int WAIT_MAX = WAIT_MAX_A > WAIT_MAX_B ? WAIT_MAX_A : WAIT_MAX_B;
    localparam int WAIT_COUNT_WIDTH =
        (POWER_WAIT_CYCLES > 0 && RESET_WAIT_CYCLES > 0 &&
         STANDBY_WAIT_CYCLES > 0 && RETRY_WAIT_CYCLES > 0) ?
        (WAIT_MAX > 1 ? $clog2(WAIT_MAX) : 1) : 32;
    localparam int SLOT_COUNT_WIDTH = SAMPLE_PERIOD_CYCLES > 0 ?
        (SAMPLE_PERIOD_CYCLES > 1 ? $clog2(SAMPLE_PERIOD_CYCLES) : 1) : 32;
    logic [WAIT_COUNT_WIDTH-1:0] wait_count;
    logic [SLOT_COUNT_WIDTH-1:0] slot_count;
    // This phase keeps counting during unbounded CMD/RESP backpressure.
    // Keep its original full-width wrap and timeout semantics.
    logic [31:0] phase_count;
    logic nvm_phase,armed,ready_pending,have_previous_trigger;
    logic [63:0] pending_ready_ticks,trigger_ticks,previous_trigger;
    logic [31:0] period_ticks,sequence_number;
    logic [7:0] chip_id,nvm_status,int_status,effective_osr;
    logic [3:0] config_index;
    logic [31:0] bus_data;
    wire slot_due=initialized && slot_count==0;
    wire [23:0] temperature_bits=rx_bytes[31:8];
    wire [23:0] pressure_bits=rx_bytes[55:32];
    wire signed [31:0] temperature_q16={{8{temperature_bits[23]}},temperature_bits};
    wire [31:0] pressure_q6={8'b0,pressure_bits};
    assign busy=state!=IDLE;

    function automatic logic [7:0] config_address(input logic [3:0] i);
        case(i)
          0:return 8'h36; 1:return 8'h16; 2:return 8'h18;
          3:return 8'h31; 4:return 8'h14; 5:return 8'h15;
          default:return 8'h37;
        endcase
    endfunction
    function automatic logic [7:0] config_value(input logic [3:0] i);
        case(i)
          0:return OSR_CONFIG; 4:return INTERRUPT_CONFIG;
          5:return 8'h01; 6:return STANDBY_CONFIG;
          default:return 8'h00;
        endcase
    endfunction
    task automatic issue(input logic wr,input logic [7:0] addr,
        input logic [7:0] data,input logic [4:0] length,input state_t next_state);
        req_valid<=1;req_length<=length;
        req_tx<={112'b0,data,wr ? (addr & 8'h7F) : (addr | 8'h80)};
        continuation<=next_state;state<=CMD;
    endtask
    // All fields belong to ONE completed result. The public record never changes
    // on a new trigger/DRDY, and remains stable until the next publication.
    task automatic publish(input logic [7:0] code,input logic valid,
        input logic signed [31:0] temp,input logic [31:0] pressure);
        logic [511:0] record;
        record='0;
        record[31:0]=RECORD_MAGIC;
        record[39:32]=code;
        record[47:40]={5'b0,ready_pending,initialized,valid};
        record[55:48]=(state==ID0_CHECK || state==ID1_CHECK) ? rx_bytes[15:8] : chip_id;
        record[63:56]=8'h01;
        record[95:64]=sequence_number+1;
        record[127:96]=temp;record[159:128]=pressure;
        record[167:160]=(state==STATUS_CHECK || state==POR_CHECK) ? rx_bytes[15:8] : int_status;
        record[175:168]=state==NVM_CHECK ? rx_bytes[15:8] : nvm_status;
        record[183:176]=OSR_CONFIG;record[191:184]=effective_osr;
        record[255:192]=trigger_ticks;
        record[319:256]=ready_pending ? pending_ready_ticks : 64'b0;
        record[383:320]=time_ticks;record[415:384]=period_ticks;
        record[447:416]=success_count+(valid ? 1 : 0);
        record[479:448]=error_count+(valid ? 0 : 1);
        record[511:480]=missed_slots;
        latest_record<=record;sequence_number<=sequence_number+1;
        success_count<=success_count+(valid ? 1 : 0);
        error_count<=error_count+(valid ? 0 : 1);
        result_pulse<=1;
    endtask
    task automatic fail(input logic [7:0] code);
        publish(code,0,0,0);
        initialized<=0;armed<=0;nvm_phase<=0;req_valid<=0;
        ready_pending<=0;wait_count<=RETRY_WAIT_CYCLES-1;
        state<=RETRY;
    endtask
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=POWER_WAIT;continuation<=IDLE;
            wait_count<=POWER_WAIT_CYCLES-1;slot_count<=0;phase_count<=0;
            nvm_phase<=0;armed<=0;ready_pending<=0;have_previous_trigger<=0;
            pending_ready_ticks<=0;trigger_ticks<=0;previous_trigger<=0;period_ticks<=0;
            sequence_number<=0;chip_id<=0;nvm_status<=0;int_status<=0;effective_osr<=0;
            config_index<=0;bus_data<=0;req_valid<=0;req_length<=0;req_tx<=0;
            initialized<=0;result_pulse<=0;success_count<=0;error_count<=0;
            missed_slots<=0;latest_record<=0;
        end else begin
            result_pulse<=0;
            if(nvm_phase || armed) phase_count<=phase_count+1;
            if(!initialized) slot_count<=0;
            else if(slot_due) begin
                slot_count<=SAMPLE_PERIOD_CYCLES-1;
                if(enable && state!=IDLE) missed_slots<=missed_slots+1;
            end else slot_count<=slot_count-1;
            if(drdy_event && armed && !ready_pending) begin
                pending_ready_ticks<=time_ticks;ready_pending<=1;
            end
            if(state==CMD && transport_done && transport_error!=0) fail(transport_error);
            else case(state)
              POWER_WAIT: if(wait_count==0) state<=DUMMY0;else wait_count<=wait_count-1;
              DUMMY0: issue(0,8'h01,0,2,ID0);
              ID0: issue(0,8'h01,0,2,ID0_CHECK);
              ID0_CHECK: begin
                  chip_id<=rx_bytes[15:8];
                  if(rx_bytes[15:8]!=8'h51) fail(ERR_ID);else state<=SOFT_RESET;
              end
              SOFT_RESET: begin
                  wait_count<=RESET_WAIT_CYCLES-1;issue(1,8'h7E,8'hB6,2,RESET_WAIT);
              end
              RESET_WAIT: if(wait_count==0) state<=DUMMY1;else wait_count<=wait_count-1;
              // Soft reset returns the primary interface to I2C/I3C. Select SPI again.
              DUMMY1: issue(0,8'h01,0,2,ID1);
              ID1: issue(0,8'h01,0,2,ID1_CHECK);
              ID1_CHECK: begin
                  chip_id<=rx_bytes[15:8];
                  if(rx_bytes[15:8]!=8'h51) fail(ERR_ID);else state<=NVM_START;
              end
              NVM_START: begin phase_count<=0;nvm_phase<=1;state<=NVM_READ;end
              NVM_READ: issue(0,8'h28,0,2,NVM_CHECK);
              NVM_CHECK: begin
                  nvm_status<=rx_bytes[15:8];
                  if(|rx_bytes[11:10]) fail(ERR_NVM);
                  else if(rx_bytes[9]) begin nvm_phase<=0;state<=POR_READ;end
                  else if(phase_count>=NVM_TIMEOUT_CYCLES) fail(ERR_NVM);
                  else state<=NVM_READ;
              end
              POR_READ: issue(0,8'h27,0,2,POR_CHECK);
              POR_CHECK: begin
                  int_status<=rx_bytes[15:8];
                  if(!rx_bytes[12]) fail(ERR_POR);else state<=STANDBY_WRITE;
              end
              STANDBY_WRITE: begin
                  wait_count<=STANDBY_WAIT_CYCLES-1;
                  issue(1,8'h37,STANDBY_CONFIG,2,STANDBY_WAIT);
              end
              STANDBY_WAIT: if(wait_count==0) begin config_index<=0;state<=CONFIG_WRITE;end
                  else wait_count<=wait_count-1;
              CONFIG_WRITE: issue(1,config_address(config_index),config_value(config_index),2,CONFIG_READ);
              CONFIG_READ: issue(0,config_address(config_index),0,2,CONFIG_CHECK);
              CONFIG_CHECK: if(rx_bytes[15:8]!=config_value(config_index)) fail(ERR_CONFIG);
                  else if(config_index==6) state<=EFFECTIVE_READ;
                  else begin config_index<=config_index+1;state<=CONFIG_WRITE;end
              EFFECTIVE_READ: issue(0,8'h38,0,2,EFFECTIVE_CHECK);
              EFFECTIVE_CHECK: begin
                  effective_osr<=rx_bytes[15:8];
                  if(rx_bytes[15:8]!=8'h98) fail(ERR_CONFIG);else state<=CLEAR_STATUS;
              end
              CLEAR_STATUS: issue(0,8'h27,0,2,INIT_DONE);
              INIT_DONE: begin
                  initialized<=1;armed<=0;ready_pending<=0;trigger_ticks<=0;
                  pending_ready_ticks<=0;have_previous_trigger<=0;period_ticks<=0;
                  int_status<=0;state<=IDLE;
              end
              IDLE: if(enable && slot_due) begin
                  ready_pending<=0;pending_ready_ticks<=0;int_status<=0;
                  armed<=1;phase_count<=0;state<=FORCE;
              end
              FORCE: issue(1,8'h37,FORCED_CONFIG,2,FORCE_DONE);
              FORCE_DONE: begin
                  trigger_ticks<=time_ticks;
                  period_ticks<=have_previous_trigger ? time_ticks-previous_trigger : 0;
                  previous_trigger<=time_ticks;have_previous_trigger<=1;state<=WAIT_READY;
              end
              WAIT_READY: if(ready_pending) state<=STATUS_READ;
                  else if(phase_count>=CONVERSION_TIMEOUT_CYCLES) fail(ERR_DRDY_TIMEOUT);
              STATUS_READ: issue(0,8'h27,0,2,STATUS_CHECK);
              STATUS_CHECK: begin
                  int_status<=rx_bytes[15:8];
                  if(rx_bytes[12]) fail(ERR_POR);
                  else if(!rx_bytes[8]) fail(ERR_STATUS);
                  else state<=DATA_READ;
              end
              DATA_READ: issue(0,8'h1D,0,7,DATA_CHECK);
              DATA_CHECK: begin
                  // Raw pressure bits are retained without interpretation outside
                  // the rated range. Valid values have bit23=0 in either API convention.
                  if(pressure_q6<32'd1_920_000 || pressure_q6>32'd8_000_000 ||
                      temperature_q16< -32'sd2_621_440 || temperature_q16>32'sd5_570_560)
                      fail(ERR_RANGE);
                  else begin
                      publish(0,1,temperature_q16,pressure_q6);
                      armed<=0;ready_pending<=0;state<=IDLE;
                  end
              end
              RETRY: if(wait_count==0) begin
                  trigger_ticks<=0;pending_ready_ticks<=0;period_ticks<=0;
                  state<=DUMMY0;
              end else wait_count<=wait_count-1;
              CMD: if(req_ready) begin req_valid<=0;state<=RESP;end
              RESP: if(transport_done) begin
                  if(transport_error!=0) fail(transport_error);else state<=continuation;
              end
              default: fail(ERR_CONFIG);
            endcase
        end
    end
endmodule
