`timescale 1ns/1ps
module icm45686_acquisition #(
    parameter int POWER_WAIT_CYCLES=1_000_000, RESET_WAIT_CYCLES=10_000_000,
        SETTING_WAIT_CYCLES=5_000_000, IREG_GAP_CYCLES=500,
        IREG_TIMEOUT_CYCLES=50_000, RETRY_WAIT_CYCLES=1_000_000,
        DRDY_TIMEOUT_CYCLES=250_000
)(
    input logic clk,resetn,enable,drdy_event,
    input logic [63:0] time_ticks,
    output wire req_valid,
    input logic req_ready,
    output wire [4:0] req_length,
    output wire [127:0] req_tx,
    input logic transport_done,
    input logic [7:0] transport_error,
    input logic [127:0] rx_bytes,
    output logic initialized,result_pulse,latest_valid,
    output wire busy,
    output logic [7:0] latest_code,latest_id,
    output logic [31:0] latest_number,success_count,error_count,missed_drdy,
    output logic signed [31:0] ax,ay,az,gx,gy,gz,
    output logic [63:0] sample_ticks,done_ticks,period_ticks
);
    import icm45686_pkg::*;
    typedef enum logic [3:0] {POWER_WAIT,INIT_SEND,INIT_WAIT,DELAY,
        READY,SAMPLE_SEND,SAMPLE_WAIT,RETRY} state_t;
    state_t state;
    function automatic integer max_wait(input integer a,b);
        return a>b ? a : b;
    endfunction
    localparam int MAX_WAIT=max_wait(max_wait(POWER_WAIT_CYCLES,RESET_WAIT_CYCLES),
        max_wait(max_wait(SETTING_WAIT_CYCLES,IREG_GAP_CYCLES),RETRY_WAIT_CYCLES));
    localparam int TIMER_WIDTH=MAX_WAIT<2 ? 1 : $clog2(MAX_WAIT+1);
    // Inclusive maximum; preserve signed comparisons and the old int fallback.
    // The 33-bit sum also handles INT_MAX without elaboration overflow.
    function automatic integer counter_storage_width(input integer maximum);
        if(maximum<1) return 32;
        return $clog2({1'b0,$unsigned(maximum)}+33'd1)+1;
    endfunction
    // The frozen init program has steps 0..27; its completed value is 28.
    // Signed six bits retain the original signed call/comparison semantics.
    logic signed [5:0] step;
    localparam int IREG_COUNT_WIDTH=counter_storage_width(IREG_TIMEOUT_CYCLES);
    logic signed [IREG_COUNT_WIDTH-1:0] ireg_count;
    // A stalled SAMPLE/INIT peer can keep this count running indefinitely.
    // Do not narrow or saturate its original 32-bit wrap behavior.
    integer silence_count;
    logic [TIMER_WIDTH-1:0] delay_count,delay_last;
    logic [63:0] previous_drdy,pending_sample_ticks,pending_period_ticks;
    logic have_previous,overrun;
    assign busy=state!=READY;
    assign req_valid=resetn && (state==INIT_SEND || state==SAMPLE_SEND);
    assign req_length=state==SAMPLE_SEND ? 5'd13 : init_len(step);
    assign req_tx=state==SAMPLE_SEND ? 128'h80 : init_tx(step);
    function automatic integer step_delay(input integer n);
        if(n==1) return RESET_WAIT_CYCLES;
        if(n==3 || n==4 || n==5) return SETTING_WAIT_CYCLES;
        if(n==6 || n==8 || n==10 || n==11 || n==13 || n==15 || n==16 || n==18 || n==20)
            return IREG_GAP_CYCLES;
        return 1;
    endfunction
    task automatic publish_error(input logic [7:0] code,input logic during_sample);
        latest_valid<=0;latest_code<=code;latest_number<=latest_number+1;
        error_count<=error_count+1;result_pulse<=1;done_ticks<=time_ticks;
        if(during_sample) begin sample_ticks<=pending_sample_ticks;period_ticks<=pending_period_ticks;end
        else begin sample_ticks<=time_ticks;period_ticks<=0;end
        initialized<=0;have_previous<=0;delay_count<=0;state<=RETRY;
    endtask
    always_ff @(posedge clk) begin
        if(!resetn) begin
            state<=POWER_WAIT;step<=0;delay_count<=0;delay_last<=0;ireg_count<=0;silence_count<=0;
            initialized<=0;result_pulse<=0;latest_valid<=0;latest_code<=0;latest_id<=0;
            latest_number<=0;success_count<=0;error_count<=0;missed_drdy<=0;
            ax<=0;ay<=0;az<=0;gx<=0;gy<=0;gz<=0;
            sample_ticks<=0;done_ticks<=0;period_ticks<=0;previous_drdy<=0;
            pending_sample_ticks<=0;pending_period_ticks<=0;have_previous<=0;overrun<=0;
        end else begin
            result_pulse<=0;
            if((state==INIT_SEND || state==INIT_WAIT) && is_ireg_poll(step)) begin
                if(ireg_count<IREG_TIMEOUT_CYCLES) ireg_count<=ireg_count+1;
            end else ireg_count<=0;
            if(initialized && enable && drdy_event) begin
                silence_count<=0;
                if(state!=READY) begin missed_drdy<=missed_drdy+1;overrun<=1;end
            end else if(initialized && enable) silence_count<=silence_count+1;
            else silence_count<=0;
            case(state)
              POWER_WAIT: if(delay_count>=POWER_WAIT_CYCLES-1) begin delay_count<=0;state<=INIT_SEND;end
                  else delay_count<=delay_count+1;
              INIT_SEND: if(transport_done && transport_error!=0) publish_error(transport_error,0);
                  else if(req_ready) state<=INIT_WAIT;
              INIT_WAIT: if(transport_done) begin
                  if(step==0 || step==2) latest_id<=rx_bytes[15:8];
                  if(transport_error!=0) publish_error(transport_error,0);
                  else if(is_ireg_poll(step) && !rx_bytes[8]) begin
                      if(ireg_count>=IREG_TIMEOUT_CYCLES-1) publish_error(ERR_IREG,0);
                      else state<=INIT_SEND;
                  end else if((rx_bytes[15:8] & check_mask(step))!=check_value(step))
                      publish_error((step==0 || step==2) ? ERR_ID : ERR_CONFIG,0);
                  else begin
                      // Precompute the final wait count outside the DELAY
                      // state. Avoid a subtract followed by signed compare
                      // on the critical counter-to-state timing path.
                      ireg_count<=0;delay_last<=step_delay(step)-1;delay_count<=0;
                      step<=step+1;state<=DELAY;
                  end
              end
              DELAY: if(delay_count==delay_last) begin
                  delay_count<=0;
                  if(step>=INIT_STEPS) begin initialized<=1;silence_count<=0;state<=READY;end
                  else state<=INIT_SEND;
              end else delay_count<=delay_count+1;
              READY: begin
                  if(enable && drdy_event) begin
                      // Keep the last completed result intact while SPI is busy.
                      // UART may snapshot it on ANY clock, not only result_pulse.
                      pending_sample_ticks<=time_ticks;
                      pending_period_ticks<=have_previous ? time_ticks-previous_drdy : 0;
                      previous_drdy<=time_ticks;have_previous<=1;overrun<=0;state<=SAMPLE_SEND;
                  end else if(enable && silence_count>=DRDY_TIMEOUT_CYCLES-1)
                      publish_error(ERR_DRDY_TIMEOUT,0);
              end
              SAMPLE_SEND: if(transport_done && transport_error!=0) publish_error(transport_error,1);
                  else if(req_ready) state<=SAMPLE_WAIT;
              SAMPLE_WAIT: if(transport_done) begin
                  if(transport_error!=0) publish_error(transport_error,1);
                  else if(overrun || (enable && drdy_event)) publish_error(ERR_OVERRUN,1);
                  else begin
                      // Sign extend BEFORE negation: -(-32768) must become +32768.
                      ax<=sext16({rx_bytes[31:24],rx_bytes[39:32]});
                      ay<=sext16({rx_bytes[15:8],rx_bytes[23:16]});
                      az<=-sext16({rx_bytes[47:40],rx_bytes[55:48]});
                      gx<=sext16({rx_bytes[79:72],rx_bytes[87:80]});
                      gy<=sext16({rx_bytes[63:56],rx_bytes[71:64]});
                      gz<=-sext16({rx_bytes[95:88],rx_bytes[103:96]});
                      sample_ticks<=pending_sample_ticks;period_ticks<=pending_period_ticks;
                      latest_valid<=1;latest_code<=0;latest_number<=latest_number+1;
                      success_count<=success_count+1;result_pulse<=1;done_ticks<=time_ticks;state<=READY;
                  end
              end
              RETRY: if(delay_count>=RETRY_WAIT_CYCLES-1) begin
                  delay_count<=0;step<=0;ireg_count<=0;silence_count<=0;state<=INIT_SEND;
              end else delay_count<=delay_count+1;
              default: publish_error(ERR_CONFIG,0);
            endcase
        end
    end
endmodule
