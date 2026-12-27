`timescale 1ns/1ps
// Passive display observer. One immutable four-sensor snapshot per report.
// AGE_ms is age since native acceptance; TS_ticks preserves the source timestamp.
module sensor_hub_ascii_uart #(
    parameter integer CLK_HZ=100000000, BAUD=2000000, REPORT_CYCLES=10000000
)(
    input wire aclk,aresetn,enable,
    input wire [63:0] time_ticks,
    input wire [4095:0] latest_records,
    input wire [255:0] latest_source_ticks,latest_accept_ticks,
    input wire [127:0] latest_sequences,
    input wire [3:0] have_record,latest_valid,
    output wire uart_tx,
    output logic [31:0] attempt_count,drop_count,disabled_count,sent_count,
    output logic report_start,report_done
);
    import sensor_hub_pkg::*;
    localparam integer PERIOD_W=REPORT_CYCLES>1?$clog2(REPORT_CYCLES):1;
    localparam integer TICKS_PER_MS=CLK_HZ/1000;
    localparam integer DIV_W=TICKS_PER_MS>1?$clog2(TICKS_PER_MS):1;
    localparam integer RECOVERY_CYCLES=((CLK_HZ+BAUD/2)/BAUD)*12;
    localparam integer RECOVERY_W=$clog2(RECOVERY_CYCLES+1);
    localparam logic [DIV_W:0] AGE_DIVISOR=(DIV_W+1)'(TICKS_PER_MS);
    typedef enum logic [4:0] {
        RECOVER,IDLE,SELECT_FIELD,LABEL_BYTE,PREPARE_VALUE,SCALE_MULTIPLY,
        SCALE_FINISH,DIVIDE_AGE,BCD_SHIFT,SIGN_BYTE,FIND_DIGIT,DIGIT_BYTE,
        AFTER_DIGIT,ADVANCE_DIGIT,NA_FIRST,NA_SECOND,NEXT_FIELD,LINE_CR,
        LINE_LF,NEXT_SENSOR,SEND_BYTE,WAIT_BYTE,OVF_FIRST,OVF_SECOND,OVF_THIRD
    } state_t;
    typedef enum logic [2:0] {CALC_IDLE,CALC_MULTIPLY,CALC_PREPARE,CALC_LEFT,
        CALC_ROUND,CALC_RIGHT,CALC_DONE} scale_state_t;
    typedef struct packed {logic [79:0] bytes;logic [3:0] length;} label_t;
    typedef enum logic [2:0] {RAW_NUMBER,FLOAT32_SI,FLOAT32_MAG,FLOAT32_BARO} scale_t;
    typedef struct packed {
        logic [63:0] magnitude;
        logic negative,available,age_divide;
        logic [3:0] decimals;
        scale_t scale;
    } number_t;
    state_t state,resume_state;
    scale_state_t scale_state;
    logic [PERIOD_W-1:0] period_count;
    logic [RECOVERY_W-1:0] recovery_count;
    logic [4095:0] records_snapshot;
    logic [255:0] source_snapshot,accept_snapshot;
    logic [127:0] sequences_snapshot;
    logic [3:0] have_snapshot,valid_snapshot;
    logic [63:0] report_ticks;
    logic [1:0] sensor_index;
    logic [3:0] field_index,decimal_places;
    logic [79:0] label_bytes;
    logic [3:0] label_remaining;
    logic [4:0] digit_index;
    logic [63:0] binary_work;
    // max((2^24-1)*100000000) < 2^51. Scaling/rounding retain 64 bits.
    logic [50:0] multiply_value;
    logic [26:0] multiplier;
    logic [4:0] multiply_count;
    logic signed [9:0] float_shift;
    logic [5:0] scale_remaining,round_position;
    logic round_carry,scale_overflow;
    scale_t scale_kind;
    logic [DIV_W-1:0] divide_remainder;
    logic [6:0] shift_count;
    logic [79:0] bcd_work;
    logic negative;
    logic [7:0] uart_byte;
    wire tx_busy,tx_done;
    wire tx_start=aresetn && state==SEND_BYTE && !tx_busy;
    wire [DIV_W:0] divide_trial={divide_remainder,binary_work[63]};
    wire divide_take=divide_trial>=AGE_DIVISOR;
    wire round_addend=shift_count[5:0]==round_position;
    wire round_sum=binary_work[0]^round_addend^round_carry;
    wire round_next_carry=(binary_work[0] & (round_addend | round_carry)) |
        (round_addend & round_carry);

    function automatic logic [63:0] magnitude32(input logic [31:0] value);
        return value[31] ? {32'b0,(~value+32'd1)} : {32'b0,value};
    endfunction
    // Display scaling is performed below with single-bit shifts. The rounding
    // adder is bit-serial and wraps at 64 bits, matching the previous unsigned
    // expression exactly. The sensor records and their binary32 bits are untouched.
    // Every existing label is at most ten bytes. Constants are left-aligned so
    // label emission needs only a fixed byte tap and an eight-bit register shift.
    function automatic label_t field_label(input logic [1:0] sensor,input logic [3:0] field);
        case(field)
          0:case(sensor)
              0:return {80'("IMU HAVE=")<<8,4'd9};
              1:return {80'("GNSS HAVE="),4'd10};
              2:return {80'("MAG HAVE=")<<8,4'd9};
              default:return {80'("BARO HAVE="),4'd10};
            endcase
          1:return {80'(" V=")<<56,4'd3};
          2:return {80'(" SEQ=")<<40,4'd5};
          3:return {80'(" AGE_ms=")<<16,4'd8};
          4:return {80'(" TS_ticks="),4'd10};
          5:return sensor==1 ? {80'(" FIX=")<<40,4'd5} : {80'(" ERR=")<<40,4'd5};
          default:case(sensor)
              0:case(field)
                  6:return {80'(" AX_mps2=")<<8,4'd9};
                  7:return {80'(" AY_mps2=")<<8,4'd9};
                  8:return {80'(" AZ_mps2=")<<8,4'd9};
                  9:return {80'(" GX_radps="),4'd10};
                  10:return {80'(" GY_radps="),4'd10};
                  11:return {80'(" GZ_radps="),4'd10};
                  default:return {80'(" VER=")<<40,4'd5};
                endcase
              1:case(field)
                  6:return {80'(" SV=")<<48,4'd4};
                  7:return {80'(" LAT_deg=")<<8,4'd9};
                  8:return {80'(" LON_deg=")<<8,4'd9};
                  9:return {80'(" HMSL_m=")<<16,4'd8};
                  10:return {80'(" VN_mps=")<<16,4'd8};
                  11:return {80'(" VE_mps=")<<16,4'd8};
                  default:return {80'(" VD_mps=")<<16,4'd8};
                endcase
              2:case(field)
                  6:return {80'(" MX_uT=")<<24,4'd7};
                  7:return {80'(" MY_uT=")<<24,4'd7};
                  8:return {80'(" MZ_uT=")<<24,4'd7};
                  default:return {80'(" VER=")<<40,4'd5};
                endcase
              default:case(field)
                  6:return {80'(" TEMP_C=")<<16,4'd8};
                  7:return {80'(" P_hPa=")<<24,4'd7};
                  default:return {80'(" VER=")<<40,4'd5};
                endcase
            endcase
        endcase
    endfunction
    function automatic logic [3:0] last_field(input logic [1:0] sensor);
        case(sensor) 0:return 12;1:return 12;2:return 9;default:return 8;endcase
    endfunction
    function automatic number_t field_number(input logic [1:0] sensor,input logic [3:0] field);
        number_t n;
        logic [31:0] value;
        logic signed_value,float_value;
        n='0;n.available=1;value=0;signed_value=0;float_value=0;
        case(field)
          0:n.magnitude={63'b0,have_snapshot[sensor]};
          1:n.magnitude={63'b0,(have_snapshot[sensor] && valid_snapshot[sensor] &&
              (sensor!=0 || native_valid(SOURCE_IMU,records_snapshot[0+:1024])) &&
              (sensor!=2 || native_valid(SOURCE_MAG,records_snapshot[2048+:1024])) &&
              (sensor!=3 || native_valid(SOURCE_BARO,records_snapshot[3072+:1024])))};
          2:begin n.magnitude={32'b0,sequences_snapshot[sensor*32+:32]};n.available=have_snapshot[sensor];end
          3:begin n.magnitude=report_ticks-accept_snapshot[sensor*64+:64];
              n.available=have_snapshot[sensor];n.age_divide=1;end
          4:begin n.magnitude=source_snapshot[sensor*64+:64];n.available=have_snapshot[sensor];end
          default:begin
              n.available=have_snapshot[sensor] && (field<=5 || valid_snapshot[sensor] ||
                  (sensor==1 && field==6) || (sensor==0 && field==12) || (sensor==2 && field==9) ||
                  (sensor==3 && field==8));
              case(sensor)
                0:begin
                    if(field==5) value={24'b0,records_snapshot[32+:8]};
                    else if(field==12) value={24'b0,records_snapshot[56+:8]};
                    else begin
                        case(field)
                          6:value=records_snapshot[96+:32];7:value=records_snapshot[128+:32];
                          8:value=records_snapshot[160+:32];9:value=records_snapshot[192+:32];
                          10:value=records_snapshot[224+:32];default:value=records_snapshot[256+:32];
                        endcase
                        n.available=n.available && native_valid(SOURCE_IMU,records_snapshot[0+:1024]);
                        float_value=1;n.decimals=6;n.scale=FLOAT32_SI;
                    end
                  end
                1:case(field)
                    5:value={24'b0,records_snapshot[1024+(36+20)*8+:8]};
                    6:value={24'b0,records_snapshot[1024+(36+23)*8+:8]};
                    7:begin value=records_snapshot[1024+(36+28)*8+:32];signed_value=1;n.decimals=7;end
                    8:begin value=records_snapshot[1024+(36+24)*8+:32];signed_value=1;n.decimals=7;end
                    9:begin value=records_snapshot[1024+(36+36)*8+:32];signed_value=1;n.decimals=3;end
                    default:begin
                        case(field)
                          10:value=records_snapshot[1696+:32];
                          11:value=records_snapshot[1728+:32];
                          default:value=records_snapshot[1760+:32];
                        endcase
                        signed_value=1;n.decimals=3;
                      end
                  endcase
                2:begin
                    if(field==5) value={24'b0,records_snapshot[2048+37*8+:8]};
                    else if(field==9) value={24'b0,records_snapshot[2048+:8]};
                    else begin
                        case(field)
                          6:value=records_snapshot[2240+:32];
                          7:value=records_snapshot[2272+:32];
                          default:value=records_snapshot[2304+:32];
                        endcase
                        n.available=n.available && native_valid(SOURCE_MAG,records_snapshot[2048+:1024]);
                        float_value=1;n.decimals=2;n.scale=FLOAT32_MAG;end
                  end
                3:begin
                    if(field==5) value={24'b0,records_snapshot[3072+4*8+:8]};
                    else if(field==8) value={24'b0,records_snapshot[3072+56+:8]};
                    else begin
                        n.available=n.available && native_valid(SOURCE_BARO,records_snapshot[3072+:1024]);
                        value=field==6 ? records_snapshot[3168+:32] : records_snapshot[3200+:32];
                        float_value=1;n.decimals=2;n.scale=FLOAT32_BARO;
                    end
                  end
              endcase
              n.magnitude=signed_value ? magnitude32(value) : {32'b0,value};
              n.negative=float_value ? value[31] : signed_value && value[31] && value!=0;
            end
        endcase
        return n;
    endfunction
    function automatic logic [79:0] adjust_bcd(input logic [79:0] value);
        logic [79:0] adjusted;adjusted=value;
        for(int i=0;i<20;i++) if(value[i*4+:4]>=5) adjusted[i*4+:4]=value[i*4+:4]+4'd3;
        return adjusted;
    endfunction
    number_t selected_number;
    label_t selected_label;
    logic [79:0] adjusted_bcd;
    always_comb begin
        selected_number=field_number(sensor_index,field_index);
        selected_label=field_label(sensor_index,field_index);
        adjusted_bcd=adjust_bcd(bcd_work);
    end
    task automatic queue_byte(input logic [7:0] value,input state_t following);
        uart_byte<=value;resume_state<=following;state<=SEND_BYTE;
    endtask
    debug_uart_tx_8n1 #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) u_tx(
        .aclk(aclk),.aresetn(aresetn),.start(tx_start),.data(uart_byte),
        .tx(uart_tx),.busy(tx_busy),.done(tx_done));
    initial begin
        if(REPORT_CYCLES<1 || CLK_HZ<1000 || CLK_HZ%1000!=0) $fatal(1,"Invalid ASCII report clock/period");
    end
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            state<=RECOVER;resume_state<=IDLE;scale_state<=CALC_IDLE;period_count<=0;recovery_count<=0;
            records_snapshot<=0;source_snapshot<=0;accept_snapshot<=0;sequences_snapshot<=0;
            have_snapshot<=0;valid_snapshot<=0;report_ticks<=0;sensor_index<=0;field_index<=0;
            label_bytes<=0;label_remaining<=0;decimal_places<=0;digit_index<=0;
            binary_work<=0;divide_remainder<=0;shift_count<=0;bcd_work<=0;
            multiply_value<=0;multiplier<=0;multiply_count<=0;scale_kind<=RAW_NUMBER;float_shift<=0;
            scale_remaining<=0;round_position<=0;round_carry<=0;scale_overflow<=0;
            negative<=0;uart_byte<=0;attempt_count<=0;drop_count<=0;disabled_count<=0;sent_count<=0;
            report_start<=0;report_done<=0;
        end else begin
            report_start<=0;report_done<=0;
            if(state!=RECOVER) begin
                if(period_count==REPORT_CYCLES-1) begin
                    period_count<=0;
                    if(!enable) disabled_count<=disabled_count+1;
                    else begin
                        attempt_count<=attempt_count+1;
                        if(state!=IDLE) drop_count<=drop_count+1;
                        else begin
                            records_snapshot<=latest_records;source_snapshot<=latest_source_ticks;
                            accept_snapshot<=latest_accept_ticks;sequences_snapshot<=latest_sequences;
                            have_snapshot<=have_record;valid_snapshot<=latest_valid;report_ticks<=time_ticks;
                            sensor_index<=0;field_index<=0;state<=SELECT_FIELD;report_start<=1;
                        end
                    end
                end else period_count<=period_count+1'b1;
            end
            case(state)
              RECOVER:if(recovery_count==RECOVERY_CYCLES-1) state<=IDLE;
                  else recovery_count<=recovery_count+1'b1;
              IDLE:;
              SELECT_FIELD:begin
                  label_bytes<=selected_label.bytes;label_remaining<=selected_label.length;state<=LABEL_BYTE;
                  // Precompute during this field's UART label. Even CPB=2 has
                  // enough label clocks for the bounded 27+128-clock calculation.
                  if(selected_number.available && selected_number.scale!=RAW_NUMBER) begin
                      multiply_value<={27'b0,(selected_number.magnitude[30:23]!=0),selected_number.magnitude[22:0]};
                      binary_work<=0;multiply_count<=0;multiplier<=selected_number.scale==FLOAT32_SI ? 27'd1000000 :
                          selected_number.scale==FLOAT32_MAG ? 27'd100000000 : 27'd100;
                      float_shift<=selected_number.magnitude[30:23]==0 ? -10'sd149 :
                          10'(int'(selected_number.magnitude[30:23])-150);
                      scale_kind<=selected_number.scale;scale_state<=CALC_MULTIPLY;
                  end else scale_state<=CALC_IDLE;
                end
              LABEL_BYTE:begin
                  queue_byte(label_bytes[79:72],label_remaining==1 ? PREPARE_VALUE : LABEL_BYTE);
                  label_bytes<=label_bytes<<8;label_remaining<=label_remaining-1'b1;
                end
              PREPARE_VALUE:begin
                  negative<=selected_number.negative;decimal_places<=selected_number.decimals;
                  bcd_work<=0;shift_count<=0;
                  if(!selected_number.available) state<=NA_FIRST;
                  else if(selected_number.age_divide) begin
                      binary_work<=selected_number.magnitude;divide_remainder<=0;state<=DIVIDE_AGE;
                  end else if(selected_number.scale==FLOAT32_SI || selected_number.scale==FLOAT32_MAG ||
                      selected_number.scale==FLOAT32_BARO) begin
                      multiply_count<=0;state<=SCALE_MULTIPLY;
                  end else begin
                      binary_work<=selected_number.magnitude;
                      state<=BCD_SHIFT;
                  end
                end
              SCALE_MULTIPLY:begin
                  // Preserve the original post-label timing; arithmetic has
                  // already finished in the existing registers during the label.
                  if(multiply_count==(scale_kind==FLOAT32_MAG ? 26 : scale_kind==FLOAT32_SI ? 19 : 6)) state<=SCALE_FINISH;
                  else multiply_count<=multiply_count+1'b1;
                end
              SCALE_FINISH:begin
                  negative<=negative && binary_work!=0;shift_count<=0;
                  state<=scale_overflow ? OVF_FIRST : BCD_SHIFT;
                end
              DIVIDE_AGE:begin
                  divide_remainder<=DIV_W'(divide_take ? divide_trial-AGE_DIVISOR : divide_trial);
                  // Unconsumed dividend bits stay above the growing quotient.
                  // After the same 64 steps, this one register holds the quotient.
                  binary_work<={binary_work[62:0],divide_take};
                  if(shift_count==63) begin
                      shift_count<=0;state<=BCD_SHIFT;
                  end else shift_count<=shift_count+1'b1;
                end
              BCD_SHIFT:begin
                  bcd_work<={adjusted_bcd[78:0],binary_work[63]};binary_work<=binary_work<<1;
                  if(shift_count==63) begin digit_index<=19;state<=SIGN_BYTE;end
                  else shift_count<=shift_count+1'b1;
                end
              SIGN_BYTE:if(negative) queue_byte("-",FIND_DIGIT);else state<=FIND_DIGIT;
              FIND_DIGIT:if(digit_index>decimal_places && bcd_work[79:76]==0) begin
                    digit_index<=digit_index-1'b1;bcd_work<=bcd_work<<4;
                  end else state<=DIGIT_BYTE;
              DIGIT_BYTE:queue_byte(8'd48+{4'b0,bcd_work[79:76]},AFTER_DIGIT);
              AFTER_DIGIT:if(decimal_places!=0 && digit_index==decimal_places) queue_byte(".",ADVANCE_DIGIT);
                  else state<=ADVANCE_DIGIT;
              ADVANCE_DIGIT:if(digit_index==0) state<=NEXT_FIELD;
                  else begin digit_index<=digit_index-1'b1;bcd_work<=bcd_work<<4;state<=DIGIT_BYTE;end
              NA_FIRST:queue_byte("N",NA_SECOND);
              NA_SECOND:queue_byte("A",NEXT_FIELD);
              OVF_FIRST:queue_byte("O",OVF_SECOND);
              OVF_SECOND:queue_byte("V",OVF_THIRD);
              OVF_THIRD:queue_byte("F",NEXT_FIELD);
              NEXT_FIELD:if(field_index==last_field(sensor_index)) state<=LINE_CR;
                  else begin field_index<=field_index+1'b1;state<=SELECT_FIELD;end
              LINE_CR:queue_byte(8'h0d,LINE_LF);
              LINE_LF:queue_byte(8'h0a,NEXT_SENSOR);
              NEXT_SENSOR:if(sensor_index==3) begin sent_count<=sent_count+1;report_done<=1;state<=IDLE;end
                  else begin sensor_index<=sensor_index+1'b1;field_index<=0;state<=SELECT_FIELD;end
              SEND_BYTE:if(!tx_busy) state<=WAIT_BYTE;
              WAIT_BYTE:if(tx_done) state<=resume_state;
              default:state<=RECOVER;
            endcase
            case(scale_state)
              CALC_MULTIPLY:begin
                  if(multiplier[0]) binary_work<={13'b0,(binary_work[50:0]+multiply_value)};
                  multiply_value<=multiply_value<<1;multiplier<=multiplier>>1;
                  if(multiply_count==(scale_kind==FLOAT32_MAG ? 26 : scale_kind==FLOAT32_SI ? 19 : 6)) scale_state<=CALC_PREPARE;
                  else multiply_count<=multiply_count+1'b1;
                end
              CALC_PREPARE:begin
                  // The product already occupies binary_work. Keep this stage's
                  // clock and all following scale/round transitions unchanged.
                  scale_overflow<=0;round_carry<=0;shift_count<=0;
                  if(float_shift>=0) begin
                      if(float_shift>=64) begin
                          binary_work<=0;scale_overflow<=1;scale_state<=CALC_DONE;
                      end else if(float_shift==0) scale_state<=CALC_DONE;
                      else begin scale_remaining<=6'(float_shift);scale_state<=CALC_LEFT;end
                  end else if(float_shift<=-10'sd64) begin
                      binary_work<=0;scale_state<=CALC_DONE;
                  end else begin
                      scale_remaining<=6'(-float_shift);round_position<=6'(-float_shift-1);
                      scale_state<=CALC_ROUND;
                  end
                end
              CALC_LEFT:begin
                  // A shifted-out 1 means the old left-shift overflow test failed.
                  if(binary_work[63]) begin
                      binary_work<=0;scale_overflow<=1;scale_state<=CALC_DONE;
                  end else begin
                      binary_work<={binary_work[62:0],1'b0};
                      if(scale_remaining==1) scale_state<=CALC_DONE;
                      else scale_remaining<=scale_remaining-1'b1;
                  end
                end
              CALC_ROUND:begin
                  // Add 1<<(right_shift-1) modulo 2^64, LSB first. Each bit is
                  // rotated into its final position after exactly 64 clocks.
                  binary_work<={round_sum,binary_work[63:1]};round_carry<=round_next_carry;
                  if(shift_count==63) scale_state<=CALC_RIGHT;
                  else shift_count<=shift_count+1'b1;
                end
              CALC_RIGHT:begin
                  binary_work<={1'b0,binary_work[63:1]};
                  if(scale_remaining==1) scale_state<=CALC_DONE;
                  else scale_remaining<=scale_remaining-1'b1;
                end
              default:;
            endcase
        end
    end
endmodule
