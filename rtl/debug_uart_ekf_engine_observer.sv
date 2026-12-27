`timescale 1ns/1ps
// Reduced passive monitor candidate: D11C run records + D11M heartbeat.
// Clock-based IMU observation cap; all outputs remain passive Debug signals.
module debug_uart_ekf_engine_observer #(
    parameter integer CLK_HZ=100000000, BAUD=2000000, PROFILE=1,
    parameter integer FIFO_DEPTH=16, REQUEST_DEPTH=2, TERMINAL_DEPTH=2, OWNER_DEPTH=2,
    parameter integer IMU_DIV=4, INIT_DIV=256, BURST_EVENTS=256,
    parameter integer REQUEST_TRACE=0, LOG_ENABLE=0, PDIAG_ENABLE=0,
    parameter integer STATUS_PERIOD=CLK_HZ, BUDGET_PERCENT=70, BUCKET_BYTES=1168,
    parameter integer IMU_RATE_HZ=400
)(
    input wire aclk, aresetn, enable, test_mode,
    input wire [63:0] time_ticks,
    input wire [31:0] run_epoch,
    input wire run_epoch_valid,
    input wire request_event, request_init_reset,
    input wire [635:0] request_context,
    input wire terminal_event,
    input wire [4964:0] terminal_snapshot,
    input wire [5:0] owner_event_valid,
    input wire [2303:0] owner_event_data,
    input wire ip_sample, ip_trace_enable, ip_valid, ip_record_mode,
    input wire [7:0] ip_source,
    input wire [31:0] ip_seq, ip_epoch,
    input wire [63:0] ip_ticks,
    input wire [1023:0] ip_bits,
    output wire uart_tx, pending, busy, tx_start, tx_done,
    output wire [2335:0] tx_snapshot,
    output wire [8:0] tx_length,
    output wire [1279:0] lane_counts,
    output wire [255:0] class_counts,
    output wire [31:0] frame_completed,
    output wire [31:0] budget_skipped, object_dropped, status_coalesced,
    output wire [31:0] internal_drop_count,
    output wire [15:0] request_level, terminal_level,
    output wire [95:0] owner_levels,
    output wire [31:0] ip_events, ip_drops, ip_skipped, bad_ip_source
);
    localparam integer SLOTS=FIFO_DEPTH+1;
    localparam integer PW=$clog2(SLOTS), CW=$clog2(SLOTS+1);
    localparam integer TW=STATUS_PERIOD>1 ? $clog2(STATUS_PERIOD) : 1;
    localparam integer IW=IMU_DIV>1 ? $clog2(IMU_DIV) : 1;
    // ceil(CLK_HZ / IMU_RATE_HZ) prevents exceeding the requested rate.
    localparam integer IMU_RATE_DEN=IMU_RATE_HZ>0 ? IMU_RATE_HZ : 1;
    localparam integer IMU_PERIOD=IMU_RATE_HZ>0 ?
        CLK_HZ/IMU_RATE_DEN + ((CLK_HZ%IMU_RATE_DEN)!=0) : 1;
    localparam integer RW=IMU_PERIOD>1 ? $clog2(IMU_PERIOD) : 1;
    localparam integer WORDS=49, RECORD_BITS=WORDS*32;
    localparam logic [1:0] W_IDLE=0,W_CHECK=1,W_WRITE=2;
    typedef enum logic [2:0] {T_IDLE,T_FETCH,T_LATCH,T_LAUNCH,T_WAIT} tx_state_t;
    logic [1:0] writer_state;
    tx_state_t tx_state;
    logic [PW-1:0] wr_ptr,rd_ptr;
    logic [CW-1:0] queue_count;
    logic [5:0] wr_word,words_left;
    logic [8:0] write_length;
    logic write_selected,write_is_data;
    logic [RECORD_BITS-1:0] write_shift,data_record,status_record;
    // 17 logical slots by 64 words. One 32-bit write and one synchronous read.
    (* ram_style="block" *) logic [31:0] record_ram[0:SLOTS*64-1];
    logic [8:0] record_lengths[0:SLOTS-1];
    logic [31:0] read_word,tx_word;
    logic [8:0] active_length,byte_index;
    wire [8:0] raw_length=active_length-9'd4;
    logic [31:0] crc_state;
    logic crc_include_byte;
    wire uart_data_tick,uart_data_value;
    logic [31:0] seen_count,eligible_count,skipped_count,malformed_count;
    logic [31:0] drop_count,admit_count,sent_count,coalesced_count,record_serial;
    logic [TW-1:0] status_timer;
    logic status_pending;
    logic [IW-1:0] imu_phase;
    logic [RW-1:0] imu_wait;
    logic start_pulse,done_pulse;
    wire [635:0] c=terminal_snapshot[4964:4329];
    wire [601:0] d=c[635:34];
    wire [545:0] r=terminal_snapshot[2812:2267];
    wire [7:0] source=d[377:370];
    wire [31:0] command=c[32:1];
    logic [7:0] sensor_size,expected_source;
    logic run_ok,accepted,selected;
    wire observe=aresetn && enable && terminal_event;
    wire byte_busy,byte_done;
    wire [7:0] data_byte=tx_word[byte_index[1:0]*8+:8];
    wire [7:0] serial_byte=byte_index<raw_length ? data_byte : ~crc_state[7:0];
    wire crc_feedback=crc_state[0]^uart_data_value;
    wire [31:0] crc_bit_next=(crc_state>>1)^({32{crc_feedback}} & 32'hedb88320);
    wire byte_start=aresetn && tx_state==T_LAUNCH;
    wire pop=aresetn && tx_state==T_WAIT && byte_done && byte_index==active_length-1'b1;
    wire room=queue_count<CW'(SLOTS) || pop;
    // Capture enable does not depend on the wide context/tag validation cone.
    wire capture_data=observe && writer_state==W_IDLE && room;
    wire capture_status=aresetn && enable && !terminal_event && status_pending &&
        writer_state==W_IDLE && room;
    wire publish=aresetn && writer_state==W_WRITE && words_left==1;
    wire status_tick=aresetn && enable && status_timer==TW'(STATUS_PERIOD-1);
    wire [8:0] data_length=9'd156+9'(sensor_size);
    wire [PW+5:0] read_address={rd_ptr,byte_index[7:2]};
    wire [PW+5:0] write_address={wr_ptr,wr_word};

    initial begin
        if(FIFO_DEPTH<2 || FIFO_DEPTH>256 || IMU_DIV<1 || STATUS_PERIOD<1 ||
           IMU_RATE_HZ<0 || IMU_RATE_HZ>CLK_HZ)
            $fatal(1,"Invalid reduced monitor capacity/policy");
        if(PROFILE!=1 || REQUEST_TRACE!=0 || LOG_ENABLE!=0 || PDIAG_ENABLE!=0)
            $fatal(1,"Reduced monitor supports MONITOR only; optional traces are removed");
    end
    always_comb begin
        case(source)
            1:sensor_size=24;2:sensor_size=43;3:sensor_size=12;4:sensor_size=8;
            default:sensor_size=0;
        endcase
        case(command)
            1:expected_source=1;2:expected_source=2;3:expected_source=4;4:expected_source=3;
            default:expected_source=0;
        endcase
        run_ok=!c[33] && expected_source!=0 && c[0] &&
            terminal_snapshot[4316:4285]==0 && terminal_snapshot[4328:4317]==12'h07f &&
            source==expected_source && d[369:362]==expected_source &&
            d[361:354]==8'h10+source && d[353:346]==sensor_size &&
            r[384:256]=={d[345],d[569:538],d[537:506],d[505:442]} &&
            r[127:96]=={24'b0,source};
        accepted=run_ok && r[31:0]==1 && r[35] && !r[36];
        selected=accepted && (source!=1 ||
            (IMU_RATE_HZ>0 ? imu_wait==0 : imu_phase==0));
    end
    // First eligible IMU after reset is selected immediately. Cooldown uses real
    // FPGA clocks even while Debug is disabled. No stale/result-free replay.
    // A selected but unbuffered event consumes its interval and is counted dropped.
    always_ff @(posedge aclk) begin
        if(!aresetn) imu_wait<=0;
        else if(IMU_RATE_HZ>0) begin
            if(observe && accepted && source==1 && imu_wait==0)
                imu_wait<=RW'(IMU_PERIOD-1);
            else if(imu_wait!=0) imu_wait<=imu_wait-1'b1;
        end else imu_wait<=0;
    end
    always_comb begin
        data_record='0;
        data_record[0+:16]=16'h5aa5;
        data_record[16+:8]=1;
        data_record[24+:8]=8'h12;
        data_record[32+:8]=source;
        data_record[40+:8]={6'b0,test_mode,1'b1};
        data_record[48+:16]=16'd120+16'(sensor_size);
        data_record[64+:32]=record_serial+1'b1;
        data_record[96+:32]=d[537:506];
        data_record[128+:64]=d[505:442];
        data_record[192+:64]=time_ticks;
        data_record[256+:32]=32'h43313144; // D11C, not D11R/T
        data_record[288+:8]=1;
        data_record[296+:8]=8'h90+source;
        data_record[304+:8]=sensor_size;
        data_record[312+:8]={6'b0,d[345],r[384]};
        data_record[320+:32]=d[569:538];
        data_record[352+:32]=d[601:570];
        data_record[384+:32]=r[31:0];
        data_record[416+:32]=r[63:32];
        data_record[448+:64]=d[441:378];
        data_record[512+:704]=terminal_snapshot[4284:3581];
        data_record[1216+:344]=d[343:0];
        status_record='0;
        status_record[0+:16]=16'h5aa5;
        status_record[16+:8]=1;
        status_record[24+:8]=8'h10;
        status_record[40+:8]={6'b0,test_mode,1'b1};
        status_record[48+:16]=40;
        status_record[64+:32]=record_serial+1'b1;
        status_record[192+:64]=time_ticks;
        status_record[256+:32]=32'h4d313144; // D11M
        status_record[288+:8]=1;
        status_record[296+:8]={7'b0,run_epoch_valid};
        status_record[320+:32]=seen_count;
        status_record[352+:32]=eligible_count;
        status_record[384+:32]=skipped_count;
        status_record[416+:32]=drop_count;
        status_record[448+:32]=malformed_count;
        status_record[480+:32]=sent_count;
        status_record[512+:32]=run_epoch;
        status_record[544+:32]=admit_count;
    end
    // Payload register and RAM contents have no reset; validity/occupancy does.
    always_ff @(posedge aclk) begin
        if(capture_data) write_shift<=data_record;
        else if(capture_status) write_shift<=status_record;
        else write_shift<=write_shift>>32;
    end
    always_ff @(posedge aclk) begin
        if(!aresetn) begin end
        else if(writer_state==W_WRITE || (writer_state==W_CHECK && write_selected))
            record_ram[write_address]<=write_shift[31:0];
    end
    always_ff @(posedge aclk) begin
        if(!aresetn) begin end
        else if(tx_state==T_FETCH) read_word<=record_ram[read_address];
    end
    debug_uart_tx_8n1 #(.CLK_HZ(CLK_HZ),.BAUD(BAUD)) u_tx(
        .aclk(aclk),.aresetn(aresetn),.start(byte_start),.data(serial_byte),
        .tx(uart_tx),.busy(byte_busy),.done(byte_done),
        .data_bit_tick(uart_data_tick),.data_bit_value(uart_data_value));
    assign pending=aresetn && (writer_state!=W_IDLE || queue_count!=0 || status_pending);
    assign busy=aresetn && tx_state!=T_IDLE;
    assign tx_start=start_pulse;
    assign tx_done=done_pulse;
    assign tx_length=active_length;
    // Removed parallel diagnostic view: use physical UART and independent decoder.
    assign tx_snapshot=0;
    assign frame_completed=sent_count;
    assign budget_skipped=0; // Legacy token bucket is absent; D11M reports sampling.
    assign object_dropped=drop_count;
    assign status_coalesced=coalesced_count;
    assign internal_drop_count=0;
    assign request_level=0;
    assign terminal_level=16'(queue_count);
    assign owner_levels=0;
    assign lane_counts={960'b0,admit_count,drop_count,skipped_count,malformed_count,seen_count,160'b0};
    assign class_counts=0;
    assign ip_events=0;assign ip_drops=0;assign ip_skipped=0;assign bad_ip_source=0;

    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            writer_state<=W_IDLE;tx_state<=T_IDLE;wr_ptr<=0;rd_ptr<=0;queue_count<=0;
            wr_word<=0;words_left<=0;write_length<=0;write_selected<=0;write_is_data<=0;
            active_length<=0;byte_index<=0;crc_state<='1;
            crc_include_byte<=0;
            seen_count<=0;eligible_count<=0;skipped_count<=0;malformed_count<=0;
            drop_count<=0;admit_count<=0;sent_count<=0;coalesced_count<=0;record_serial<=0;
            status_timer<=0;status_pending<=0;imu_phase<=0;start_pulse<=0;done_pulse<=0;
        end else begin
            start_pulse<=0;done_pulse<=0;
            // One bit per existing UART data-bit boundary, no extra byte delay.
            if(uart_data_tick && crc_include_byte) begin
                crc_state<=crc_bit_next;
            end
            if(enable) begin
                if(status_tick) begin
                    status_timer<=0;status_pending<=1;
                    if(status_pending && !capture_status) coalesced_count<=coalesced_count+1'b1;
                end else status_timer<=status_timer+1'b1;
            end
            if(capture_status) begin
                status_pending<=status_tick;
                record_serial<=record_serial+1'b1;
            end
            if(observe) begin
                seen_count<=seen_count+1'b1;
                if(selected) begin
                    eligible_count<=eligible_count+1'b1;record_serial<=record_serial+1'b1;
                    if(!capture_data) drop_count<=drop_count+1'b1;
                end else if(!c[33] && expected_source!=0 && !run_ok)
                    malformed_count<=malformed_count+1'b1;
                else skipped_count<=skipped_count+1'b1;
                if(accepted && source==1) begin
                    if(imu_phase==IW'(IMU_DIV-1)) imu_phase<=0;
                    else imu_phase<=imu_phase+1'b1;
                end
            end
            case(writer_state)
                W_IDLE: begin
                    if(capture_data) begin
                        writer_state<=W_CHECK;write_selected<=selected;write_is_data<=1;
                        write_length<=data_length;wr_word<=0;
                        words_left<=6'((32'd155+32'(sensor_size))/4);
                    end else if(capture_status) begin
                        writer_state<=W_WRITE;write_is_data<=0;write_length<=76;
                        wr_word<=0;words_left<=18;
                    end
                end
                W_CHECK: begin
                    if(write_selected) begin
                        writer_state<=W_WRITE;wr_word<=1;words_left<=words_left-1'b1;
                    end else writer_state<=W_IDLE;
                end
                W_WRITE: begin
                    if(publish) begin
                        writer_state<=W_IDLE;record_lengths[wr_ptr]<=write_length;
                        wr_ptr<=wr_ptr==PW'(SLOTS-1) ? 0 : wr_ptr+1'b1;
                        if(write_is_data) admit_count<=admit_count+1'b1;
                    end else begin wr_word<=wr_word+1'b1;words_left<=words_left-1'b1;end
                end
                default:writer_state<=W_IDLE;
            endcase
            case({publish,pop})
                2'b10:queue_count<=queue_count+1'b1;
                2'b01:queue_count<=queue_count-1'b1;
                default:begin end
            endcase
            case(tx_state)
                T_IDLE: if(enable && queue_count!=0) begin
                    active_length<=record_lengths[rd_ptr];byte_index<=0;
                    crc_state<='1;tx_state<=T_FETCH;
                end
                T_FETCH:tx_state<=T_LATCH;
                T_LATCH:begin tx_word<=read_word;tx_state<=T_LAUNCH;end
                T_LAUNCH:begin
                    if(byte_index==0) start_pulse<=1;
                    crc_include_byte<=byte_index>=2 && byte_index<raw_length;
                    if(byte_index>=raw_length) crc_state<=crc_state>>8;
                    tx_state<=T_WAIT;
                end
                T_WAIT:if(byte_done) begin
                    if(pop) begin
                        rd_ptr<=rd_ptr==PW'(SLOTS-1) ? 0 : rd_ptr+1'b1;
                        sent_count<=sent_count+1'b1;done_pulse<=1;tx_state<=T_IDLE;
                    end else begin
                        byte_index<=byte_index+1'b1;
                        if(byte_index+1'b1<raw_length && byte_index[1:0]==3)
                            tx_state<=T_FETCH;
                        else tx_state<=T_LAUNCH;
                    end
                end
                default:tx_state<=T_IDLE;
            endcase
        end
    end
endmodule
