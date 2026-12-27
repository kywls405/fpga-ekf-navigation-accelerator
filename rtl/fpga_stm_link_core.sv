`timescale 1ns/1ps
// U63 pure opaque SPI PHY. No Packet/CRC/application/retry interpretation.
module fpga_stm_link_core #(
    parameter integer MAX_BYTES = 769,
    parameter integer SCK_PERIOD_CYCLES = 5,
    parameter integer CS_SETUP_CYCLES = 10,
    parameter integer CS_HOLD_CYCLES = 10,
    parameter integer PREFETCH_TIMEOUT_CYCLES = 100000,
    parameter integer READY_TIMEOUT_CYCLES = 1000000,
    parameter integer RX_TIMEOUT_CYCLES = 1000000,
    parameter integer WIRE_TIMEOUT_CYCLES = 0,
    parameter integer TX_ONLY = 0
)(
    input wire  aclk,
    input wire  aresetn,
    input wire  enable,
    input wire  tx_cmd_valid,
    output wire  tx_cmd_ready,
    input wire [31:0] tx_transfer_id,
    input wire [31:0] tx_generation,
    input wire [15:0] tx_length,
    input wire  tx_byte_valid,
    output wire  tx_byte_ready,
    input wire [7:0] tx_byte_data,
    input wire  tx_byte_last,
    output logic  tx_fault_valid,
    input wire  tx_fault_ready,
    output logic [31:0] tx_fault_id,
    output logic [31:0] tx_fault_generation,
    output logic [7:0] tx_fault_status,
    output logic [15:0] tx_fault_length,
    input wire  tx_cancel_valid,
    output wire  tx_cancel_ready,
    input wire [31:0] tx_cancel_id,
    input wire [31:0] tx_cancel_generation,
    output logic  tx_cancelled_valid,
    input wire  tx_cancelled_ready,
    output logic [31:0] tx_cancelled_id,
    output logic [31:0] tx_cancelled_generation,
    output logic  tx_start,
    output logic  tx_done_pulse,
    output logic [31:0] tx_done_id,
    output logic [31:0] tx_done_generation,
    output logic [7:0] tx_done_status,
    output logic [15:0] tx_done_clocked_length,
    output wire  tx_done_wire_quiescent,
    output logic  rx_meta_valid,
    input wire  rx_meta_ready,
    output logic [31:0] rx_transfer_id,
    output logic [31:0] rx_generation,
    output logic [15:0] rx_request_length,
    output logic [15:0] rx_length,
    output logic [7:0] rx_status,
    output wire  rx_byte_valid,
    input wire  rx_byte_ready,
    output wire [7:0] rx_byte_data,
    output wire  rx_byte_last,
    input wire  rx_discard_valid,
    output wire  rx_discard_ready,
    input wire [31:0] rx_discard_id,
    input wire [31:0] rx_discard_generation,
    input wire  phy_resync_valid,
    output wire  phy_resync_ready,
    output logic  phy_resync_done,
    input wire  stm_rx_ready,
    input wire  stm_miso,
    output logic  stm_cs_n,
    output logic  stm_sclk,
    output logic  stm_mosi,
    output wire  pending,
    output wire  wire_active,
    output logic  rx_timeout_pulse,
    output logic [31:0] accepted_count,
    output logic [31:0] completed_count,
    output logic [31:0] failed_count,
    output logic [31:0] fault_count,
    output logic [31:0] cancel_count,
    output logic [31:0] ready_timeout_count,
    output logic [31:0] wire_timeout_count,
    output logic [31:0] rx_timeout_count,
    output logic [31:0] rx_discard_count
);
    import fpga_stm_link_pkg::*;
    localparam integer LOW_CYCLES=(SCK_PERIOD_CYCLES+1)/2;
    localparam integer HIGH_CYCLES=SCK_PERIOD_CYCLES/2;
    // Internal bounds only: public counters, lengths and T32/G32 ports retain
    // their original widths. No control/handshake/timeout equations are changed.
    function automatic integer count_bits(input logic [63:0] inclusive_max);
        begin
            if(inclusive_max==64'hffffffffffffffff) count_bits=64;
            else if(inclusive_max<64'd1) count_bits=1;
            else count_bits=$clog2(inclusive_max+64'd1);
        end
    endfunction
    // Preserve the original 32-bit unsigned comparison thresholds, including
    // a negative/signed-overflow parameter expression's legacy bit pattern.
    localparam logic [31:0] SETUP_LAST=CS_SETUP_CYCLES-1;
    localparam logic [31:0] HOLD_LAST=CS_HOLD_CYCLES-1;
    localparam logic [31:0] LOW_LAST=LOW_CYCLES-1;
    localparam logic [31:0] HIGH_LAST=HIGH_CYCLES-1;
    localparam logic [31:0] PHASE_LAST_A=(SETUP_LAST>HOLD_LAST)?SETUP_LAST:HOLD_LAST;
    localparam logic [31:0] PHASE_LAST_B=(LOW_LAST>HIGH_LAST)?LOW_LAST:HIGH_LAST;
    localparam logic [31:0] PHASE_LAST_MAX=(PHASE_LAST_A>PHASE_LAST_B)?PHASE_LAST_A:PHASE_LAST_B;
    localparam logic [31:0] READY_LAST=READY_TIMEOUT_CYCLES-1;
    localparam logic [31:0] RX_LAST=RX_TIMEOUT_CYCLES-1;
    localparam logic [63:0] MAX_AUTO_WIRE_LIMIT=64'd8*MAX_BYTES*SCK_PERIOD_CYCLES+
        CS_SETUP_CYCLES+CS_HOLD_CYCLES+64'd2*SCK_PERIOD_CYCLES;
    localparam logic [63:0] MAX_WIRE_LIMIT=(WIRE_TIMEOUT_CYCLES==0)?
        MAX_AUTO_WIRE_LIMIT:(64'd0+WIRE_TIMEOUT_CYCLES);
    localparam integer LENGTH_COUNT_WIDTH=count_bits(64'd0+MAX_BYTES);
    localparam integer PHASE_COUNT_WIDTH=count_bits({32'd0,PHASE_LAST_MAX});
    localparam integer PREFETCH_WAIT_WIDTH=count_bits({32'd0,PREFETCH_TIMEOUT_CYCLES});
    localparam integer READY_WAIT_WIDTH=count_bits({32'd0,READY_LAST});
    localparam integer RX_WAIT_WIDTH=count_bits({32'd0,RX_LAST});
    localparam integer WIRE_WAIT_WIDTH=count_bits(MAX_WIRE_LIMIT);
    typedef enum logic [3:0] {
        IDLE, PREFETCH, WAIT_READY, SETUP, LOW_PHASE, HIGH_PHASE, HOLD_PHASE,
        FAULT, SYNC_LOW, SYNC_HIGH
    } phase_t;
    phase_t phase;
    // Byte-addressed, one TX and one RX working copy. Inference is tool dependent.
    localparam integer TX_ADDR_WIDTH=(MAX_BYTES<=1)?1:$clog2(MAX_BYTES);
    (* ram_style="block" *) logic [7:0] tx_mem [0:MAX_BYTES-1];
    logic [7:0] tx_bram_q, tx_shift, tx_next;
    logic tx_read_pending, tx_next_valid;
    (* ram_style="block" *) logic [7:0] rx_mem [0:MAX_BYTES-1];
    // Synchronous RX RAM plus one-cycle write forwarding. The read address is
    // the public stream index for the cycle after this clock edge.
    logic [TX_ADDR_WIDTH-1:0] rx_read_index_next;
    logic [7:0] rx_bram_q, rx_forward_data;
    logic rx_forward_valid;

    logic [31:0] active_id, active_generation;
    logic [LENGTH_COUNT_WIDTH-1:0] length, prefetched, clocked_bytes;
    logic [TX_ADDR_WIDTH-1:0] byte_index, rx_index;
    logic [2:0] bit_index;
    logic [7:0] rx_shift;
    logic [PHASE_COUNT_WIDTH-1:0] phase_count;
    logic [PREFETCH_WAIT_WIDTH-1:0] prefetch_wait;
    logic [READY_WAIT_WIDTH-1:0] ready_wait;
    logic [RX_WAIT_WIDTH-1:0] rx_wait;
    logic [WIRE_WAIT_WIDTH-1:0] wire_wait;
    logic rx_owned, rx_stream, rx_reported;
    logic abort_pending, cancel_pending;
    logic [7:0] abort_status;
    (* ASYNC_REG="TRUE" *) logic ready_meta, ready_sync;
    logic ready_low_seen;

    (* use_dsp="yes" *) wire [31:0] accepted_count_inc_dsp = accepted_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] completed_count_inc_dsp = completed_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] failed_count_inc_dsp = failed_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] fault_count_inc_dsp = fault_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] cancel_count_inc_dsp = cancel_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] ready_timeout_count_inc_dsp = ready_timeout_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] wire_timeout_count_inc_dsp = wire_timeout_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] rx_timeout_count_inc_dsp = rx_timeout_count + 32'd1;
    (* use_dsp="yes" *) wire [31:0] rx_discard_count_inc_dsp = rx_discard_count + 32'd1;

    wire resources_free = phase==IDLE && (TX_ONLY || !rx_owned) &&
                          !tx_fault_valid && !tx_cancelled_valid;
    assign tx_cmd_ready = aresetn && resources_free && !phy_resync_valid;
    assign phy_resync_ready = aresetn && resources_free && !tx_cmd_valid;
    assign wire_active = !stm_cs_n;
    assign tx_done_wire_quiescent = stm_cs_n && stm_sclk;
    assign pending = aresetn && (phase!=IDLE || (!TX_ONLY && rx_owned) ||
                      tx_fault_valid || tx_cancelled_valid);
    wire active_command = phase==PREFETCH || phase==WAIT_READY ||
        phase==SETUP || phase==LOW_PHASE || phase==HIGH_PHASE ||
        phase==HOLD_PHASE || phase==FAULT;
    assign tx_cancel_ready = aresetn && active_command && !cancel_pending &&
        tx_cancel_id==active_id && tx_cancel_generation==active_generation;
    wire cancel_fire = tx_cancel_valid && tx_cancel_ready;
    wire prefetch_expired = enable && prefetch_wait>=PREFETCH_TIMEOUT_CYCLES;
    assign tx_byte_ready = aresetn && phase==PREFETCH && !cancel_fire && !prefetch_expired;
    assign rx_byte_valid = !TX_ONLY && aresetn && rx_owned && rx_stream;
    assign rx_byte_data = TX_ONLY ? 8'h00 : (rx_forward_valid ? rx_forward_data : rx_bram_q);
    assign rx_byte_last = !TX_ONLY && rx_stream && rx_index==rx_length-1;
    assign rx_discard_ready = !TX_ONLY && aresetn && rx_owned &&
        rx_discard_id==rx_transfer_id && rx_discard_generation==rx_generation;
    wire discard_fire = rx_discard_valid && rx_discard_ready;
    wire [63:0] auto_wire_limit = 64'd8*length*SCK_PERIOD_CYCLES +
        CS_SETUP_CYCLES + CS_HOLD_CYCLES + 2*SCK_PERIOD_CYCLES;
    wire [63:0] wire_limit = WIRE_TIMEOUT_CYCLES==0 ?
        auto_wire_limit : WIRE_TIMEOUT_CYCLES;
    wire regular_wire = phase==SETUP || phase==LOW_PHASE ||
                         phase==HIGH_PHASE || phase==HOLD_PHASE;
    wire wire_timeout = regular_wire && !abort_pending &&
                         wire_wait>=wire_limit-1;
    wire abort_now = abort_pending || cancel_fire || wire_timeout;
    wire [7:0] abort_code_now = cancel_fire ? PHY_CANCELLED :
        (abort_pending ? abort_status : PHY_WIRE_TIMEOUT);

    // Byte-wide synchronous RAM ports. No data-array/output reset is required.
    // PREFETCH and on-wire reads are disjoint, avoiding read/write collisions.
    wire tx_mem_we = tx_byte_valid && tx_byte_ready;
    wire [15:0] tx_next_index = byte_index + 16'd1;
    wire [TX_ADDR_WIDTH-1:0] tx_write_addr = prefetched[TX_ADDR_WIDTH-1:0];
    wire [TX_ADDR_WIDTH-1:0] tx_read_addr = tx_next_index[TX_ADDR_WIDTH-1:0];
    wire tx_read_req = aresetn && phase==LOW_PHASE && bit_index==0 &&
        phase_count==0 && !abort_now &&
        tx_next_index<length && tx_next_index<MAX_BYTES;
    wire tx_take_next = phase==HIGH_PHASE &&
        phase_count>=HIGH_CYCLES-1 && !abort_now &&
        bit_index==7 && byte_index!=length-1;

    always_ff @(posedge aclk) begin
        if(tx_mem_we) tx_mem[tx_write_addr]<=tx_byte_data;
    end
    always_ff @(posedge aclk) begin
        if(tx_read_req) tx_bram_q<=tx_mem[tx_read_addr];
    end

    // First-byte bypass preserves the original CS/first-SCLK schedule, including
    // MAX_BYTES=1 and CS_SETUP_CYCLES=1. Later bytes are fetched while serializing.
    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            tx_shift<=0; tx_next<=0;
            tx_read_pending<=0; tx_next_valid<=0;
        end else begin
            tx_read_pending<=tx_read_req;
            if(tx_read_pending) begin
                tx_next<=tx_bram_q; tx_next_valid<=1;
            end
            if(tx_mem_we && prefetched==0) tx_shift<=tx_byte_data;
            if(phase==HIGH_PHASE && phase_count>=HIGH_CYCLES-1 &&
               !abort_now && !(byte_index==length-1 && bit_index==7)) begin
                if(bit_index==7) begin
                    tx_shift<=tx_next_valid ? tx_next : 8'h00;
                    tx_next_valid<=0;
                end else tx_shift<={tx_shift[6:0],1'b0};
            end
            // Any pending RAM result is local to the active wire attempt.
            // Invalidation wins over a simultaneous RAM response.
            if(!regular_wire || abort_now) begin
                tx_read_pending<=0; tx_next_valid<=0;
            end
        end
    end

    // Match the existing index assignment priorities, including invalid-data
    // observation, zero-length responses, warm reset and discard/consume overlap.
    always_comb begin
        rx_read_index_next=rx_index;
        if(TX_ONLY || !aresetn) rx_read_index_next=0;
        else begin
            if(rx_meta_valid && rx_meta_ready) begin
                if(rx_length==0) begin end
                else rx_read_index_next=0;
            end
            if(rx_byte_valid && rx_byte_ready) begin
                if(rx_byte_last) begin end
                else rx_read_index_next=rx_index+1'b1;
            end
            case(phase)
                WAIT_READY: begin
                    if(cancel_fire) rx_read_index_next=0;
                    else if(enable && ready_sync && ready_low_seen) begin end
                    else if(enable) begin
                        if(ready_wait>=READY_TIMEOUT_CYCLES-1)
                            rx_read_index_next=0;
                    end
                end
                HOLD_PHASE: begin
                    if(phase_count>=CS_HOLD_CYCLES-1) rx_read_index_next=0;
                end
                default: begin end
            endcase
        end
    end
    wire rx_store=!TX_ONLY && aresetn && phase==LOW_PHASE &&
        phase_count>=LOW_CYCLES-1 && bit_index==7;
    wire [7:0] rx_store_data=TX_ONLY ? 8'h00 : {rx_shift[6:0],stm_miso};
    if(!TX_ONLY) begin : g_rx_ram
        always_ff @(posedge aclk) begin
            if(rx_store) rx_mem[byte_index]<=rx_store_data;
            rx_bram_q<=rx_mem[rx_read_index_next];
            rx_forward_valid<=rx_store && byte_index==rx_read_index_next;
            if(rx_store) rx_forward_data<=rx_store_data;
        end
    end

    task automatic fault_event(input logic [7:0] code, input logic [15:0] count);
        begin
            phase<=FAULT; tx_fault_valid<=1;
            tx_fault_id<=active_id; tx_fault_generation<=active_generation;
            tx_fault_status<=code; tx_fault_length<=count;
            fault_count<=fault_count_inc_dsp;
        end
    endtask

    task automatic cancel_ack;
        begin
            tx_cancelled_valid<=1;
            tx_cancelled_id<=active_id;
            tx_cancelled_generation<=active_generation;
            cancel_pending<=0;
        end
    endtask

    task automatic finish_attempt(input logic [7:0] status);
        begin
            stm_cs_n<=1; stm_sclk<=1; stm_mosi<=0;
            tx_done_pulse<=1; tx_done_id<=active_id;
            tx_done_generation<=active_generation;
            tx_done_status<=status; tx_done_clocked_length<=clocked_bytes;
            if(!TX_ONLY) begin
                rx_meta_valid<=1; rx_owned<=1; rx_stream<=0;
                rx_transfer_id<=active_id; rx_generation<=active_generation;
                rx_request_length<=length; rx_length<=clocked_bytes; rx_status<=status;
                rx_index<=0; rx_wait<=0; rx_reported<=0;
            end
            if(status==PHY_OK) completed_count<=completed_count_inc_dsp;
            else failed_count<=failed_count_inc_dsp;
            if(cancel_pending || cancel_fire) cancel_ack();
            phase<=IDLE; abort_pending<=0;
        end
    endtask

    initial begin
        if(MAX_BYTES<1 || MAX_BYTES>65535 || SCK_PERIOD_CYCLES<4 ||
           CS_SETUP_CYCLES<1 || CS_HOLD_CYCLES<1 ||
           PREFETCH_TIMEOUT_CYCLES<1 || READY_TIMEOUT_CYCLES<1 ||
           RX_TIMEOUT_CYCLES<1 || WIRE_TIMEOUT_CYCLES<0)
            $fatal(1,"Invalid pure SPI PHY parameters");
    end

    always_ff @(posedge aclk) begin
        if(TX_ONLY || !aresetn) begin ready_meta<=0;ready_sync<=0;end
        else begin ready_meta<=stm_rx_ready;ready_sync<=ready_meta;end
    end

    always_ff @(posedge aclk) begin
        if(!aresetn) begin
            phase<=IDLE; active_id<=0; active_generation<=0; length<=0;
            prefetched<=0; byte_index<=0; clocked_bytes<=0; rx_index<=0;
            bit_index<=0; rx_shift<=0;
            phase_count<=0; prefetch_wait<=0;ready_wait<=0;wire_wait<=0;
            rx_wait<=0;rx_owned<=0;rx_stream<=0;rx_reported<=0;
            abort_pending<=0;cancel_pending<=0;abort_status<=0;
            ready_low_seen<=0;
            tx_fault_valid<=0;tx_fault_id<=0;tx_fault_generation<=0;
            tx_fault_status<=0;tx_fault_length<=0;
            tx_cancelled_valid<=0;tx_cancelled_id<=0;tx_cancelled_generation<=0;
            tx_start<=0;tx_done_pulse<=0;tx_done_id<=0;tx_done_generation<=0;
            tx_done_status<=0;tx_done_clocked_length<=0;
            rx_meta_valid<=0;rx_transfer_id<=0;rx_generation<=0;
            rx_request_length<=0;rx_length<=0;rx_status<=0;
            phy_resync_done<=0;stm_cs_n<=1;stm_sclk<=1;stm_mosi<=0;
            rx_timeout_pulse<=0;
            accepted_count<=0;completed_count<=0;failed_count<=0;fault_count<=0;
            cancel_count<=0;ready_timeout_count<=0;wire_timeout_count<=0;
            rx_timeout_count<=0;rx_discard_count<=0;
        end else begin
            tx_start<=0;tx_done_pulse<=0;phy_resync_done<=0;rx_timeout_pulse<=0;
            if(!TX_ONLY && !ready_sync) ready_low_seen<=1;
            if(tx_fault_valid && tx_fault_ready) tx_fault_valid<=0;
            if(tx_cancelled_valid && tx_cancelled_ready) tx_cancelled_valid<=0;

            if(!TX_ONLY) begin
                if(rx_owned) begin
                    if(!rx_reported) begin
                        if(rx_wait>=RX_TIMEOUT_CYCLES-1) begin
                            rx_timeout_pulse<=1;rx_reported<=1;
                            rx_timeout_count<=rx_timeout_count_inc_dsp;
                        end else rx_wait<=rx_wait+1'b1;
                    end
                end else begin rx_wait<=0;rx_reported<=0;end
                if(rx_meta_valid && rx_meta_ready) begin
                    rx_meta_valid<=0;
                    if(rx_length==0) rx_owned<=0;
                    else begin rx_stream<=1;rx_index<=0;end
                end
                if(rx_byte_valid && rx_byte_ready) begin
                    if(rx_byte_last) begin rx_owned<=0;rx_stream<=0;end
                    else rx_index<=rx_index+1'b1;
                end
                // Explicit discard wins if the caller also offers a consumption edge.
                if(discard_fire) begin
                    rx_owned<=0;rx_stream<=0;rx_meta_valid<=0;
                    rx_discard_count<=rx_discard_count_inc_dsp;
                end
            end

            if(regular_wire) wire_wait<=wire_wait+1'b1;
            else wire_wait<=0;
            if(wire_timeout) begin
                abort_pending<=1;abort_status<=PHY_WIRE_TIMEOUT;
                wire_timeout_count<=wire_timeout_count_inc_dsp;
            end
            if(cancel_fire) begin
                cancel_pending<=1;cancel_count<=cancel_count_inc_dsp;
                if(regular_wire) begin
                    abort_pending<=1;abort_status<=PHY_CANCELLED;
                end
            end

            case(phase)
                IDLE: begin
                    if(tx_cmd_valid && tx_cmd_ready) begin
                        active_id<=tx_transfer_id;active_generation<=tx_generation;
                        length<=tx_length;prefetched<=0;clocked_bytes<=0;
                        byte_index<=0;bit_index<=0;rx_shift<=0;
                        prefetch_wait<=0;ready_wait<=0;
                        abort_pending<=0;cancel_pending<=0;
                        accepted_count<=accepted_count_inc_dsp;
                        if(tx_length==0 || tx_length>MAX_BYTES) begin
                            phase<=FAULT;tx_fault_valid<=1;
                            tx_fault_id<=tx_transfer_id;
                            tx_fault_generation<=tx_generation;
                            tx_fault_status<=FAULT_LENGTH_RANGE;tx_fault_length<=0;
                            fault_count<=fault_count_inc_dsp;
                        end else phase<=PREFETCH;
                    end else if(phy_resync_valid && phy_resync_ready) begin
                        if(TX_ONLY) phy_resync_done<=1;
                        else begin
                            stm_cs_n<=0;stm_sclk<=1;stm_mosi<=0;
                            phase_count<=0;ready_low_seen<=0;phase<=SYNC_LOW;
                        end
                    end
                end
                PREFETCH: begin
                    if(cancel_fire) begin
                        tx_fault_valid<=0;phase<=IDLE;cancel_ack();
                    end else if(prefetch_expired) begin
                        fault_event(FAULT_PREFETCH_TIMEOUT,prefetched);
                    end else if(tx_byte_valid && tx_byte_ready) begin
                        prefetched<=prefetched+1'b1;
                        if(tx_byte_last && prefetched!=length-1)
                            fault_event(FAULT_EARLY_LAST,prefetched+1'b1);
                        else if(prefetched==length-1) begin
                            if(!tx_byte_last)
                                fault_event(FAULT_MISSING_LAST,prefetched+1'b1);
                            else begin phase<=WAIT_READY;ready_wait<=0;end
                        end
                        if(enable) prefetch_wait<=prefetch_wait+1'b1;
                    end else if(enable) begin
                        prefetch_wait<=prefetch_wait+1'b1;
                    end
                end
                FAULT: if(cancel_fire) begin
                    tx_fault_valid<=0;phase<=IDLE;cancel_ack();
                end
                WAIT_READY: begin
                    if(cancel_fire) finish_attempt(PHY_CANCELLED);
                    else if(enable && (TX_ONLY || (ready_sync && ready_low_seen))) begin
                        stm_cs_n<=0;stm_sclk<=1;stm_mosi<=0;
                        phase_count<=0;ready_low_seen<=0;
                        tx_start<=1;phase<=SETUP;
                    end else if(!TX_ONLY && enable) begin
                        if(ready_wait>=READY_TIMEOUT_CYCLES-1) begin
                            ready_timeout_count<=ready_timeout_count_inc_dsp;
                            finish_attempt(PHY_READY_TIMEOUT);
                        end else ready_wait<=ready_wait+1'b1;
                    end
                end
                SETUP: begin
                    if(phase_count>=CS_SETUP_CYCLES-1) begin
                        phase_count<=0;
                        if(abort_now) phase<=HOLD_PHASE;
                        else begin
                            stm_sclk<=0;stm_mosi<=tx_shift[7];
                            phase<=LOW_PHASE;
                        end
                    end else phase_count<=phase_count+1'b1;
                end
                LOW_PHASE: begin
                    if(phase_count>=LOW_CYCLES-1) begin
                        phase_count<=0;stm_sclk<=1;
                        if(!TX_ONLY) rx_shift<={rx_shift[6:0],stm_miso};
                        // The eighth sampling edge completes a MOSI byte in either mode.
                        if(bit_index==7) clocked_bytes<=clocked_bytes+1'b1;
                        phase<=HIGH_PHASE;
                    end else phase_count<=phase_count+1'b1;
                end
                HIGH_PHASE: begin
                    if(phase_count>=HIGH_CYCLES-1) begin
                        phase_count<=0;
                        if(abort_now || (byte_index==length-1 && bit_index==7))
                            phase<=HOLD_PHASE;
                        else begin
                            if(bit_index==7) begin
                                byte_index<=byte_index+1'b1;bit_index<=0;
                                stm_mosi<=tx_next_valid ? tx_next[7] : 1'b0;
                            end else begin
                                bit_index<=bit_index+1'b1;
                                stm_mosi<=tx_shift[6];
                            end
                            stm_sclk<=0;phase<=LOW_PHASE;
                        end
                    end else phase_count<=phase_count+1'b1;
                end
                HOLD_PHASE: begin
                    if(phase_count>=CS_HOLD_CYCLES-1) begin
                        phase_count<=0;
                        finish_attempt(abort_now ? abort_code_now : PHY_OK);
                    end else phase_count<=phase_count+1'b1;
                end
                SYNC_LOW: begin
                    if(phase_count>=CS_SETUP_CYCLES-1) begin
                        phase_count<=0;stm_cs_n<=1;phase<=SYNC_HIGH;
                    end else phase_count<=phase_count+1'b1;
                end
                SYNC_HIGH: begin
                    if(phase_count>=CS_HOLD_CYCLES-1) begin
                        phase_count<=0;phy_resync_done<=1;phase<=IDLE;
                    end else phase_count<=phase_count+1'b1;
                end
                default: begin
                    phase<=IDLE;stm_cs_n<=1;stm_sclk<=1;stm_mosi<=0;
                end
            endcase
        end
    end
endmodule
