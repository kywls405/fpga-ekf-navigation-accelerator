`timescale 1ns/1ps
// Whole-navigation ownership controller. Session supply and coordinated reset
// are explicit external operations; a PHY recovery never resets this state.
module nav_control_core #(
    parameter integer INGRESS_DEPTH=16,
    parameter integer IMU_BURST_LIMIT=4,
    parameter integer EKF_ENGINE_TIMEOUT_CYCLES=10000000,
    parameter bit UNIT_STEP_TICKS=1'b0
)(
    input wire aclk,aresetn,enable,test_mode,
    input wire [63:0] time_ticks,
    input wire [31:0] run_epoch,
    input wire run_epoch_valid,session_confirmed,
    input wire [1023:0] s_data,
    input wire [127:0] s_keep,
    input wire [7:0] s_source,
    input wire s_valid,s_last,
    output wire s_ready,
    output wire job_reserve_valid,
    input wire job_reserve_ready,
    output packet_ekf_engine_pkg::ekf_engine_context_t job_context,
    output wire job_init_imu_tag_valid,
    output wire [128:0] job_init_imu_tag,
    output logic ekf_engine_ap_start,
    input wire ekf_engine_ap_ready,ekf_engine_ap_done,
    output wire ekf_engine_init_record,
    output wire [31:0] ekf_engine_command,
    output wire [2462:0] ekf_engine_initial_state,
    output wire [1211:0] ekf_engine_input_r,
    output wire [1244:0] ekf_engine_init_input,
    input wire response_valid,
    output wire response_ready,
    input packet_ekf_engine_pkg::ekf_engine_snapshot_t response_snapshot,
    output wire run_enabled,faulted,
    output logic [31:0] fault_flags,init_stage,
    output logic [2462:0] initial_cache,
    output logic initial_cache_valid,
    output logic [128:0] last_init_imu_tag,
    output logic last_init_imu_valid,
    output wire [127:0] ingress_levels,ingress_accepted,ingress_popped,ingress_blocked,
    output logic [127:0] inactive_counts,prestage_counts,dispatched_counts,
    output wire [31:0] unknown_source_count,
    output logic [31:0] reserve_count,launch_count,response_count,timeout_count,
    output logic [31:0] numeric_commit_count,time_rebased_count,
    output logic [31:0] future_result_count,invalid_result_count,
    output logic [31:0] future_hold_cycles
);
    import packet_types_pkg::*;
    import packet_ekf_engine_pkg::*;
    typedef enum logic [2:0] {BOOT,SELECT_JOB,RESERVE_JOB,WAIT_RESULT,WAIT_RETIRE,STOPPED,COMMIT_JOB,APPLY_RESULT} state_t;
    typedef enum logic [1:0] {CLEAR_INIT,COLLECT_INIT,LOAD_INIT,RUN_FILTER} mode_t;
    state_t state;
    mode_t mode;
    logic epoch_locked,response_seen;
    logic [31:0] epoch_q,next_work_id,wait_cycles;
    logic [63:0] last_ticks,stage_fence,prediction_ticks;
    logic prediction_valid;
    logic [31:0] imu_burst;
    logic [1:0] correction_rr;
    ekf_engine_context_t request_q,launched_context;
    logic [2462:0] initial_q;
    logic [1211:0] run_q;
    logic [1244:0] init_q;
    wire [3:0] head_valid,head_last;
    wire [4095:0] head_data;
    wire [511:0] head_keep;
    logic [3:0] pop;
    wire time_backwards;
    generate
        if(UNIT_STEP_TICKS)begin : local_counter_wrap
            // With a reset shared by the counter and the epoch latch, a
            // one-tick step can go backwards only when bit 63 falls at wrap.
            assign time_backwards=last_ticks[63] && !time_ticks[63];
        end else begin : external_tick_direction
            nav_time_lt64 check_time_direction(.lhs(time_ticks),.rhs(last_ticks),.lt(time_backwards));
        end
    endgenerate
    wire [31:0] environment_faults=
        ((epoch_locked && (!run_epoch_valid || run_epoch!=epoch_q)) ? 32'd1 : 32'd0) |
        ((epoch_locked && time_backwards) ? 32'd2 : 32'd0) |
        ((aresetn && ekf_engine_ap_done && state!=WAIT_RESULT && state!=APPLY_RESULT && state!=WAIT_RETIRE) ? 32'd128 : 32'd0);
    wire [3:0] format_valid,sample_valid;
    wire [255:0] head_source_ticks;
    wire [63:0] head_baro_acquisition;
    wire [3:0] time_before_fence,time_after_prediction;
    nav_ingress_checked #(.DEPTH(INGRESS_DEPTH)) ingress(
        .aclk(aclk),.aresetn(aresetn),.enable(enable && epoch_locked && !faulted),
        .s_data(s_data),.s_keep(s_keep),.s_source(s_source),.s_valid(s_valid),.s_last(s_last),.s_ready(s_ready),
        .pop(pop),.head_format_valid(format_valid),.head_sample_valid(sample_valid),.head_valid(head_valid),.head_data(head_data),.head_keep(head_keep),.head_last(head_last),
        .head_source_ticks(head_source_ticks),.head_baro_acquisition(head_baro_acquisition),
        .levels(ingress_levels),.accepted_counts(ingress_accepted),.popped_counts(ingress_popped),
        .blocked_cycles(ingress_blocked),.unknown_source_count(unknown_source_count));
    wire [128:0] tag[0:3];
    wire [63:0] acquisition[0:3];
    wire [1211:0] mapped_run[0:3];
    wire [1244:0] mapped_init[0:3];
    wire [31:0] mapped_command[0:3];
    wire [7:0] mapped_operation[0:3],mapped_schema[0:3],mapped_length[0:3];
    wire [343:0] mapped_observation[0:3];
    for(genvar g=0;g<4;g++)begin:mapper
        nav_time_lt64 before_fence(.lhs(acquisition[g]),.rhs(stage_fence),.lt(time_before_fence[g]));
        nav_time_lt64 after_prediction(.lhs(prediction_ticks),.rhs(tag[g][63:0]),.lt(time_after_prediction[g]));
        nav_native_mapper_checked map(.source(8'(g+1)),.data(head_data[g*1024+:1024]),
            .keep(head_keep[g*128+:128]),.last(head_last[g]),.run_epoch(epoch_q),
            .cached_format_valid(format_valid[g]),.cached_sample_valid(sample_valid[g]),
            .cached_source_ticks(head_source_ticks[g*64+:64]),
            .cached_acquisition_start(g==3 ? head_baro_acquisition : head_source_ticks[g*64+:64]),
            .format_valid(),.sample_valid(),.sample_tag(tag[g]),
            .acquisition_start(acquisition[g]),.run_input(mapped_run[g]),.init_input(mapped_init[g]),
            .run_command(mapped_command[g]),.operation(mapped_operation[g]),
            .observation(mapped_observation[g]),.observation_schema(mapped_schema[g]),
            .observation_length(mapped_length[g]));
    end
    logic [2:0] active_source;
    logic [3:0] eligible,future;
    integer chosen,candidate;
    logic [3:0] chosen_onehot;
    logic [3:0] selected_q;
    logic [3:0] inactive_plan,prestage_plan,inactive_pop_q,prestage_pop_q;
    logic [3:0] discard_pop;
    logic [31:0] discard_stage_q;
    wire selects_sensor=mode==COLLECT_INIT || mode==RUN_FILTER;
    always_comb begin
        // A stage transition invalidates a discard planned for the previous fence.
        discard_pop=0;
        if(mode==COLLECT_INIT && init_stage==discard_stage_q && epoch_locked && !faulted)
            discard_pop=inactive_pop_q | prestage_pop_q;
        pop=discard_pop;
        if(state==COMMIT_JOB && enable && session_confirmed && !faulted)
            pop=pop | selected_q;
    end
    always_comb begin
        case(init_stage)
            0:active_source=1;1,2:active_source=4;3:active_source=3;4:active_source=2;
            default:active_source=0;
        endcase
        inactive_plan=0;prestage_plan=0;eligible=0;future=0;chosen=-1;candidate=0;chosen_onehot=0;
        for(int i=0;i<4;i++)begin
            // A committed pop changes this head on the next edge.
            if(head_valid[i] && !pop[i])begin
                if(mode==COLLECT_INIT)begin
                    if(i+1!=active_source)begin
                        if(epoch_locked && !faulted)inactive_plan[i]=1;
                    end else if(time_before_fence[i])begin
                        if(epoch_locked && !faulted)prestage_plan[i]=1;
                    end else eligible[i]=1;
                end else if(mode==RUN_FILTER)begin
                    future[i]=i!=0 && sample_valid[i] && prediction_valid && time_after_prediction[i];
                    eligible[i]=!future[i];
                end
            end
        end
        // INIT selection is lane-local: no dynamic eligible read followed by a onehot write.
        if(mode==COLLECT_INIT && active_source!=0)begin
            for(int i=0;i<4;i++)begin
                if(active_source==3'(i+1) && eligible[i])chosen_onehot[i]=1'b1;
            end
        end
        if(mode==RUN_FILTER)begin
            if(eligible[0] && imu_burst<IMU_BURST_LIMIT)chosen_onehot=4'b0001;
            else begin
                case(correction_rr)
                    2'd0,2'd3:begin
                        candidate=3;
                        if(eligible[1])chosen_onehot=4'b0010;
                        else if(eligible[2])chosen_onehot=4'b0100;
                        else if(eligible[3])chosen_onehot=4'b1000;
                    end
                    2'd1:begin
                        candidate=1;
                        if(eligible[2])chosen_onehot=4'b0100;
                        else if(eligible[3])chosen_onehot=4'b1000;
                        else if(eligible[1])chosen_onehot=4'b0010;
                    end
                    2'd2:begin
                        candidate=2;
                        if(eligible[3])chosen_onehot=4'b1000;
                        else if(eligible[1])chosen_onehot=4'b0010;
                        else if(eligible[2])chosen_onehot=4'b0100;
                    end
                    default:begin
                        for(int offset=0;offset<3;offset++)begin
                            candidate=1+((int'(correction_rr)+offset)%3);
                            if(chosen_onehot==0 && eligible[candidate])chosen_onehot[candidate]=1'b1;
                        end
                    end
                endcase
                if(chosen_onehot==0 && eligible[0])chosen_onehot=4'b0001;
            end
        end
        // Data is captured when the stored selection commits, with the same pop.
        case(selected_q)
            4'b0001:chosen=0;
            4'b0010:chosen=1;
            4'b0100:chosen=2;
            4'b1000:chosen=3;
            default:chosen=-1;
        endcase
    end
    always_comb begin
        job_context=request_q;
        // Valid is emitted only with ready. The reserve edge defines this time.
        if(state==RESERVE_JOB && job_reserve_ready)
            job_context.descriptor.accepted_ticks=time_ticks;
    end
    assign job_reserve_valid=aresetn && enable && !faulted && session_confirmed &&
        state==RESERVE_JOB && job_reserve_ready;
    assign job_init_imu_tag_valid=last_init_imu_valid;
    assign job_init_imu_tag=last_init_imu_tag;
    assign ekf_engine_init_record=request_q.init_record;
    assign ekf_engine_command=request_q.command;
    assign ekf_engine_initial_state=initial_q;
    assign ekf_engine_input_r=run_q;
    assign ekf_engine_init_input=init_q;
    assign response_ready=aresetn && response_seen;
    assign faulted=(fault_flags|environment_faults)!=0;
    assign run_enabled=epoch_locked && mode==RUN_FILTER && !faulted;
    // The Packet capture remains stable until response_ready. Register checks
    // and scalar decisions before they drive the wide cache enables.
    wire prepare_response=state==WAIT_RESULT && response_valid && !response_seen;
    localparam int CHECK_WIDTH=64;
    localparam int REQUEST_BITS=$bits(ekf_engine_context_t);
    localparam int REQUEST_CHUNKS=(REQUEST_BITS+CHECK_WIDTH-1)/CHECK_WIDTH;
    localparam int INIT_BITS=2463,INIT_CHUNKS=(INIT_BITS+CHECK_WIDTH-1)/CHECK_WIDTH;
    wire [REQUEST_BITS-1:0] response_request=response_snapshot.request;
    wire [REQUEST_BITS-1:0] launched_request=launched_context;
    logic [REQUEST_CHUNKS-1:0] request_equal;
    logic [INIT_CHUNKS-1:0] initial_equal;
    for(genvar chunk=0;chunk<REQUEST_CHUNKS;chunk++)begin : response_check
        localparam int OFFSET=chunk*CHECK_WIDTH;
        localparam int WIDTH=REQUEST_BITS-OFFSET<CHECK_WIDTH ? REQUEST_BITS-OFFSET : CHECK_WIDTH;
        always_ff @(posedge aclk)
            if(prepare_response)request_equal[chunk]<=
                response_request[OFFSET+:WIDTH]==launched_request[OFFSET+:WIDTH];
    end
    // Both INIT operands are held through the Load job and response.
    for(genvar chunk=0;chunk<INIT_CHUNKS;chunk++)begin : initial_check
        localparam int OFFSET=chunk*CHECK_WIDTH;
        localparam int WIDTH=INIT_BITS-OFFSET<CHECK_WIDTH ? INIT_BITS-OFFSET : CHECK_WIDTH;
        always_ff @(posedge aclk)initial_equal[chunk]<=
            initial_q[OFFSET+:WIDTH]==initial_cache[OFFSET+:WIDTH];
    end
    logic [31:0] response_status,reported_stage;
    logic [63:0] response_ticks;
    logic [4:0] response_result_flags;
    logic response_no_fault,response_allowed,response_is_init,response_init_valid;
    always_ff @(posedge aclk)begin
        if(prepare_response)begin
            response_status<=response_snapshot.request.init_record ? response_snapshot.raw.info[31:0] :
                response_snapshot.raw.result[31:0];
            reported_stage<=response_snapshot.raw.info[224:193];
            response_ticks<=time_ticks;
            response_result_flags<=response_snapshot.raw.result[36:32];
            response_no_fault<=response_snapshot.faults==0;
            response_allowed<=!faulted;
            response_is_init<=response_snapshot.request.init_record;
            response_init_valid<=response_snapshot.raw.info[257];
        end
    end
    wire response_ok=response_no_fault && (&request_equal);
    wire time_basis_event=response_ok && !response_is_init &&
        launched_context.command==1 && response_status==6 &&
        response_result_flags[4] && response_result_flags[0] && !response_result_flags[3];
    wire job_fire=job_reserve_valid && job_reserve_ready;
    always_ff @(posedge aclk)begin
        if(!aresetn)begin
            state<=BOOT;mode<=CLEAR_INIT;epoch_locked<=0;epoch_q<=0;next_work_id<=1;
            request_q<='0;launched_context<='0;initial_q<=0;run_q<=0;init_q<=0;
            ekf_engine_ap_start<=0;response_seen<=0;fault_flags<=0;init_stage<=0;
            initial_cache<=0;initial_cache_valid<=0;last_init_imu_tag<=0;last_init_imu_valid<=0;
            last_ticks<=0;stage_fence<=0;prediction_ticks<=0;prediction_valid<=0;
            selected_q<=0;inactive_pop_q<=0;prestage_pop_q<=0;discard_stage_q<=0;
            imu_burst<=0;correction_rr<=0;wait_cycles<=0;
            inactive_counts<=0;prestage_counts<=0;dispatched_counts<=0;
            reserve_count<=0;launch_count<=0;response_count<=0;timeout_count<=0;
            numeric_commit_count<=0;time_rebased_count<=0;future_result_count<=0;
            invalid_result_count<=0;future_hold_cycles<=0;
        end else begin
            fault_flags<=fault_flags|environment_faults;
            inactive_pop_q<=inactive_plan;
            prestage_pop_q<=prestage_plan;
            discard_stage_q<=init_stage;
            if(epoch_locked)begin
                last_ticks<=time_ticks;
            end
            if(ekf_engine_ap_start && ekf_engine_ap_ready)ekf_engine_ap_start<=0;
            if(response_seen && !response_valid)response_seen<=0;
            if(mode==RUN_FILTER && |future)future_hold_cycles<=future_hold_cycles+1;
            for(int i=0;i<4;i++)if(pop[i])begin
                if(discard_pop[i] && inactive_pop_q[i])inactive_counts[i*32+:32]<=inactive_counts[i*32+:32]+1;
                else if(discard_pop[i] && prestage_pop_q[i])prestage_counts[i*32+:32]<=prestage_counts[i*32+:32]+1;
                else dispatched_counts[i*32+:32]<=dispatched_counts[i*32+:32]+1;
            end
            case(state)
                BOOT:if(enable && run_epoch_valid && session_confirmed)begin
                    epoch_q<=run_epoch;epoch_locked<=1;last_ticks<=time_ticks;
                    state<=SELECT_JOB;
                end
                SELECT_JOB, COMMIT_JOB:begin
                    if(faulted)state<=STOPPED;
                    else if(state==COMMIT_JOB && (!enable || !session_confirmed))state<=SELECT_JOB;
                    else if(state==SELECT_JOB && selects_sensor)begin
                        if(enable && session_confirmed && |chosen_onehot)begin
                            selected_q<=chosen_onehot;
                            state<=COMMIT_JOB;
                        end
                    end else if(enable && session_confirmed)begin
                        request_q<='0;run_q<=0;init_q<=0;initial_q<=0;
                        request_q.descriptor.work_id<=next_work_id;
                        request_q.descriptor.epoch<=epoch_q;
                        request_q.descriptor.test_mode<=test_mode;
                        if(mode==CLEAR_INIT)begin
                            request_q.init_record<=1;request_q.descriptor.operation<=19;
                            init_q[0]<=1;
                        end else if(mode==LOAD_INIT)begin
                            request_q.command<=0;request_q.descriptor.operation<=16;
                            initial_q<=initial_cache;
                        end else begin
                            request_q.init_record<=mode==COLLECT_INIT;
                            request_q.command<=mode==COLLECT_INIT ? 0 : mapped_command[chosen];
                            request_q.check_echo<=1;
                            request_q.descriptor.source<=8'(chosen+1);
                            request_q.descriptor.operation<=mode==COLLECT_INIT ? 19 : mapped_operation[chosen];
                            request_q.descriptor.sample_ticks<=tag[chosen][63:0];
                            request_q.descriptor.sample_seq<=tag[chosen][95:64];
                            request_q.descriptor.observation_valid<=sample_valid[chosen];
                            request_q.descriptor.observation_schema<=mapped_schema[chosen];
                            request_q.descriptor.observation_length<=mapped_length[chosen];
                            request_q.descriptor.observation_bits<=mapped_observation[chosen];
                            if(mode==COLLECT_INIT)init_q<=mapped_init[chosen];
                            else run_q<=mapped_run[chosen];
                            if(mode==RUN_FILTER)begin
                                if(chosen==0)begin if(imu_burst<IMU_BURST_LIMIT)imu_burst<=imu_burst+1;end
                                else begin
                                    imu_burst<=0;
                                    case(chosen)
                                        1:correction_rr<=2'd1;
                                        2:correction_rr<=2'd2;
                                        3:correction_rr<=2'd0;
                                        default:correction_rr<=correction_rr;
                                    endcase
                                end
                            end
                        end
                        state<=RESERVE_JOB;
                    end
                end
                RESERVE_JOB:begin
                    if(faulted)state<=STOPPED;
                    else if(job_fire)begin
                        launched_context<=job_context;ekf_engine_ap_start<=1;wait_cycles<=0;
                        request_q.descriptor.accepted_ticks<=time_ticks;
                        reserve_count<=reserve_count+1;launch_count<=launch_count+1;
                        next_work_id<=next_work_id+1;state<=WAIT_RESULT;
                    end
                end
                WAIT_RESULT:begin
                    if(wait_cycles<EKF_ENGINE_TIMEOUT_CYCLES)wait_cycles<=wait_cycles+1;
                    if(wait_cycles==EKF_ENGINE_TIMEOUT_CYCLES-1 && !response_valid)begin
                        fault_flags<=fault_flags|environment_faults|4;timeout_count<=timeout_count+1;
                    end
                    if(prepare_response)begin
                        response_count<=response_count+1;state<=APPLY_RESULT;
                    end
                end
                APPLY_RESULT:begin
                    response_seen<=1;state<=WAIT_RETIRE;
                    if(!response_ok)fault_flags<=fault_flags|environment_faults|8;
                    else if(response_allowed)begin
                        if(mode==CLEAR_INIT)begin
                            if(response_status!=2 || reported_stage!=0)fault_flags<=fault_flags|environment_faults|16;
                            else begin mode<=COLLECT_INIT;init_stage<=0;stage_fence<=response_ticks;end
                        end else if(mode==COLLECT_INIT)begin
                            if(launched_context.descriptor.source==1 && response_status==2 &&
                                launched_context.descriptor.observation_valid)begin
                                last_init_imu_tag<=descriptor_tag(launched_context.descriptor);
                                last_init_imu_valid<=1;
                            end
                            if(reported_stage==5 && response_status==1 && response_init_valid)begin
                                initial_cache<={response_snapshot.raw.baro_reference,response_snapshot.raw.gps_reference,
                                    response_snapshot.raw.mag_tag,response_snapshot.raw.imu_tag,response_snapshot.raw.pdiag_bits,
                                    response_snapshot.raw.state_bits,response_snapshot.raw.state_stamp,response_snapshot.raw.info[257]};
                                initial_cache_valid<=1;init_stage<=5;mode<=LOAD_INIT;
                            end else if(reported_stage>=init_stage && reported_stage<=4)begin
                                if(reported_stage!=init_stage)begin init_stage<=reported_stage;stage_fence<=response_ticks;end
                                if(response_status!=2)invalid_result_count<=invalid_result_count+1;
                            end else fault_flags<=fault_flags|environment_faults|16;
                        end else if(mode==LOAD_INIT)begin
                            if(initial_cache_valid && (&initial_equal) && response_status==1 && response_result_flags[0])begin
                                mode<=RUN_FILTER;prediction_ticks<=response_snapshot.raw.state_stamp[63:0];prediction_valid<=1;
                            end else fault_flags<=fault_flags|environment_faults|32;
                        end else begin
                            if(response_status==1 && response_result_flags[3])numeric_commit_count<=numeric_commit_count+1;
                            if(time_basis_event)time_rebased_count<=time_rebased_count+1;
                            if(response_status==13)future_result_count<=future_result_count+1;
                            if(response_status!=1 && !time_basis_event)
                                invalid_result_count<=invalid_result_count+1;
                            if(launched_context.command==1 &&
                                (response_status==1 || time_basis_event))begin
                                prediction_ticks<=response_snapshot.raw.state_stamp[63:0];prediction_valid<=1;
                            end
                        end
                    end
                end
                WAIT_RETIRE:if(!response_valid && !ekf_engine_ap_done && !ekf_engine_ap_start)begin
                    if(next_work_id==0)begin fault_flags<=fault_flags|environment_faults|64;state<=STOPPED;end
                    else if(fault_flags!=0)state<=STOPPED;
                    else state<=SELECT_JOB;
                end
                STOPPED:begin end
                default:state<=STOPPED;
            endcase
        end
    end
    initial if(IMU_BURST_LIMIT<1 || EKF_ENGINE_TIMEOUT_CYCLES<2)$fatal(1,"NAV_CONTROL_PARAMETER");
endmodule

module nav_time_lt64(input wire [63:0] lhs,rhs,output wire lt);
    (* keep="true" *) wire [3:0] less;
    (* keep="true" *) wire [3:1] equal;
    for(genvar c=0;c<4;c++)begin:chunk
        assign less[c]=lhs[c*16+:16]<rhs[c*16+:16];
        if(c>0)assign equal[c]=lhs[c*16+:16]==rhs[c*16+:16];
    end
    wire ordered_less=less[3] || (equal[3] && less[2]) ||
        (equal[3] && equal[2] && less[1]) ||
        (equal[3] && equal[2] && equal[1] && less[0]);
    assign lt=ordered_less ^ ((^lhs)^(^lhs)) ^ ((^rhs)^(^rhs));
endmodule
