`timescale 1ns/1ps
// Native records remain unchanged. This boundary only packs EKF_ENGINE fields.
module nav_native_mapper_checked (
    input wire [7:0] source,
    input wire [1023:0] data,
    input wire [127:0] keep,
    input wire last,
    input wire [31:0] run_epoch,
    input wire cached_format_valid,cached_sample_valid,
    input wire [63:0] cached_source_ticks,cached_acquisition_start,
    output wire format_valid, sample_valid,
    output wire [128:0] sample_tag,
    output wire [63:0] acquisition_start,
    output logic [1211:0] run_input,
    output logic [1244:0] init_input,
    output logic [31:0] run_command,
    output logic [7:0] operation,
    output logic [343:0] observation,
    output wire [7:0] observation_schema, observation_length
);
    import sensor_hub_pkg::*;
    assign format_valid = cached_format_valid;
    assign sample_valid = cached_sample_valid;
    assign sample_tag = {sample_valid,run_epoch,source_sequence(source,data),
                         cached_source_ticks};
    assign acquisition_start = cached_acquisition_start;
    assign observation_schema = source_ok(source) ? 8'h10+source : 0;
    assign observation_length = source==SOURCE_IMU ? 24 : source==SOURCE_GNSS ? 43 :
                                source==SOURCE_MAG ? 12 : source==SOURCE_BARO ? 8 : 0;
    logic [320:0] imu;
    logic [472:0] gps;
    logic [192:0] baro;
    logic [224:0] mag;
    always_comb begin
        imu='0;gps='0;baro='0;mag='0;
        run_command=0;operation=0;observation='0;
        case(source)
            SOURCE_IMU: begin
                imu={data[287:96],sample_tag};
                observation[191:0]=data[287:96];
                run_command=1;operation=1;
            end
            SOURCE_GNSS: begin
                // raw order: fixType,flags,numSV,iTOW,lon,lat,hMSL,hAcc,vAcc,
                // velN,velE,velD,sAcc. Every signed integer keeps its bits.
                observation={data[863:832],data[767:736],data[735:704],
                    data[703:672],data[671:640],data[639:608],data[607:576],
                    data[543:512],data[511:480],data[319:288],
                    data[479:472],data[463:456],data[455:448]};
                gps={observation,sample_tag};
                run_command=2;operation=2;
            end
            SOURCE_MAG: begin
                observation[95:0]=data[287:192];
                mag={data[287:192],sample_tag};
                run_command=4;operation=3;
            end
            SOURCE_BARO: begin
                observation[63:0]={data[127:96],data[159:128]};
                baro={data[127:96],data[159:128],sample_tag};
                run_command=3;operation=4;
            end
            default:;
        endcase
        run_input={mag,baro,gps,imu};
        init_input={gps,mag,baro,imu,24'b0,source,1'b0};
    end
endmodule
