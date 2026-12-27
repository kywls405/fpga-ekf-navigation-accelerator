package sensor_hub_pkg;
    localparam logic [7:0] SOURCE_IMU=1, SOURCE_GNSS=2, SOURCE_MAG=3, SOURCE_BARO=4;
    localparam logic [7:0] IMU_SI_VERSION=2;
    localparam logic [7:0] BARO_SI_VERSION=3;
    function automatic logic imu_si_layout(input logic [1023:0] data);
        return data[31:0]==32'h31554d49 && data[63:56]==IMU_SI_VERSION;
    endfunction
    function automatic logic imu_si_finite(input logic [1023:0] data);
        logic finite_values;finite_values=1;
        for(int axis=0;axis<6;axis++)
            if(data[(12+axis*4)*8+23+:8]==8'hff) finite_values=0;
        return finite_values;
    endfunction
    function automatic logic mag_tesla_layout(input logic [1023:0] data);
        return data[31:0]==32'h4d414702;
    endfunction
    function automatic logic mag_tesla_finite(input logic [1023:0] data);
        logic finite_values;finite_values=1;
        for(int axis=0;axis<3;axis++)
            if(data[(24+axis*4)*8+23+:8]==8'hff) finite_values=0;
        return finite_values;
    endfunction
    function automatic logic baro_si_layout(input logic [1023:0] data);
        return data[31:0]==32'h33524142 && data[63:56]==BARO_SI_VERSION;
    endfunction
    function automatic logic baro_si_finite(input logic [1023:0] data);
        return data[12*8+23+:8]!=8'hff && data[16*8+23+:8]!=8'hff;
    endfunction
    function automatic logic source_ok(input logic [7:0] source);
        return source>=1 && source<=4;
    endfunction
    function automatic integer payload_bytes(input logic [7:0] source);
        return source==SOURCE_GNSS ? 128 : 64;
    endfunction
    function automatic logic format_ok(input logic [7:0] source,
        input logic [1023:0] data,input logic [127:0] keep,input logic last);
        logic magic_ok;
        case(source)
          SOURCE_IMU: magic_ok=imu_si_layout(data);
          SOURCE_GNSS: magic_ok=data[23:0]==24'h014e47;
          SOURCE_MAG: magic_ok=mag_tesla_layout(data);
          SOURCE_BARO: magic_ok=baro_si_layout(data);
          default: magic_ok=0;
        endcase
        return magic_ok && last && (source==SOURCE_GNSS ?
            keep=={128{1'b1}} : (keep=={64'b0,{64{1'b1}}} && data[1023:512]==0));
    endfunction
    // Native validity only. Reference initialization/calibration/age checks are
    // still required by the future navigation adapter.
    function automatic logic native_valid(input logic [7:0] source,input logic [1023:0] data);
        case(source)
          SOURCE_IMU: return imu_si_layout(data) && imu_si_finite(data) &&
              data[40] && data[41] && data[39:32]==0 && data[55:48]==8'he9;
          SOURCE_GNSS: return data[24] && !data[27] && data[30] && (data[29] || data[26]);
          SOURCE_MAG: return mag_tesla_layout(data) && mag_tesla_finite(data) &&
              data[288] && !data[289] && data[303:296]==0 && data[311:304]==8'h10;
          SOURCE_BARO: return baro_si_layout(data) && baro_si_finite(data) &&
              data[40] && data[41] && data[42] && data[39:32]==0 && data[55:48]==8'h51;
          default: return 0;
        endcase
    endfunction
    function automatic logic [31:0] source_sequence(input logic [7:0] source,input logic [1023:0] data);
        return (source==SOURCE_GNSS || source==SOURCE_MAG) ? data[63:32] : data[95:64];
    endfunction
    function automatic logic [63:0] source_timestamp(input logic [7:0] source,input logic [1023:0] data);
        case(source)
          SOURCE_IMU: return data[383:320];
          SOURCE_GNSS, SOURCE_MAG: return data[127:64];
          SOURCE_BARO: return data[319:256];
          default: return 0;
        endcase
    endfunction
    function automatic logic [31:0] crc_byte(input logic [31:0] crc,input logic [7:0] value);
        logic [31:0] c;
        c=crc^{24'b0,value};
        for(int i=0;i<8;i++) c=c[0] ? (c>>1)^32'hedb88320 : c>>1;
        return c;
    endfunction
endpackage

