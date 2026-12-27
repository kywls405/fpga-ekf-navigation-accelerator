`timescale 1ns / 1ps
package debug_uart_pkg;
    // Source IDs intentionally match fpga_stm_link_pkg.
    localparam logic [7:0] SOURCE_IMU=1, SOURCE_GNSS=2, SOURCE_MAG=3, SOURCE_BARO=4;
    localparam logic [7:0] TYPE_PREDICT=1, TYPE_UPDATE=2;
    localparam logic [7:0] TYPE_STATUS=8'h10, TYPE_TIMING=8'h11,
        TYPE_EVENT=8'h12, TYPE_META=8'h13,
        TYPE_SENSOR_OUTPUT=8'h14, TYPE_EKF_INPUT=8'h15, TYPE_TIME_REBASE=8'h16,
        TYPE_STM_FRAME=8'h20, TYPE_STM_RESULT=8'h21;
    localparam integer HEADER_BYTES=32, STATE_BYTES=88, META_BYTES=16;
    // Auxiliary channel supports the complete 256-byte NAV1 record.
    // This is a hardware buffer capacity, not the former 128-byte payload proposal.
    localparam integer MAX_PAYLOAD_BYTES=256, MAX_FRAME_BYTES=292;
    // UART-local compact native schema; never an external AXIS bit layout.
    function automatic integer native_sensor_bytes(input logic [7:0] source);
        case(source)
            SOURCE_IMU:return 24; SOURCE_GNSS:return 43;
            SOURCE_MAG:return 12; SOURCE_BARO:return 8;
            default:return 0;
        endcase
    endfunction
    function automatic logic source_valid(input logic [7:0] source);
        return source>=SOURCE_IMU && source<=SOURCE_BARO;
    endfunction
    function automatic integer sensor_bytes(input logic [7:0] source);
        case(source)
            SOURCE_IMU: return 28;
            SOURCE_GNSS: return 40;
            SOURCE_MAG: return 12;
            SOURCE_BARO: return 4;
            default: return 0;
        endcase
    endfunction
    function automatic logic aux_type_valid(input logic [7:0] kind);
        return kind==TYPE_STATUS || kind==TYPE_TIMING || kind==TYPE_EVENT ||
            kind==TYPE_META || kind==TYPE_SENSOR_OUTPUT || kind==TYPE_EKF_INPUT || kind==TYPE_TIME_REBASE ||
            kind==TYPE_STM_FRAME || kind==TYPE_STM_RESULT;
    endfunction
    function automatic logic [31:0] crc_byte(input logic [31:0] crc, input logic [7:0] value);
        logic [31:0] c;
        c=crc ^ {24'b0,value};
        for(int i=0;i<8;i++) c=c[0] ? (c>>1)^32'hedb88320 : c>>1;
        return c;
    endfunction
endpackage
