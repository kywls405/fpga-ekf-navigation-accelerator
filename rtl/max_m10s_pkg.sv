`timescale 1ns/1ps
package max_m10s_pkg;
    localparam int PAYLOAD_BYTES = 512;
    localparam int CFG_COUNT = 24;
    localparam int PROFILE_COUNT = 17;
    // Configuration writes are opt-in and RAM-only. No BBR/OTP/reset commands.
    function automatic logic [31:0] profile_key(input int i);
        case(i)
         0,16:profile_key=32'h20910007; // periodic NAV-PVT off, then on LAST
         1:profile_key=32'h10740002; // NMEA output off
         2:profile_key=32'h1031001f; // GPS
         3:profile_key=32'h10310001; // GPS L1CA
         4:profile_key=32'h10310021; // Galileo
         5:profile_key=32'h10310007; // Galileo E1
         6:profile_key=32'h10310022; // BeiDou off
         7:profile_key=32'h10310025; // GLONASS off
         8:profile_key=32'h20110011; // 3D only, as STM baseline
         9:profile_key=32'h10110013; // initial fix 3D
        10:profile_key=32'h20110021; // airborne <4g, as STM baseline
        11:profile_key=32'h20210003; // GPS time reference
        12:profile_key=32'h30210002; // navigation every measurement
        13:profile_key=32'h30210001; // 100 ms
        14:profile_key=32'h10740001; // UBX output on
        15:profile_key=32'h40520001; // baud switch, before periodic PVT
        default:profile_key=0;
        endcase
    endfunction
    function automatic logic [31:0] profile_value(input int i);
        case(i)
         0,1,6,7:profile_value=0;
         8:profile_value=2;
        10:profile_value=8;
        13:profile_value=100;
        15:profile_value=230400;
        default:profile_value=1;
        endcase
    endfunction
    function automatic logic [31:0] cfg_key(input int i);
        case(i)
         0: cfg_key=32'h40520001; // UART1 baud
         1: cfg_key=32'h30210001; // measurement interval, ms
         2: cfg_key=32'h30210002; // navigation ratio
         3: cfg_key=32'h20210003; // time reference
         4: cfg_key=32'h20910007; // NAV-PVT output / UART1
         5: cfg_key=32'h20110011; // fix mode
         6: cfg_key=32'h20110021; // dynamic model
         7: cfg_key=32'h10740001; // UART1 UBX output
         8: cfg_key=32'h10740002; // UART1 NMEA output
         9: cfg_key=32'h1031001f; // GPS
        10: cfg_key=32'h10310001; // GPS L1CA
        11: cfg_key=32'h10310021; // Galileo
        12: cfg_key=32'h10310007; // Galileo E1
        13: cfg_key=32'h10310022; // BeiDou
        14: cfg_key=32'h1031000d; // BeiDou B1I
        15: cfg_key=32'h1031000f; // BeiDou B1C
        16: cfg_key=32'h10310025; // GLONASS
        17: cfg_key=32'h10310018; // GLONASS L1
        18: cfg_key=32'h10310020; // SBAS
        19: cfg_key=32'h10310005; // SBAS L1CA
        20: cfg_key=32'h10310024; // QZSS
        21: cfg_key=32'h10310012; // QZSS L1CA
        22: cfg_key=32'h20520003; // UART data bits
        23: cfg_key=32'h20520004; // UART parity
        default: cfg_key=0;
        endcase
    endfunction
    function automatic int cfg_size(input logic [31:0] key);
        case(key[30:28])
          1,2: cfg_size=1;
          3: cfg_size=2;
          4: cfg_size=4;
          default: cfg_size=0;
        endcase
    endfunction
endpackage
