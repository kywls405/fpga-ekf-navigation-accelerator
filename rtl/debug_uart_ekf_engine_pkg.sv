`timescale 1ns/1ps
package debug_uart_ekf_engine_pkg;
    localparam integer CONTEXT_BITS=636, SNAPSHOT_BITS=4965, OWNER_BITS=384;
    localparam logic [11:0] RUN_GROUPS=12'h07f, INIT_GROUPS=12'hf87;
    localparam logic [7:0] EVENT_TYPE=8'h12, META_TYPE=8'h13, STATUS_TYPE=8'h10;
    typedef struct packed {
        logic [7:0] kind, source, flags;
        logic [15:0] length;
        logic [31:0] seq;
        logic [63:0] sample_ticks, observe_ticks;
        logic [2047:0] payload;
    } aux_t;

    function automatic logic [601:0] descriptor(input logic [635:0] c);
        return c[635:34];
    endfunction
    function automatic logic [31:0] request_id(input logic [635:0] c);
        return c[635:604];
    endfunction
    function automatic logic [31:0] epoch(input logic [635:0] c);
        return c[603:572];
    endfunction
    function automatic logic [7:0] source_id(input logic [635:0] c);
        return c[411:404];
    endfunction
    function automatic logic [7:0] operation(input logic [635:0] c);
        return c[403:396];
    endfunction
    function automatic logic [128:0] request_tag(input logic [635:0] c);
        logic [601:0] d;
        d=descriptor(c);
        return {d[345],d[569:538],d[537:506],d[505:442]};
    endfunction
    function automatic logic [7:0] native_size(input logic [7:0] source);
        case(source)
            1:return 24; 2:return 43; 3:return 12; 4:return 8;
            default:return 0;
        endcase
    endfunction
    function automatic logic [7:0] command_source(input logic [31:0] cmd);
        case(cmd)
            1:return 1; 2:return 2; 3:return 4; 4:return 3;
            default:return 0;
        endcase
    endfunction
    function automatic logic [7:0] command_operation(input logic [31:0] cmd);
        case(cmd)
            1:return 1; 2:return 2; 3:return 4; 4:return 3;
            default:return 0;
        endcase
    endfunction
    function automatic logic [635:0] context_of(input logic [4964:0] s);
        return s[4964:4329];
    endfunction
    function automatic logic [545:0] result_of(input logic [4964:0] s);
        return s[2812:2267];
    endfunction
    function automatic logic [2462:0] initial_of(input logic [4964:0] s);
        return {s[451:258],s[989:452],s[1118:990],s[1247:1119],
                s[3580:2909],s[4284:3581],s[2908:2813],s[257]};
    endfunction
    // Association only. Packet owns reserved IMU-cache provenance; its protected
    // faults must be clear before Debug can classify a final INIT as Complete.
    function automatic logic context_ok(input logic [4964:0] s);
        logic [635:0] c;
        logic [601:0] d;
        logic [545:0] r;
        logic ok;
        c=context_of(s); d=descriptor(c); r=result_of(s);
        ok=s[4316:4285]==0 && s[4328:4317]==(c[33] ? INIT_GROUPS : RUN_GROUPS);
        if(c[33] && s[31:0]==1 && s[224:193]==5 && s[257]) begin
            // Final info names the last IMU; gps_reference binds the GNSS request.
            // No cache exists in Debug: missing/mismatched reservation is carried
            // by Packet faults, never inferred from internally coherent raw data.
            ok &= c[0] && d[377:370]==2 && d[369:362]==19 &&
                d[361:354]==8'h12 && d[353:346]==43 && d[345];
            ok &= s[63:32]==1 && s[192:64]==s[1247:1119] &&
                s[1247] && s[1246:1215]==epoch(c);
            ok &= s[452] && s[581:453]==request_tag(c) &&
                s[925:582]==d[343:0];
        end else if(c[0]) begin
            if(c[33]) ok &= s[192:64]==request_tag(c) && s[63:32]=={24'b0,d[377:370]};
            else ok &= r[384:256]==request_tag(c) && r[127:96]=={24'b0,d[377:370]};
        end else if(d[377:370]!=0) ok=0; // sensor paths require their defined echo
        if(!c[33]) begin
            if(c[32:1]>6) ok=0;
            if(c[32:1]>=1 && c[32:1]<=4)
                ok &= c[0] && d[377:370]==command_source(c[32:1]) &&
                    d[369:362]==command_operation(c[32:1]) &&
                    d[361:354]==8'h10+d[377:370] &&
                    d[353:346]==native_size(d[377:370]);
        end
        return ok;
    endfunction
    function automatic logic [15:0] classify(input logic [4964:0] s);
        logic [635:0] c;
        logic [545:0] r;
        logic [15:0] f;
        logic ok;
        c=context_of(s); r=result_of(s); ok=context_ok(s);
        f=16'h0001;
        if(!ok) f[7]=1;
        if(c[33]) begin
            f[6]=1;
            if(ok && s[31:0]==1 && s[224:193]==5 && s[257]) f[3]=1;
        end else begin
            if(c[32:1]==0 || c[32:1]==5 || c[32:1]==6) f[6]=1;
            if(ok) begin
                if(c[32:1]>=1 && c[32:1]<=4) begin
                    if(r[31:0]==1 && r[35] && !r[36]) f[1]=1;
                    if(r[31:0]>=2 && r[31:0]<=14) f[2]=1;
                end
                if(c[32:1]==0 && r[31:0]==1 && r[32]) f[4]=1;
                if(r[36]) f[5]=1;
                if(r[35] && r[36]) begin f[1]=0;f[7]=1;end
            end
        end
        return f;
    endfunction
    function automatic logic owner_ok(input logic [383:0] e, input integer lane);
        logic [7:0] k,p,x;
        logic ok;
        k=e[215:208]; p=e[223:216]; x=e[359:352];
        ok=e[383:360]==0 && (x & 8'hfc)==0;
        if(!x[0] && e[319:256]!=0) ok=0;
        if(!x[1] && e[351:320]!=0) ok=0;
        for(int i=0;i<6;i++)
            if(!p[i] && e[i*32+:32]!=0) ok=0;
        if(!p[6] && e[207:192]!=0) ok=0;
        if(!p[7] && e[255:224]!=0) ok=0;
        case(lane)
            0:ok &= k==1;
            1:ok &= k==2 || k==3;
            2:ok &= k==4;
            3:ok &= k>=5 && k<=7;
            4:ok &= k>=8 && k<=10;
            5:ok &= k>=11 && k<=14;
            default:ok=0;
        endcase
        return ok;
    endfunction
    function automatic aux_t base(input logic [635:0] c,input logic [63:0] ticks,
                                  input logic test_mode);
        aux_t a;
        logic [601:0] d;
        d=descriptor(c);a='0;
        a.kind=EVENT_TYPE;a.source=d[377:370];a.flags={6'b0,test_mode,1'b1};
        a.seq=d[537:506];a.sample_ticks=d[505:442];a.observe_ticks=ticks;
        return a;
    endfunction
    function automatic aux_t make_request(input logic [635:0] c,input logic reset_trait,
                                          input logic [63:0] ticks,input logic test_mode);
        aux_t a;
        a=base(c,ticks,test_mode);a.length=88;
        a.payload[0+:32]=32'h51313144; // D11Q
        a.payload[32+:8]=1;a.payload[40]=reset_trait;
        a.payload[48+:16]=636;a.payload[64+:636]=c;
        return a;
    endfunction
    function automatic aux_t make_terminal(input logic [4964:0] s,input logic [15:0] cf,
                            input logic full_state,input logic [63:0] ticks,input logic test_mode);
        aux_t a;
        logic [635:0] c;
        logic [601:0] d;
        logic [545:0] r;
        integer n;
        c=context_of(s);d=descriptor(c);r=result_of(s);
        a=base(c,ticks,test_mode);
        a.payload[0+:32]=full_state ? 32'h52313144 : 32'h54313144; // D11R/T
        a.payload[32+:8]=1;a.payload[40+:8]={7'b0,c[33]};
        a.payload[48+:16]=cf;a.payload[64+:32]=d[569:538];
        a.payload[96+:32]=d[601:570];a.payload[128+:32]=c[32:1];
        a.payload[160+:32]=s[4316:4285];a.payload[192+:64]=d[441:378];
        a.payload[256+:16]={4'b0,s[4328:4317]};
        n=native_size(d[377:370]);
        if(n!=0) begin
            a.payload[272+:8]=8'h90+d[377:370];a.payload[280+:8]=8'(n);
        end
        if(c[33]) begin
            a.length=73;a.payload[288+:16]=33;a.payload[320+:258]=s[257:0];
        end else begin
            a.length=109;a.payload[288+:16]=69;a.payload[320+:546]=r;
            if(full_state) begin
                a.length=16'(197+n);a.payload[109*8+:704]=s[4284:3581];
                for(int b=0;b<43;b++) if(b<n) a.payload[(197+b)*8+:8]=d[b*8+:8];
            end
        end
        return a;
    endfunction
    function automatic aux_t make_owner(input logic [383:0] e,input integer lane,
                         input logic [31:0] serial,input logic [63:0] ticks,input logic test_mode);
        aux_t a;
        a='0;a.kind=EVENT_TYPE;a.flags={6'b0,test_mode,1'b1};
        a.length=56;a.seq=serial;a.observe_ticks=ticks;
        a.payload[0+:32]=32'h45313144; // D11E rev2
        a.payload[32+:8]=2;
        a.payload[40+:8]=(lane<=1) ? 1 : (lane<=3) ? 2 : (lane==4) ? 3 : 4;
        a.payload[48+:16]=48;a.payload[64+:384]=e;
        return a;
    endfunction
    function automatic integer log_bytes(input logic [31:0] cmd);
        case(cmd) 1:return 41;2:return 60;3:return 29;default:return 0;endcase
    endfunction
    function automatic aux_t make_log(input logic [4964:0] s,
                        input logic [63:0] ticks,input logic test_mode);
        aux_t a;
        logic [635:0] c;
        integer cmd,n;
        c=context_of(s);cmd=int'(c[32:1]);n=log_bytes(c[32:1]);
        a=base(c,ticks,test_mode);a.length=16'(24+n);
        a.payload[0+:32]=32'h4c313144; // D11L
        a.payload[32+:8]=1;a.payload[40+:8]=8'(cmd-1);
        a.payload[64+:32]=epoch(c);a.payload[96+:32]=request_id(c);
        a.payload[144+:16]=16'(n);a.payload[160+:32]=c[32:1];
        case(cmd)
            1:begin a.payload[128+:16]=321;a.payload[192+:321]=s[2266:1946];end
            2:begin a.payload[128+:16]=473;a.payload[192+:473]=s[1945:1473];end
            3:begin a.payload[128+:16]=225;a.payload[192+:225]=s[1472:1248];end
            default:begin end
        endcase
        return a;
    endfunction
    function automatic aux_t make_fragment(input logic [4964:0] s,input logic is_initial,
                     input logic second,input logic [31:0] object_id,
                     input logic [63:0] ticks,input logic test_mode);
        aux_t a;
        logic [635:0] c;
        logic [2463:0] bytes_bits;
        integer offset,n,total;
        c=context_of(s);a=base(c,ticks,test_mode);a.kind=META_TYPE;
        bytes_bits=0;
        if(is_initial) begin bytes_bits[2462:0]=initial_of(s);total=308;end
        else begin bytes_bits[671:0]=s[3580:2909];total=84;end
        offset=(is_initial && second) ? 224 : 0;
        n=total-offset;if(n>224)n=224;
        a.length=16'(32+n);a.payload[0+:32]=32'h46313144; // D11F
        a.payload[32+:8]=1;a.payload[40+:8]=is_initial ? 1 : 2;
        a.payload[48+:8]=is_initial ? 7 : 8;a.payload[56+:8]=1;
        a.payload[64+:32]=epoch(c);a.payload[96+:32]=object_id;
        a.payload[128+:32]=request_id(c);a.payload[160+:16]=16'(total);
        a.payload[176+:16]=16'(offset);a.payload[192+:16]=16'(n);
        a.payload[208+:16]=16'(second);a.payload[224+:16]=is_initial ? 2 : 1;
        // offset is either zero or224; express the three fixed slices directly.
        // Metadata above and every unused payload byte remain identical.
        if(n==224 && offset==0)a.payload[32*8+:1792]=bytes_bits[0+:1792];
        else if(n==84 && offset==224)a.payload[32*8+:672]=bytes_bits[1792+:672];
        else if(n==84 && offset==0)a.payload[32*8+:672]=bytes_bits[0+:672];
        return a;
    endfunction
endpackage

