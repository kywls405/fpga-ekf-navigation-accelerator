"""D11C/D11M reduced UART decoder. No legacy record is reinterpreted."""
from __future__ import annotations
import argparse,json,struct,zlib
from pathlib import Path
NATIVE_SIZES={1:24,2:43,3:12,4:8}
def decode_frame(raw:bytes)->dict:
    if len(raw)<36 or raw[:2]!=b"\xa5\x5a":
        raise ValueError("UART sync/size")
    version,kind,source,flags,length,serial,seq,sample,observe=struct.unpack_from("<BBBBHIIQQ",raw,2)
    if version!=1 or flags&0xfc or not flags&1 or length+36!=len(raw):
        raise ValueError("UART header")
    if zlib.crc32(raw[2:-4])!=struct.unpack_from("<I",raw,len(raw)-4)[0]:
        raise ValueError("UART CRC32")
    p=raw[32:-4]
    result=dict(serial=serial,source=source,sample_seq=seq,sample_ticks=sample,
                observe_ticks=observe,test_mode=bool(flags&2))
    if kind==0x12 and p[:4]==b"D11C":
        if len(p)<120 or p[4]!=1 or source not in NATIVE_SIZES:
            raise ValueError("D11C schema")
        n=NATIVE_SIZES[source]
        if p[5]!=0x90+source or p[6]!=n or p[7]&0xfc or len(p)!=120+n:
            raise ValueError("D11C native size/flags")
        epoch,request_id,status,result_flags,accepted_ticks=struct.unpack_from("<IIIIQ",p,8)
        if status!=1 or not result_flags&8 or result_flags&16:
            raise ValueError("D11C is an accepted RUN record")
        result.update(record="run",epoch=epoch,request_id=request_id,status=status,
                      result_flags=result_flags,accepted_ticks=accepted_ticks,
                      sample_valid=bool(p[7]&2),tag_valid=bool(p[7]&1),
                      nominal_bits=p[32:120].hex(),native_bits=p[120:].hex())
    elif kind==0x10 and p[:4]==b"D11M":
        if source or seq or sample or len(p)!=40 or p[4]!=1 or p[5]&0xfe or p[6:8]!=b"\0\0":
            raise ValueError("D11M schema")
        values=struct.unpack_from("<8I",p,8)
        result.update(record="status",epoch_valid=bool(p[5]&1),
                      **dict(zip(("observed","eligible","skipped","dropped","malformed",
                                  "frames_completed","epoch","admitted"),values)))
    else:
        raise ValueError("Unsupported record; use the legacy decoder for D11R/T/E/S")
    return result

def split_frames(data:bytes):
    """Decode a complete capture; fail closed on CRC/length/truncation."""
    offset=0
    while offset<len(data):
        if offset+8>len(data):raise ValueError("Truncated UART header")
        length=36+struct.unpack_from("<H",data,offset+6)[0]
        if length>199 or offset+length>len(data):raise ValueError("Truncated/oversize frame")
        raw=data[offset:offset+length]
        yield decode_frame(raw)
        offset+=length

if __name__=="__main__":
    ap=argparse.ArgumentParser()
    ap.add_argument("capture",type=Path)
    ap.add_argument("--hex-lines",action="store_true")
    args=ap.parse_args()
    content=args.capture.read_bytes()
    frames=([decode_frame(bytes.fromhex(line.split()[-1]))
             for line in content.decode("ascii").splitlines() if line.strip()]
            if args.hex_lines else split_frames(content))
    for frame in frames:print(json.dumps(frame,ensure_ascii=False))
