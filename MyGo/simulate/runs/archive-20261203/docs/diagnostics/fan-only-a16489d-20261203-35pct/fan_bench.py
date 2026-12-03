"""One bench pulse, only on the archived stopped a16489d firmware. No Flash/reset."""
import json
import os
import sys
import time
from datetime import datetime
from pathlib import Path
from intelhex import IntelHex
sys.path.insert(0, str(Path(os.environ['TEMP']) / 'wenjie-tas-host-build'))
from frameio import m, read, reg, wr, write

OUT = Path(__file__).resolve().parent
LAST = OUT.parent / 'ground-mygo-a16489d-20261203-193819'
FW = OUT.parent / 'mygo-contour-junction-20261203' / 'tc264-seekfree.hex'
TIM, CMP, CMCON, ICR, ISCR, SRC = 0xf0000010, 0xf0000034, 0xf0000038, 0xf000003c, 0xf0000040, 0xf0038494
MUX, PAD, SR, CM, PERIOD = 0xf003c110, 0xf003c124, 0xf0108008, 0xf0108010, 0xf010800c
GUARD, EXPIRED, DEADLINE, TICKS = 0x60000844, 0x60000824, 0x60000820, 0x60000850
MASK = 0xffffffff

def one(a): return read(a, 1)[0]
def wheels_off():
    return ((reg(0xf003b118) & 0xf8f8f800) == 0x80808000
            and (reg(0xf003b11c) & 0xf8) == 0x80
            and ((reg(0xf003b124) | reg(0xf003b100)) & 0x1e00) == 0
            and all(reg(a) == 0 for a in [0xf0108310,0xf0108308,0xf0108390,0xf0108388]))
def volts():
    value = reg(0xf00207ac)
    assert value & 0x81f00000 == 0x80b00000, 'ADC channel'
    return (value & 4095) * 36.3 / 4095
def stopped():
    return reg(0x70000004) == 1 and reg(0x70000008) == 674 and reg(0x700003ac) == 6 and reg(0x700003b0) == 4
def arm(deadline):
    assert not (reg(ICR) & 16) and not one(GUARD)
    wr(ISCR, 4)
    wr(SRC, reg(SRC) | (1 << 25))
    wr(DEADLINE, deadline)
    wr(CMP, deadline)
    write(GUARD, bytes([1]))
    wr(ICR, reg(ICR) | 16)
def safe_shutdown(mux_before):
    # Disconnect only P21.2, then clear its pending compare; leave wheels untouched.
    wr(MUX, (reg(MUX) & ~0xf80000) | (mux_before & 0xf80000))
    wr(SR, 0)
def run(test):
    assert test in ('dry','pulse')
    assert reg(0xf0036140) == 0x05476852 and stopped()
    image = IntelHex(str(FW))
    for lo,hi in image.segments():
        for addr in range(lo,hi,512):
            n = min(hi-addr,512)
            assert read(addr+0x20000000,n) == image.tobinstr(start=addr,size=n), 'wrong image'
    archived=(LAST/'vehicle.bin').read_bytes()
    assert b''.join(read(0x700003ac+i,min(512,len(archived)-i)) for i in range(0,len(archived),512))==archived
    mux_before,deadline_before,cmp_before=reg(MUX),reg(DEADLINE),reg(CMP)
    assert wheels_off() and (mux_before & 0xf80000) == 0x800000 and not(reg(PAD)&4)
    assert reg(CM)==reg(SR)==0 and one(GUARD)==one(EXPIRED)==0 and not(reg(ICR)&16)
    assert (reg(ICR)&64) and (reg(CMCON)&0x1f1f0000)==0x1f0000 and (reg(SRC)&0xfff)==0x4e6
    ticks=reg(TICKS)
    assert ticks==100000 and reg(PERIOD)==6250 and reg(0xf0108004)==6250
    assert 7.2<=volts()<=12.6 and reg(0xf003c024)&128
    samples=[]
    result={'mode':test,'start_local':datetime.now().astimezone().isoformat(),'samples':samples}
    try:
        if test=='dry':
            arm((reg(TIM)+40*ticks)&MASK)
            time.sleep(.085)
            assert one(EXPIRED)==1 and one(GUARD)==0 and not(reg(ICR)&16)
            result['board_timed_cut_verified']=True
        else:
            assert json.loads((OUT/'dry.json').read_bytes())['board_timed_cut_verified']
            assert not (OUT/'pulse.json').exists()
            # Select TOM with zero duty first. If the PC stalls after arming, the board
            # detaches this pin. Only the compare value is written after arming.
            wr(MUX, mux_before | (1<<19))
            assert reg(CM)==0 and wheels_off()
            arm((reg(TIM)+100*ticks)&MASK)
            assert one(GUARD)==1 and not one(EXPIRED)
            target=reg(PERIOD)*350//1000
            t0=reg(TIM)
            wr(SR,target)
            assert reg(SR)==target
            highs=lows=0
            while True:
                elapsed=(reg(TIM)-t0)&MASK
                if elapsed>=ticks*10000 or not one(GUARD):
                    break
                remaining=10000*ticks-elapsed
                deadline=(t0+elapsed+min(100*ticks,remaining))&MASK
                wr(DEADLINE,deadline)
                wr(CMP,deadline)
                value=volts()
                wheel_zero=wheels_off()
                assert wheel_zero and stopped() and 7.2<=value<=12.6 and reg(0xf003c024)&128
                pin=[bool(reg(PAD)&4) for _ in range(12)]
                highs+=sum(pin); lows+=len(pin)-sum(pin)
                samples.append([round(elapsed/ticks,3),reg(CM),round(value,3),sum(pin),len(pin),wheel_zero])
                time.sleep(.014)
            time.sleep(.008)
            assert one(GUARD)==0 and one(EXPIRED)==1 and (reg(MUX)&0xf80000)==0x800000 and reg(CM)==0
            assert (reg(TIM)-t0)&MASK >= ticks*9980
            assert samples and samples[-1][0]>9920 and highs and lows
            result.update(board_timed_cut_verified=True,programmed_ms=10000,period=6250,compare=target,
                          last_active_sample_ms=max(row[0] for row in samples if row[1]==target),
                          output_high_samples=highs,output_low_samples=lows)
    finally:
        safe_shutdown(mux_before)
        time.sleep(.13)
        assert not one(GUARD) and not(reg(ICR)&16) and reg(CM)==reg(SR)==0 and not(reg(PAD)&4) and wheels_off() and stopped()
        wr(DEADLINE,deadline_before)
        wr(CMP,cmp_before)
        write(EXPIRED,bytes([0]))  # restore the diagnostic expiry flag after the timed cutoff
        result.update(end_local=datetime.now().astimezone().isoformat(),fan_compare_after=reg(CM),fan_pin_after=bool(reg(PAD)&4),wheels_off_after=wheels_off(),trace_count_after=reg(0x70000008))
        (OUT/(test+'.json')).write_text(json.dumps(result,indent=2),encoding='utf8')
    print({k:v for k,v in result.items() if k!='samples'}, flush=True)
if __name__=='__main__':
    assert m.start()
    try: run(sys.argv[1])
    finally: m.finish()
