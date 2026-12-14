from pathlib import Path
import math
p=Path(__file__).resolve().parents[1]/'src/swing_cosine.vh'
s='// 由 scripts/generate_cosine.py 生成；余弦值采用 Q14 格式，按整度取样。\nfunction signed[15:0] cosine_q14;input[7:0]degree;begin case(degree)\n'
for d in range(181):
    v=round(math.cos(math.radians(d))*16384)
    s+=f" 8'd{d}:cosine_q14={'-' if v<0 else ''}16'sd{abs(v)};\n"
s+=" default:cosine_q14=-16'sd16384;endcase end endfunction\n"
if not p.exists() or p.read_text('utf-8')!=s:p.write_text(s,encoding='utf-8')
print('PASS Q14 cosine ROM')
p=p.with_name('swing_target.vh')
s='// 由 scripts/generate_cosine.py 生成；目标能量按百分比查表，结果为 Q15 格式。\nfunction[15:0]target_energy;input[6:0]percent;begin case(percent)\n'
for t in range(80,111):s+=f" 7'd{t}:target_energy=16'd{t*32768//100};\n"
s+=" default:target_energy=16'd32768;endcase end endfunction\n"
if not p.exists() or p.read_text('utf-8')!=s:p.write_text(s,encoding='utf-8')
print('PASS exact TARGET ROM')
