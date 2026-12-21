"""Tiny read-only renderer for the four project manuals. No arbitrary paths or raw HTML."""
from html import escape
import posixpath
import re
from pathlib import Path
from collections import OrderedDict

ROOT=Path(__file__).resolve().parent
PAGES=OrderedDict([
    ("/sim2real", ("docs/Sim2Real.md","Sim2Real")),
    ("/guide", ("docs/调试步骤.md","调试步骤")),
    ("/model", ("docs/建模与参考.md","模型与来源")),
    ("/code", ("chassis/README.md","C 底盘接口")),
    ("/results", ("docs/试验结果.md","试验结果")),
])
LINKS={name:route for route,(name,_) in PAGES.items()}
LINKS.update({"generated/dynamic_validation.json":"/report","generated/endurance.json":"/combined"})
ASSETS={}
for fname in """
measurements.json
config/as_built.json reality.py sim2real.py transmission.py identify.py
generated/transmission.svg generated/transmission.json generated/sim2real.json generated/sim2real.csv
generated/ratio_trace.csv generated/identification.json
config/bringup_template.json config/test_record.csv config/joint_poses.csv
mechanism.py plant.py design.py budget.py virtual_bus.py validate.py sensitivity.py contact_sweep.py
endurance.py read_log.py verify_vmc.py check_h7.py motor_budget.py trials.py
generated/trial_checks.json
chassis/ports/stm32h7/ns_h7_monitor.c chassis/ports/stm32h7/ns_h7_monitor.h
chassis/tests/test_chassis.c chassis/tests/virtual_bus.c
generated/audit.json generated/validation.json generated/budget.json generated/reference_files.json
generated/northstar_ground.xml generated/northstar_bench.xml
generated/virtual_bus.json generated/h7_checks.json generated/sensitivity.json
generated/contact_sweep.json generated/chassis_checks.json generated/vmc_validation.json generated/motor_budget.json
generated/native.csv generated/native_vmc.csv generated/native_turn.csv generated/native_combined_turn.csv
generated/gas_150_as_0.csv generated/com_10mm_centered.csv
""".split()+["chassis/"+part+"/ns_"+stem+"."+suffix
             for stem in ("observe","sensors","can","runtime","log","chassis","vmc")
             for part,suffix in (("src","c"),("include","h"))]:
    url="/files/"+fname
    ASSETS[url]=(fname,{".json":"application/json",".csv":"text/csv",".svg":"image/svg+xml"}.get(Path(fname).suffix,"text/plain"))
    LINKS[fname]=url

TOKENS=re.compile(r"\[([^\]\n]+)\]\(([^)\n]+)\)|`([^`\n]+)`|\*\*([^*\n]+)\*\*")

def inline(text,src,strict=False):
    buf=[];start=0
    for item in TOKENS.finditer(text):
        buf.append(escape(text[start:item.start()]))
        label,href,code,strong=item.groups()
        if href:
            if href=="http://127.0.0.1:8772/":
                url="/"
            elif href.startswith("https://"):
                url=href
            else:
                key=posixpath.normpath(posixpath.join(posixpath.dirname(src),href))
                url=LINKS.get(key)
                if not url and strict:raise ValueError(f"Unmapped manual link: {key}")
            if not url:buf.append(escape(label))
            else:
                extra=' target="_blank" rel="noopener noreferrer"' if url.startswith("https://") else ""
                if url.endswith(".csv"):extra+=' download'
                buf.append(f'<a href="{escape(url,quote=True)}"{extra}>{escape(label)}</a>')
        elif code:buf.append("<code>"+escape(code)+"</code>")
        else:buf.append("<strong>"+escape(strong)+"</strong>")
        start=item.end()
    buf.append(escape(text[start:]))
    return "".join(buf)

def render(path,strict=False):
    filename,title=PAGES[path]
    src=(ROOT/filename).read_text(encoding="utf-8-sig")
    tag=lambda text:inline(text,filename,strict)
    links=[]
    for route,(_,label) in PAGES.items():
        active=' aria-current="page"' if path==route else ''
        links.append(f'<a href="{route}"{active}>{label}</a>')
    out=[];toc=[];lines=src.splitlines();i=0
    while i<len(lines):
        t=lines[i].strip();i+=1
        if not t:continue
        if t.startswith("```"):
            block=[]
            while i<len(lines) and not lines[i].startswith("```"):
                block.append(lines[i]);i+=1
            i+=1
            out.append('<pre><code>'+escape("\n".join(block))+"</code></pre>")
        elif t.startswith("|"):
            rows=[t]
            while i<len(lines) and lines[i].lstrip().startswith("|"):
                rows.append(lines[i].strip());i+=1
            out.append('<div class="hscroll" tabindex="0"><table>')
            for j,row in enumerate(rows):
                if j==1 and re.fullmatch(r"[|: \-]+",row):continue
                cell="th" if j==0 else "td"
                values=row.strip("|").split("|")
                out.append("<tr>"+"".join(f"<{cell}>{tag(v.strip())}</{cell}>" for v in values)+"</tr>")
            out.append("</table></div>")
        elif m:=re.match(r"^(#{1,3}) (.*)",t):
            level=len(m[1])
            anchor=""
            if level==2:
                ident="s"+str(len(toc)+1)
                anchor=' id="'+ident+'"'
                toc.append('<a href="#'+ident+'">'+escape(m[2])+'</a>')
            out.append(f"<h{level}{anchor}>{tag(m[2])}</h{level}>")
        elif m:=re.match(r"^(-|\d+\.) (.*)",t):
            li="ul" if m[1]=="-" else "ol"
            out.append("<"+li+"><li>"+tag(m[2])+"</li>")
            while i<len(lines) and (mi:=re.match(r"^(-|\d+\.) (.*)",lines[i])) and (mi[1]=="-")== (li=="ul"):
                out.append("<li>"+tag(mi[2])+"</li>");i+=1
            out.append("</"+li+">")
        else:out.append("<p>"+tag(t)+"</p>")
    return f"""<!doctype html><html lang="zh-CN"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="/icon.svg"><title>{title} · 北极星</title><link rel="stylesheet" href="/manual.css"></head>
<body id="top"><header><nav><a class="brand" href="/"><img width="28" height="28" src="/icon.svg" alt="">返回仿真台</a>
{''.join(links)}</nav></header><div class="layout"><aside><b>本页目录</b>{''.join(toc)}</aside>
<main><span>北极星　/　离线仿真与调试手册</span>{''.join(out)}
<footer><a href="#top">回到顶部 ↑</a><a href="/">回到控制台 →</a></footer></main></div></body></html>""".encode("utf-8")

if __name__=="__main__":
    for route in PAGES:
        print(route,len(render(route,strict=True)))
    for f,_ in ASSETS.values():
        assert (ROOT/f).is_file(),f
    assert "javascript:" not in inline("[bad](javascript:alert(0))", "none")
    assert "<script" not in inline("<script>", "none")
