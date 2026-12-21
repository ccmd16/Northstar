"""Check immutable upstream ZIPs against the original Git tree IDs. No network or extraction."""
from pathlib import Path
import json,hashlib,zipfile
ROOT=Path(__file__).resolve().parent.parent
meta=json.loads((ROOT/'核对记录/上游提交.json').read_text(encoding='utf8'))
def digest(kind,b):
    return hashlib.sha1(kind+b' '+str(len(b)).encode('ascii')+b'\0'+b).digest()
def require(condition, msg):
    if not condition: raise ValueError(msg)
def add(root,path,mode,rawsha):
    *dirs,name=path.split('/')
    for d in dirs:
        root=root.setdefault(d,{})
    require(name not in root,"Duplicate entry "+path)
    root[name]=(mode,rawsha)
def tree_hash(node):
    entries=[]
    for name,obj in node.items():
        b=name.encode('utf8')
        if isinstance(obj,dict):
            mode,sha=b'40000',tree_hash(obj)
            key=b+b'/'
        else:
            mode,sha=obj
            key=b
        entries.append((key,mode+b' '+b+b'\0'+sha))
    return digest(b'tree',b''.join(e for _,e in sorted(entries)))
def sha256(p):
    with p.open('rb') as f:
        return hashlib.file_digest(f,'sha256').hexdigest()
def check(key,m):
    p=ROOT/'上游源码'/m['zip']
    tree={}
    count=0
    with zipfile.ZipFile(p) as z:
        require(z.comment.decode().strip()==m['sha'],str(p)+' comment')
        for o in z.infolist():
            if o.is_dir():continue
            rel=o.filename.split('/',1)[1]
            mode=b'100755' if (o.external_attr>>16)&0o111 else b'100644'
            data=z.read(o)   # includes CRC check
            add(tree,rel,mode,digest(b'blob',data))
            count+=1
    for rel,h in m.get('omitted',[]):
        add(tree,rel,b'100644',bytes.fromhex(h))
    for rel,h in m.get('submodules',[]):
        require(any(j['sha']==h for j in meta.values()),'Missing dependency '+rel)
        add(tree,rel,b'160000',bytes.fromhex(h))
    require(count+len(m.get('omitted',[]))==m['files'],key+' count')
    actual=tree_hash(tree).hex()
    require(actual==m['tree'],f"{key} actual {actual} expected {m['tree']}")
    print(key, count, 'Git tree OK')
    return {'commit':m['sha'],'tree':actual,'source':m['url'],'file':p.relative_to(ROOT).as_posix(),
            'bytes':p.stat().st_size,'sha256':sha256(p),'zip_files':count,'nonexported':m.get('omitted',[])}
def manual(p):
    f=p.name
    if f.startswith('DM-USB'):
        src=json.loads((ROOT/'核对记录/DMTool来源.json').read_text(encoding='utf8'))
        url=src['link']
        require(p.stat().st_size==src['bytes'] and digest(b'blob',p.read_bytes()).hex()==src['blob'],'DMTool content')
    elif f.startswith('C620'):
        url='https://cdn-hz.robomaster.com/robomasters/public/document/RoboMaster%20C620%20Brushless%20DC%20Motor%20Speed%20Controller%20V1.01.pdf'
        require(sha256(p)=='f422c7a604bc5003fde4ddd3bc1329501a39bb03120020b5ac95587f0a70f71b','C620 content')
    else:
        key='dmrefs' if 'V1.4' in f else 'j8009'
        src=meta[key]
        with zipfile.ZipFile(ROOT/'上游源码'/src['zip']) as z:
            entry,=[i for i in z.namelist() if i.endswith('V1.4.pdf' if key=='dmrefs' else f)]
            require(z.read(entry)==p.read_bytes(),f)
        from urllib.parse import quote
        url=src['url'].replace('/tree/','/blob/')+'/'+quote(entry.split('/',1)[1])
    return {'source':url,'file':p.relative_to(ROOT).as_posix(),'bytes':p.stat().st_size,'sha256':sha256(p)}
data={'archives':[check(k,m) for k,m in meta.items()],
      'manuals':[manual(p) for p in sorted((ROOT/'原厂资料').glob('*.pdf'))]}
require(len(data['manuals'])==5,'Expected five manuals')
print(len(data['archives']),'archives,',sum(a['zip_files'] for a in data['archives']),'archived files,',
      sum(a['bytes'] for a in data['archives']),'zip bytes,',len(data['manuals']),'manuals')
(ROOT/'核对记录/来源清单.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n',encoding='utf8')
