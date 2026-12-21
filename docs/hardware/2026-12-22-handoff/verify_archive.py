"""在交接提交检出目录核验本次版本、NS14 快照和历史仿真包，仅使用标准库。"""
import hashlib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]


def read_manifest(path):
    records = {}
    for line in path.read_text('utf-8-sig').splitlines():
        if not line.strip():
            continue
        digest, rel = line.split('  ', 1)
        rel = rel.replace(chr(92), '/')
        if rel in records or len(digest) != 64:
            raise ValueError(f"清单重复或格式不符 {rel}")
        records[rel] = digest.lower()
    return records


def check(path, digest):
    if not path.resolve().is_relative_to(ROOT) or not path.is_file():
        raise ValueError(f"路径无效或文件缺失 {path}")
    sha = hashlib.sha256()
    with path.open('rb') as f:
        for buf in iter(lambda: f.read(1024*1024), b''):
            sha.update(buf)
    if sha.hexdigest() != digest:
        raise ValueError(f"摘要不一致 {path}")


def verify():
    records = read_manifest(HERE/'SHA256SUMS')
    for rel, digest in records.items():
        check(ROOT/rel, digest)
    print('交接文件校验通过',len(records),'（清单本身除外）')
    ns = read_manifest(HERE/'NS14-原包校验清单.sha256')
    ns_count = 0
    for rel, digest in records.items():
        if rel.startswith('NS14/') and rel != 'NS14/现场记录/使用说明.txt':
            if ns.get(rel[5:]) != digest:
                raise ValueError(f"原包校验不一致 {rel}")
            ns_count += 1
    print('与 NS14 原包清单一致', ns_count)
    for version in ('20261212', '20261213', '20261214'):
        folder = ROOT/'artifacts'/'仿真版本'/version
        entries = read_manifest(folder/'files.sha256')
        for rel, digest in entries.items():
            candidate = folder/'overlay'/rel
            check(candidate if candidate.exists() else ROOT/rel, digest)
        print('仿真包文件校验通过',version,len(entries))


if __name__ == '__main__':
    verify()
