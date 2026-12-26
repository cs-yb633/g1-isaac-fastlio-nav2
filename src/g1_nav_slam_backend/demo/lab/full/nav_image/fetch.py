"""Fetch signed apt selections in parallel. Never install an unverified package."""

import hashlib
import shlex
import subprocess
import urllib.parse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

import apt

out = Path("/out")
cache = apt.Cache()
jobs = []
for line in (out / "uris.txt").read_text().splitlines():
    if not line.startswith("'https://"):
        continue
    url, filename, size, check = shlex.split(line)
    pkg = filename.split("_", 1)[0]
    ver = cache[pkg].candidate
    assert ver.md5 == check.split(":")[-1] and ver.size == int(size), (
        filename,
        ver.version,
    )
    jobs.append((url, filename, ver.sha256))
assert jobs
print("Verified signed apt metadata for", len(jobs), "packages", flush=True)


def fetch(job):
    url, filename, expected = job
    output = out / "debs" / filename
    if output.exists() and hashlib.sha256(output.read_bytes()).hexdigest() == expected:
        return filename
    for host in [
        urllib.parse.urlsplit(url).netloc,
        "mirrors.tuna.tsinghua.edu.cn",
        "mirrors.ustc.edu.cn",
        "mirrors.aliyun.com",
    ]:
        test = "https://" + host + urllib.parse.urlsplit(url).path
        tmp = output.with_suffix(".tmp")
        r = subprocess.run(
            [
                "curl",
                "-fsSL",
                "--connect-timeout",
                "5",
                "--max-time",
                "35",
                "-o",
                str(tmp),
                test,
            ]
        )
        if (
            not r.returncode
            and hashlib.sha256(tmp.read_bytes()).hexdigest() == expected
        ):
            tmp.replace(output)
            return filename
    raise RuntimeError(filename)


with ThreadPoolExecutor(12) as pool:
    results = [pool.submit(fetch, j) for j in jobs]
    for i, r in enumerate(as_completed(results), 1):
        name = r.result()
        if i % 20 == 0:
            print(i, "/", len(jobs), name, flush=True)
(out / "SHA256SUMS").write_text("".join(f"{h}  debs/{f}\n" for url, f, h in jobs))
print("Downloaded and verified", len(jobs), "packages")
